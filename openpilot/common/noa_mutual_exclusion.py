"""GV80 NOA/NOD ↔ 기존 ATC / Jetson·eGPU NOO 양방향 상호 배타 및 IPC 모듈.

- 설정/Params 쓰기 레이어와 런타임 Arbiter 레이어의 단일 진실 공급원(SSOT).
- 콤마4 내장 모델, USB eGPU(n16 포함), Jetson Jetlink(jetson_model 포함) 모두에서
  GV80 NOA/NOD가 하드웨어 가속을 100% 유지한 채 동작하도록 nav_map/navigation 입력만
  선택적으로 0-마스킹하고 mapsd NOO demand를 차단합니다.
"""
from __future__ import annotations

import json
import math
import os
import time
from dataclasses import dataclass
from enum import Enum
from pathlib import Path
from typing import Any, Dict, Optional

JETLINK_STATUS_PATH = Path("/dev/shm/carrot-jetlink-model.json")
JETLINK_STALE_SEC = 2.5

NOA_SHARED_STATE_PATH = Path("/dev/shm/carrot-noa-state.json")
NOA_SHARED_STALE_SEC = 1.0

ROAD_CONTEXT_PATH = Path("/dev/shm/carrot-road-context.json")
ROAD_CONTEXT_STALE_SEC = 3.0

KEY_ATC = "AutoTurnControl"
KEY_NOA = "NoaHighwayEnabled"
KEY_NOD = "NoaCityExperimental"
KEY_AUTO_OVERTAKE = "NoaAutoOvertake"
KEY_OVERTAKE_NO_BLINKER = "NoaOvertakeWithoutBlinker"
KEY_REQUIRE_MANUAL_BLINKER = "NoaRequireManualBlinker"
KEY_NAV_MAP_MODE = "NoaNavMapMode"
KEY_DRY_RUN = "NoaDryRun"
KEY_USB_GPU = "UsbGpuActive"

NOA_KEYS = (KEY_NOA, KEY_NOD)


class ActiveDriveOwner(Enum):
  NONE = "NONE"
  GV80_NOA_NOD = "GV80_NOA_NOD"
  ATC = "ATC"
  NAV_MODEL_NOO = "NAV_MODEL_NOO"


@dataclass(frozen=True)
class JetlinkStatus:
  active: bool = False
  nav_model: bool = False
  is_fresh: bool = False


@dataclass(frozen=True)
class ArbiterDecision:
  owner: ActiveDriveOwner
  allow_gv80_noa: bool
  allow_gv80_nod: bool
  allow_atc: bool
  allow_mapsd_noo_demand: bool
  mask_nav_model_inputs: bool
  reason: str


def _as_int(val: Any, default: int = 0) -> int:
  if isinstance(val, bool):
    return 1 if val else 0
  try:
    return int(float(str(val).strip()))
  except (ValueError, TypeError):
    return default


def _as_bool(val: Any) -> bool:
  if isinstance(val, bool):
    return val
  if isinstance(val, (int, float)):
    return val != 0
  return str(val).strip().lower() in ("1", "true", "yes", "on")


def safe_get_bool(params: Any, key: str, default: bool = False) -> bool:
  """params_pyx 미빌드 환경이나 테스트에서도 UnknownKeyName으로 크래시하지 않는 안전 조회."""
  if params is None:
    return default
  try:
    return bool(params.get_bool(key))
  except Exception:
    try:
      raw = params.get(key)
      if raw is None:
        return default
      if isinstance(raw, (bytes, bytearray)):
        raw = raw.decode("utf-8", errors="ignore")
      return _as_bool(raw)
    except Exception:
      return default


def is_gv80_noa_or_nod_enabled(params: Any) -> bool:
  """GV80 NOA 또는 실험적 시내 NOD 중 하나라도 켜져 있는지 안전하게 반환."""
  return safe_get_bool(params, KEY_NOA, False) or safe_get_bool(params, KEY_NOD, False)


def is_gv80_hybrid_nav_map_enabled(params: Any) -> bool:
  """GV80 NOA/NOD가 켜져 있고 N16 하이브리드 E2E(nav_map 연동) 옵션이 활성인지 반환."""
  return is_gv80_noa_or_nod_enabled(params) and safe_get_bool(params, KEY_NAV_MAP_MODE, False)


def should_mask_nav_map_for_gv80(params: Any) -> bool:
  """순수 GV80 NOA 모드(GV80NoaNavMapMode=0)일 때만 nav_map/navigation을 0-마스킹."""
  return is_gv80_noa_or_nod_enabled(params) and not safe_get_bool(params, KEY_NAV_MAP_MODE, False)


def read_jetlink_status(
    status_path: Path = JETLINK_STATUS_PATH,
    now_monotonic: Optional[float] = None,
    stale_sec: float = JETLINK_STALE_SEC,
) -> JetlinkStatus:
  """실제 /dev/shm/carrot-jetlink-model.json 포맷(active, nav_model, updated[monotonic]) 파싱."""
  try:
    raw = json.loads(status_path.read_text(encoding="utf-8"))
    if not isinstance(raw, dict):
      return JetlinkStatus()
    updated = raw.get("updated")
    if type(updated) not in (int, float) or not math.isfinite(updated):
      return JetlinkStatus()
    now = time.monotonic() if now_monotonic is None else now_monotonic
    age = now - float(updated)
    if age < 0.0 or age >= stale_sec:
      return JetlinkStatus(active=False, nav_model=False, is_fresh=False)
    return JetlinkStatus(
        active=raw.get("active") is True,
        nav_model=raw.get("nav_model") is True,
        is_fresh=True,
    )
  except (OSError, ValueError, TypeError, AttributeError):
    return JetlinkStatus()


def compute_mutual_exclusion_updates(name: str, value: Any) -> Dict[str, int]:
  """[설정/Params 쓰기 레이어] 양방향 상호 배타 업데이트 맵 반환.

  - AutoTurnControl > 0 -> GV80NoaEnabled=0, GV80NodExperimental=0
  - GV80NoaEnabled=1 또는 GV80NodExperimental=1 -> AutoTurnControl=0
  - AutoTurnControlRightLaneChange(하위 선호값) 및 UsbGpuActive(eGPU 가속)는 건드리지 않음.
  """
  updates: Dict[str, int] = {}
  if name == KEY_ATC and _as_int(value) > 0:
    updates[KEY_NOA] = 0
    updates[KEY_NOD] = 0
  elif name in NOA_KEYS and _as_bool(value):
    updates[KEY_ATC] = 0
  elif name == KEY_REQUIRE_MANUAL_BLINKER and _as_bool(value):
    updates[KEY_OVERTAKE_NO_BLINKER] = 0
  elif name == KEY_OVERTAKE_NO_BLINKER and _as_bool(value):
    updates[KEY_REQUIRE_MANUAL_BLINKER] = 0
  return updates


def reconcile_backup_values(values: Dict[str, Any]) -> Dict[str, Any]:
  """[백업 복원 레이어] 동시 ON 충돌 해소 (GV80 NOA/NOD가 켜져 있으면 AutoTurnControl=0)."""
  out = dict(values)
  atc_on = _as_int(out.get(KEY_ATC, 0)) > 0
  noa_on = _as_bool(out.get(KEY_NOA, 0)) or _as_bool(out.get(KEY_NOD, 0))
  if noa_on and atc_on:
    out[KEY_ATC] = 0
  if _as_bool(out.get(KEY_REQUIRE_MANUAL_BLINKER, 0)) and _as_bool(out.get(KEY_OVERTAKE_NO_BLINKER, 0)):
    out[KEY_OVERTAKE_NO_BLINKER] = 0
  return out


def resolve_runtime_arbiter(
    atc_level: int,
    gv80_noa_enabled: bool,
    gv80_nod_enabled: bool,
    usb_gpu_active: bool,
    jetlink_status: Optional[JetlinkStatus] = None,
    hybrid_nav_map: bool = False,
) -> ArbiterDecision:
  """[런타임 Arbiter 레이어] 콤마4 / USB eGPU / Jetson 모두에서 단일 제어권 결정.

  - GV80 NOA/NOD가 켜져 있으면 기존 ATC는 항상 차단됩니다.
  - hybrid_nav_map=False(기본): nav_map/navigation을 0-마스킹(순수 GV80 NOA).
  - hybrid_nav_map=True: N16 nav_map 지도 궤적 추종을 유지하며 GV80 레이더·선제 차로 확보를 결합.
  """
  jl = jetlink_status or JetlinkStatus()
  noa_any = bool(gv80_noa_enabled or gv80_nod_enabled)
  jetson_noo_capable = jl.is_fresh and jl.active and jl.nav_model

  if noa_any:
    if hybrid_nav_map:
      return ArbiterDecision(
          owner=ActiveDriveOwner.GV80_NOA_NOD,
          allow_gv80_noa=bool(gv80_noa_enabled),
          allow_gv80_nod=bool(gv80_nod_enabled),
          allow_atc=False,
          allow_mapsd_noo_demand=bool(usb_gpu_active or jetson_noo_capable),
          mask_nav_model_inputs=False,
          reason="gv80_noa_hybrid_e2e_with_nav_map_mutes_atc",
      )
    return ArbiterDecision(
        owner=ActiveDriveOwner.GV80_NOA_NOD,
        allow_gv80_noa=bool(gv80_noa_enabled),
        allow_gv80_nod=bool(gv80_nod_enabled),
        allow_atc=False,
        allow_mapsd_noo_demand=False,
        mask_nav_model_inputs=True,
        reason="gv80_noa_nod_active_masks_nav_inputs_keeps_gpu_accel",
    )

  if atc_level > 0:
    return ArbiterDecision(
        owner=ActiveDriveOwner.ATC,
        allow_gv80_noa=False,
        allow_gv80_nod=False,
        allow_atc=True,
        allow_mapsd_noo_demand=bool(usb_gpu_active or jetson_noo_capable),
        mask_nav_model_inputs=False,
        reason="atc_active",
    )

  if usb_gpu_active or jetson_noo_capable:
    return ArbiterDecision(
        owner=ActiveDriveOwner.NAV_MODEL_NOO,
        allow_gv80_noa=False,
        allow_gv80_nod=False,
        allow_atc=False,
        allow_mapsd_noo_demand=True,
        mask_nav_model_inputs=False,
        reason="external_gpu_noo_active",
    )

  return ArbiterDecision(
      owner=ActiveDriveOwner.NONE,
      allow_gv80_noa=False,
      allow_gv80_nod=False,
      allow_atc=False,
      allow_mapsd_noo_demand=False,
      mask_nav_model_inputs=False,
      reason="all_inactive",
  )


def write_noa_shared_state(
    *,
    active: bool,
    mode: str,
    state: str,
    v_target_kph: float,
    dry_run: bool,
    reason: str = "",
    badge_text: str = "",
    status_text: str = "",
    alert_text1: str = "",
    alert_text2: str = "",
    alert_sound: str = "none",
    alert_id: int = 0,
    severity: str = "normal",
    current_lane: int = 0,
    total_lanes: int = 0,
    lane_change_dir: str = "none",
    navi_lane: Optional[Dict[str, Any]] = None,
    path: Path = NOA_SHARED_STATE_PATH,
    now_monotonic: Optional[float] = None,
) -> None:
  """modeld(DesireHelper) -> plannerd / selfdrived / ui 초경량 공유 메모리 IPC."""
  try:
    payload = {
        "active": bool(active),
        "mode": str(mode),
        "state": str(state),
        "v_target_kph": float(v_target_kph),
        "dry_run": bool(dry_run),
        "reason": str(reason),
        "badge_text": str(badge_text),
        "status_text": str(status_text),
        "alert_text1": str(alert_text1),
        "alert_text2": str(alert_text2),
        "alert_sound": str(alert_sound),
        "alert_id": int(alert_id),
        "severity": str(severity),
        "current_lane": int(current_lane),
        "total_lanes": int(total_lanes),
        "lane_change_dir": str(lane_change_dir),
        "navi_lane": navi_lane if isinstance(navi_lane, dict) else None,
        "updated": time.monotonic() if now_monotonic is None else float(now_monotonic),
    }
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(payload, ensure_ascii=False), encoding="utf-8")
    os.replace(tmp, path)
  except OSError:
    pass


def read_noa_shared_state(
    path: Path = NOA_SHARED_STATE_PATH,
    now_monotonic: Optional[float] = None,
    stale_sec: float = NOA_SHARED_STALE_SEC,
) -> Optional[Dict[str, Any]]:
  """plannerd(CarrotPlanner)에서 최신 GV80 NOA 목표속도·활성 상태 조회."""
  try:
    raw = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(raw, dict):
      return None
    updated = raw.get("updated")
    if type(updated) not in (int, float) or not math.isfinite(updated):
      return None
    now = time.monotonic() if now_monotonic is None else float(now_monotonic)
    age = now - float(updated)
    if age < 0.0 or age > stale_sec:
      return None
    return raw
  except (OSError, ValueError, TypeError, AttributeError):
    return None


def write_road_context(
    road_cate: int,
    *,
    path: Path = ROAD_CONTEXT_PATH,
    now_monotonic: Optional[float] = None,
) -> None:
  """carrot_serv -> modeld(DesireHelper) 도로 분류(roadcate: 0=고속, 1=전용, >=2=국도/시내) 공유."""
  try:
    payload = {
        "road_cate": int(road_cate),
        "updated": time.monotonic() if now_monotonic is None else float(now_monotonic),
    }
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(payload), encoding="utf-8")
    os.replace(tmp, path)
  except OSError:
    pass


def read_road_context(
    path: Path = ROAD_CONTEXT_PATH,
    now_monotonic: Optional[float] = None,
    stale_sec: float = ROAD_CONTEXT_STALE_SEC,
) -> Optional[int]:
  """carrot_serv가 발행한 최신 roadcate 반환 (없거나 만료 시 None)."""
  try:
    raw = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(raw, dict):
      return None
    updated = raw.get("updated")
    if type(updated) not in (int, float) or not math.isfinite(updated):
      return None
    now = time.monotonic() if now_monotonic is None else float(now_monotonic)
    age = now - float(updated)
    if age < 0.0 or age > stale_sec:
      return None
    return int(raw.get("road_cate", 8))
  except (OSError, ValueError, TypeError, AttributeError):
    return None
