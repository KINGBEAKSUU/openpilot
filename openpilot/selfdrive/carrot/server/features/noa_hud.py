"""웹당근(Carrot Vision) 전용 NOA/RO 실시간 HUD 상태 API (/api/noa_state)."""
from __future__ import annotations

import re
import time

from aiohttp import web

from openpilot.common.noa_mutual_exclusion import (
    KEY_DRY_RUN,
    KEY_NAV_MAP_MODE,
    KEY_NOA,
    KEY_NOD,
    read_noa_shared_state,
    safe_get_bool,
)

_LANE_RE = re.compile(r"(\d+)\s*/\s*(\d+)\s*차로")


def _extract_lane_pair(badge_text: str) -> tuple[int, int]:
  m = _LANE_RE.search(badge_text or "")
  if not m:
    return 0, 0
  cur = int(m.group(1))
  tot = int(m.group(2))
  if 1 <= cur <= tot <= 12:
    return cur, tot
  return 0, 0


def build_noa_web_state(params=None, now_monotonic: float | None = None) -> dict:
  """공유 메모리(/dev/shm/carrot-noa-state.json) + Params 폴백으로 웹당근 HUD JSON 생성."""
  now = time.monotonic() if now_monotonic is None else now_monotonic
  shared = read_noa_shared_state(now_monotonic=now)
  if shared and shared.get("badge_text"):
    badge = str(shared.get("badge_text", ""))
    cur_lane = int(shared.get("current_lane", 0) or 0)
    total_lanes = int(shared.get("total_lanes", 0) or 0)
    if not (1 <= cur_lane <= total_lanes <= 12):
      cur_lane, total_lanes = _extract_lane_pair(badge)
    navi_lane = shared.get("navi_lane")
    return {
        "visible": True,
        "standby": "대기" in badge,
        "active": bool(shared.get("active", False)),
        "mode": str(shared.get("mode", "OFF")),
        "state": str(shared.get("state", "OFF")),
        "severity": str(shared.get("severity", "normal")),
        "badge_text": badge,
        "status_text": str(shared.get("status_text", "")),
        "alert_text1": str(shared.get("alert_text1", "")),
        "alert_text2": str(shared.get("alert_text2", "")),
        "v_target_kph": round(float(shared.get("v_target_kph", 0.0)), 1),
        "dry_run": bool(shared.get("dry_run", False)),
        "current_lane": cur_lane,
        "total_lanes": total_lanes,
        "lane_change_dir": str(shared.get("lane_change_dir", "none") or "none"),
        "navi_lane": navi_lane if isinstance(navi_lane, dict) else None,
    }

  # 주행 전·대기 중에도 NOA/NOD 토글이 켜져 있으면 대기 배지 표시 (둘 다 OFF면 완전 숨김)
  if params is None:
    return {"visible": False}
  noa_on = safe_get_bool(params, KEY_NOA, False)
  nod_on = safe_get_bool(params, KEY_NOD, False)
  if not (noa_on or nod_on):
    return {"visible": False}

  hybrid = safe_get_bool(params, KEY_NAV_MAP_MODE, False)
  dry_run = safe_get_bool(params, KEY_DRY_RUN, False)
  if noa_on and nod_on:
    base = "NOA+NOD 대기"
  elif noa_on:
    base = "고속도로 NOA 대기"
  else:
    base = "시내 NOD 대기"
  tags = []
  if hybrid:
    tags.append("N16 하이브리드")
  if dry_run:
    tags.append("시험주행")
  badge = f"{base} · {' / '.join(tags)}" if tags else base
  return {
      "visible": True,
      "standby": True,
      "active": False,
      "mode": "STANDBY",
      "state": "STANDBY",
      "severity": "normal",
      "badge_text": badge,
      "status_text": "해당 도로 진입 시 자동 작동",
      "alert_text1": "",
      "alert_text2": "",
      "v_target_kph": 0.0,
      "dry_run": dry_run,
      "current_lane": 0,
      "total_lanes": 0,
      "lane_change_dir": "none",
      "navi_lane": None,
  }


async def api_noa_state(request: web.Request) -> web.Response:
  params = request.app.get("params")
  payload = build_noa_web_state(params=params)
  return web.json_response(payload, headers={"Cache-Control": "no-store"})


def register(app: web.Application) -> None:
  app.router.add_get("/api/noa_state", api_noa_state)
