"""콤마4 화면 상단 GV80 NOA/NOD 적용 배지 렌더러 (메인 UI 및 mici UI 공용)."""
from __future__ import annotations

import math
import time
from typing import Optional

from openpilot.common.noa_mutual_exclusion import (
    KEY_DRY_RUN,
    KEY_NAV_MAP_MODE,
    KEY_NOA,
    KEY_NOD,
    read_noa_shared_state,
    safe_get_bool,
)

_CACHE_TS = 0.0
_CACHE_DATA: Optional[dict] = None
_PARAMS = None


def _get_display_info() -> Optional[dict]:
  global _CACHE_TS, _CACHE_DATA, _PARAMS
  now = time.monotonic()
  if (now - _CACHE_TS) < 0.25:
    return _CACHE_DATA
  _CACHE_TS = now

  # 1) modeld가 발행한 실시간 공유 상태 우선
  shared = read_noa_shared_state(now_monotonic=now)
  if shared and shared.get("badge_text"):
    _CACHE_DATA = {
        "badge": str(shared.get("badge_text", "")),
        "status": str(shared.get("status_text", "")),
        "severity": str(shared.get("severity", "normal")),
    }
    return _CACHE_DATA

  # 2) 주행 전/대기 중에도 적용 여부를 화면에 바로 표시
  try:
    if _PARAMS is None:
      from openpilot.common.params import Params
      _PARAMS = Params()
    noa_on = safe_get_bool(_PARAMS, KEY_NOA, False)
    nod_on = safe_get_bool(_PARAMS, KEY_NOD, False)
    if not (noa_on or nod_on):
      _CACHE_DATA = None
      return None
    hybrid = safe_get_bool(_PARAMS, KEY_NAV_MAP_MODE, False)
    dry_run = safe_get_bool(_PARAMS, KEY_DRY_RUN, False)
    parts = []
    if noa_on and nod_on:
      parts.append("NOA+NOD 대기")
    elif noa_on:
      parts.append("고속도로 NOA 대기")
    else:
      parts.append("시내 NOD 대기")
    if hybrid:
      parts.append("N16 하이브리드")
    if dry_run:
      parts.append("시험주행")
    _CACHE_DATA = {
        "badge": " · ".join(parts),
        "status": "해당 도로 진입 시 자동 작동",
        "severity": "normal",
    }
    return _CACHE_DATA
  except Exception:
    _CACHE_DATA = None
    return None


def _compact_mici_text(badge_text: str, status_text: str, severity: str) -> str:
  """콤마4 mici 소형 화면용 1줄 콤팩트 라벨 생성 (우측 jetSON 배지와 겹침 방지)."""
  if "NOD" in badge_text and "NOA" not in badge_text:
    prefix = "NOD"
  else:
    prefix = "NOA"

  # 차로 표시 추출 (예: "2/4차로")
  lane_tag = ""
  for token in badge_text.replace("·", "/").split():
    if "차로" in token:
      lane_tag = token.strip("·/")
      break

  if severity == "warning":
    if "후방" in status_text:
      return f"{prefix} · 후방주의"
    if "벽면" in status_text or "가드레일" in status_text:
      return f"{prefix} · 측방벽면"
    if "중단" in status_text or "위험" in status_text:
      return f"{prefix} · 변경중단"
    return f"{prefix} · 측방주의"

  if severity == "action":
    if "좌회전" in status_text:
      return f"{prefix} ← 좌회전"
    if "우회전" in status_text:
      return f"{prefix} → 우회전"
    if "추월" in status_text:
      return f"{prefix} ← 추월"
    if "복귀" in status_text:
      return f"{prefix} → 복귀"
    if "좌측" in status_text:
      return f"{prefix} ← 좌이동"
    if "우측" in status_text:
      return f"{prefix} → 우이동"

  if severity == "caution":
    if "빨간불" in status_text or "신호" in status_text:
      return f"{prefix} · 신호정지"
    if "하이패스" in status_text:
      return f"{prefix} · 하이패스"
    if "램프" in status_text:
      return f"{prefix} · 램프감속"
    if "스쿨존" in status_text:
      return f"{prefix} · 스쿨존"
    if "깜박이" in status_text:
      return f"{prefix} · 깜박이"
    if "버스" in status_text:
      return f"{prefix} · 버스차로"
    if "실선" in status_text or "중앙선" in status_text:
      return f"{prefix} · 실선대기"
    if "해제" in badge_text:
      return f"{prefix} 해제중"
    return f"{prefix} · 주의대기"

  if "대기" in badge_text:
    return f"{prefix} 대기"
  if "시험주행" in badge_text:
    return f"{prefix} 시험"
  if lane_tag:
    return f"{prefix} · {lane_tag}"
  return f"{prefix} 작동중"


def _draw_ambient_border(rl, rect, rgb: tuple, large: bool, *, severity: str = "normal", standby: bool = False) -> None:
  """콤마 화면 외곽 테두리에 진하고 부드러운 숨쉬기(Breathing Dimming) 간접등 효과 렌더링."""
  r, g, b = rgb
  if standby:
    # 대기 중: 숨쉬기 없이 은은하게 고정(작동 중과 시각적으로 즉시 구분)
    dim_scale = 0.50
  else:
    # 작동 중: 상황별 주기로 부드러운 사인파 숨쉬기 디밍 반복
    pulse_cfg = {
        "normal": (3.2, 0.52),   # 3.2초 주기, 52% <-> 100% (차분한 호흡)
        "action": (1.6, 0.42),   # 1.6초 주기, 42% <-> 100% (차선변경·회전 실행)
        "caution": (1.2, 0.38),  # 1.2초 주기, 38% <-> 100% (감속·신호정지·대기)
        "warning": (0.65, 0.28), # 0.65초 주기, 28% <-> 100% (후방고속·측방 위험)
    }
    period_s, min_dim = pulse_cfg.get(severity, (3.2, 0.52))
    wave = 0.5 + 0.5 * math.sin(2.0 * math.pi * time.monotonic() / period_s)
    dim_scale = min_dim + (1.0 - min_dim) * wave

  # 기존보다 한층 진해진 5겹 앰비언트 글로우 (낮 주행에서도 선명하게 인지)
  layers = (
      (1.0, 3.2, 225),
      (3.5, 4.0, 145),
      (7.0, 5.0, 86),
      (12.0, 6.5, 44),
      (18.0, 8.0, 20),
  ) if not large else (
      (2.0, 5.0, 225),
      (7.0, 6.5, 145),
      (14.0, 8.0, 86),
      (22.0, 10.0, 44),
      (32.0, 12.0, 20),
  )
  roundness = 0.08 if not large else 0.04
  for inset, thick, base_alpha in layers:
    alpha = max(1, min(255, int(round(base_alpha * dim_scale))))
    glow_rect = rl.Rectangle(
        rect.x + inset,
        rect.y + inset,
        max(1.0, rect.width - inset * 2.0),
        max(1.0, rect.height - inset * 2.0),
    )
    col = rl.Color(r, g, b, alpha)
    try:
      rl.draw_rectangle_rounded_lines_ex(glow_rect, roundness, 12, thick, col)
    except Exception:
      rl.draw_rectangle_rounded_lines(glow_rect, roundness, 12, col)


def draw_noa_badge(rect, font) -> None:
  """콤마 화면에 jetSON 배지와 동일한 디자인의 NOA 배지 + 화면 외곽 간접등 테두리 표시.

  - 대형 화면(width > 1200): 상단 중앙 2줄 배지 + 외곽 간접등
  - 소형 mici 화면(콤마4, width <= 1200): 당근 아이콘과 jetSON 배지 사이 빈 공간에 1줄 콤팩트 배지 + 외곽 간접등
  """
  info = _get_display_info()
  if not info:
    return
  try:
    import pyray as rl
    from openpilot.system.ui.lib.text_measure import measure_text_cached
  except Exception:
    return

  badge_text = info["badge"]
  status_text = info["status"]
  severity = info["severity"]

  # jetSON 사용 중 배지와 동일한 다크 반투명 배경 + 상황별 네온 테두리·글자·간접등 색상
  accent_rgb_map = {
      "normal": (108, 232, 138),   # 에메랄드 초록 (jetSON 톤과 통일 — 순항/적용)
      "action": (96, 178, 255),    # 스카이 블루 (차선변경/회전 실행)
      "caution": (255, 192, 68),   # 앰버 오렌지 (감속/신호정지/대기)
      "warning": (255, 92, 92),    # 코랄 레드 (후방 고속/측방 벽면 차단)
  }
  rgb = accent_rgb_map.get(severity, accent_rgb_map["normal"])
  accent_col = rl.Color(rgb[0], rgb[1], rgb[2], 255)
  dark_bg = rl.Color(12, 16, 18, 210)
  large = rect.width > 1200

  # 1) 콤마 화면 테두리 상황별 진한 숨쉬기 간접등(앰비언트 글로우)
  _draw_ambient_border(rl, rect, rgb, large=large, severity=severity, standby=("대기" in badge_text))

  if not large:
    # 2) 콤마4 mici 화면: jetSON 배지와 동일한 다크 배경 + 컬러 테두리 + 컬러 글자
    compact = _compact_mici_text(badge_text, status_text, severity)
    font_sz = 18
    t_sz = measure_text_cached(font, compact, font_sz)
    pad_x = 10
    pad_y = 5
    max_w = rect.width * 0.34
    box_w = min(max_w, t_sz.x + pad_x * 2)
    box_h = t_sz.y + pad_y * 2
    box_x = rect.x + rect.width * 0.16
    box_y = rect.y + 10
    box_rect = rl.Rectangle(box_x, box_y, box_w, box_h)
    rl.draw_rectangle_rounded(box_rect, 0.25, 8, dark_bg)
    try:
      rl.draw_rectangle_rounded_lines_ex(box_rect, 0.25, 8, 2.0, accent_col)
    except Exception:
      rl.draw_rectangle_rounded_lines(box_rect, 0.25, 8, accent_col)
    rl.draw_text_ex(
        font,
        compact,
        rl.Vector2(box_x + (box_w - t_sz.x) / 2.0, box_y + pad_y),
        font_sz,
        0,
        accent_col,
    )
    return

  title_sz = 26
  sub_sz = 20
  t_sz = measure_text_cached(font, badge_text, title_sz)
  s_sz = measure_text_cached(font, status_text, sub_sz) if status_text else rl.Vector2(0, 0)

  pad_x = 18
  pad_y = 8
  gap = 4 if status_text else 0
  box_w = min(rect.width * 0.72, max(t_sz.x, s_sz.x) + pad_x * 2)
  box_h = t_sz.y + (s_sz.y + gap if status_text else 0) + pad_y * 2
  box_x = rect.x + (rect.width - box_w) / 2.0
  box_y = rect.y + 18
  box_rect = rl.Rectangle(box_x, box_y, box_w, box_h)

  rl.draw_rectangle_rounded(box_rect, 0.25, 10, dark_bg)
  try:
    rl.draw_rectangle_rounded_lines_ex(box_rect, 0.25, 10, 2.5, accent_col)
  except Exception:
    rl.draw_rectangle_rounded_lines(box_rect, 0.25, 10, accent_col)
  rl.draw_text_ex(
      font,
      badge_text,
      rl.Vector2(box_x + (box_w - t_sz.x) / 2.0, box_y + pad_y),
      title_sz,
      0,
      accent_col,
  )
  if status_text:
    rl.draw_text_ex(
        font,
        status_text,
        rl.Vector2(box_x + (box_w - s_sz.x) / 2.0, box_y + pad_y + t_sz.y + gap),
        sub_sz,
        0,
        rl.Color(235, 242, 248, 230),
    )
