"""콤마4 화면 상단 GV80 NOA/NOD 적용 배지 렌더러 (메인 UI 및 mici UI 공용)."""
from __future__ import annotations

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
      parts.append("GV80 NOA+NOD 대기")
    elif noa_on:
      parts.append("GV80 고속도로 NOA 대기")
    else:
      parts.append("GV80 시내 NOD 대기")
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


def draw_noa_badge(rect, font) -> None:
  """콤마 화면 상단 중앙에 GV80 NOA/NOD 적용 배지 및 현재 동작 안내 표시."""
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

  bg_map = {
      "normal": rl.Color(16, 128, 86, 210),    # 에메랄드 초록 (적용/순항)
      "action": rl.Color(24, 102, 210, 220),   # 블루 (차선변경/회전)
      "caution": rl.Color(210, 125, 18, 220),  # 오렌지 (감속/정지/양보)
      "warning": rl.Color(200, 42, 42, 230),   # 레드 (후방 고속/벽면 차단)
  }
  bg = bg_map.get(severity, bg_map["normal"])
  large = rect.width > 1200
  title_sz = 26 if large else 19
  sub_sz = 20 if large else 15

  t_sz = measure_text_cached(font, badge_text, title_sz)
  s_sz = measure_text_cached(font, status_text, sub_sz) if status_text else rl.Vector2(0, 0)

  pad_x = 18 if large else 12
  pad_y = 8 if large else 6
  gap = 4 if status_text else 0
  box_w = min(rect.width * 0.72, max(t_sz.x, s_sz.x) + pad_x * 2)
  box_h = t_sz.y + (s_sz.y + gap if status_text else 0) + pad_y * 2
  box_x = rect.x + (rect.width - box_w) / 2.0
  box_y = rect.y + (18 if large else 10)

  rl.draw_rectangle_rounded(rl.Rectangle(box_x, box_y, box_w, box_h), 0.35, 12, bg)
  rl.draw_text_ex(
      font,
      badge_text,
      rl.Vector2(box_x + (box_w - t_sz.x) / 2.0, box_y + pad_y),
      title_sz,
      0,
      rl.WHITE,
  )
  if status_text:
    rl.draw_text_ex(
        font,
        status_text,
        rl.Vector2(box_x + (box_w - s_sz.x) / 2.0, box_y + pad_y + t_sz.y + gap),
        sub_sz,
        0,
        rl.Color(245, 248, 255, 235),
    )
