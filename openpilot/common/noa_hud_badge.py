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


def draw_noa_badge(rect, font) -> None:
  """콤마 화면에 NOA/NOD 적용 배지 및 현재 동작 안내 표시.

  - 대형 화면(width > 1200): 상단 중앙 2줄 상세 배지
  - 소형 mici 화면(콤마4, width <= 1200): 좌측 당근 아이콘과 우측 jetSON 배지 사이 빈 공간에 1줄 콤팩트 배지 (겹침 0%)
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

  bg_map = {
      "normal": rl.Color(16, 128, 86, 215),    # 에메랄드 초록 (적용/순항)
      "action": rl.Color(24, 102, 210, 225),   # 블루 (차선변경/회전)
      "caution": rl.Color(210, 125, 18, 225),  # 오렌지 (감속/정지/대기)
      "warning": rl.Color(200, 42, 42, 235),   # 레드 (후방 고속/벽면 차단)
  }
  border_map = {
      "normal": rl.Color(80, 235, 160, 255),
      "action": rl.Color(110, 185, 255, 255),
      "caution": rl.Color(255, 200, 80, 255),
      "warning": rl.Color(255, 110, 110, 255),
  }
  bg = bg_map.get(severity, bg_map["normal"])
  border_col = border_map.get(severity, border_map["normal"])
  large = rect.width > 1200

  if not large:
    # 콤마4 mici 화면: 당근 아이콘(좌측 ~15%)과 jetSON 배지(우측 ~52%+) 사이 빈 공간에 1줄 배치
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
    rl.draw_rectangle_rounded(box_rect, 0.35, 10, bg)
    try:
      rl.draw_rectangle_rounded_lines_ex(box_rect, 0.35, 10, 2.0, border_col)
    except Exception:
      rl.draw_rectangle_rounded_lines(box_rect, 0.35, 10, border_col)
    rl.draw_text_ex(
        font,
        compact,
        rl.Vector2(box_x + (box_w - t_sz.x) / 2.0, box_y + pad_y),
        font_sz,
        0,
        rl.WHITE,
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
