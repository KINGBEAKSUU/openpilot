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
        "lane_change_dir": str(shared.get("lane_change_dir", "none") or "none"),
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
  """콤마4 mici 소형 화면용 모드 전용 콤팩트 라벨 생성 (경로 문구 제외, 모드만 깔끔히 표시)."""
  is_nod = ("NOD" in badge_text) and ("NOA" not in badge_text)
  prefix = "NOD" if is_nod else "NOA"
  if "해제" in badge_text:
    return f"{prefix} 해제"
  if "대기" in badge_text:
    return f"{prefix} 대기"
  if "시험주행" in badge_text:
    return f"{prefix} 시험"
  return prefix


def _draw_ambient_glow_pass(rl, rect, rgb: tuple, large: bool, dim_scale: float) -> None:
  """콤마4 OLED 물리 모서리 곡률(roundness=0.24) 일치 + 18단계 초미세 연속 큐빅 그라데이션 렌더링."""
  r, g, b = rgb
  steps = 18
  max_inset = 21.0 if not large else 34.0
  base_roundness = 0.24 if not large else 0.08
  for i in range(steps):
    u = i / (steps - 1)  # 0.0 (최외곽) -> 1.0 (안쪽)
    inset = (1.2 if not large else 2.0) + u * max_inset
    thick = (2.4 + u * 2.2) if not large else (3.5 + u * 3.5)
    falloff = (1.0 - u) ** 2.6
    base_alpha = 185.0 if i == 0 else (72.0 * falloff)
    alpha = max(1, min(255, int(round(base_alpha * dim_scale))))
    w = max(1.0, rect.width - inset * 2.0)
    h = max(1.0, rect.height - inset * 2.0)
    cur_roundness = max(0.04, min(0.45, base_roundness * (1.0 - 0.18 * u)))
    glow_rect = rl.Rectangle(rect.x + inset, rect.y + inset, w, h)
    col = rl.Color(r, g, b, alpha)
    try:
      rl.draw_rectangle_rounded_lines_ex(glow_rect, cur_roundness, 24, thick, col)
    except Exception:
      rl.draw_rectangle_rounded_lines(glow_rect, cur_roundness, 12, col)


def _draw_ambient_border(
    rl,
    rect,
    rgb: tuple,
    large: bool,
    *,
    severity: str = "normal",
    standby: bool = False,
    lane_change_dir: str = "none",
) -> None:
  """콤마 화면 외곽 테두리 숨쉬기 간접등 + 차선변경 시 해당 방향 2/5(40%) ㄷ자 주황색 깜빡이."""
  if standby:
    dim_scale = 0.50
  else:
    pulse_cfg = {
        "normal": (3.2, 0.52),
        "action": (1.6, 0.42),
        "caution": (1.2, 0.38),
        "warning": (0.65, 0.28),
    }
    period_s, min_dim = pulse_cfg.get(severity, (3.2, 0.52))
    wave = 0.5 + 0.5 * math.sin(2.0 * math.pi * time.monotonic() / period_s)
    dim_scale = min_dim + (1.0 - min_dim) * wave

  if (not standby) and lane_change_dir in ("left", "right"):
    # 차선변경 방향 2/5(40%) 영역은 주황색 ㄷ자 방향지시등 깜빡이, 나머지 3/5(60%)는 기본 앰비언트 유지
    split_w = int(round(rect.width * 0.40))
    rx, ry = int(round(rect.x)), int(round(rect.y))
    rw, rh = int(round(rect.width)), int(round(rect.height))
    blink_wave = 0.5 + 0.5 * math.sin(2.0 * math.pi * time.monotonic() / 0.72)
    turn_dim = 0.14 + 0.86 * blink_wave
    turn_rgb = (255, 140, 26)
    try:
      if lane_change_dir == "left":
        rl.begin_scissor_mode(rx + split_w, ry, max(1, rw - split_w), rh)
        _draw_ambient_glow_pass(rl, rect, rgb, large=large, dim_scale=dim_scale)
        rl.end_scissor_mode()
        rl.begin_scissor_mode(rx, ry, max(1, split_w), rh)
        _draw_ambient_glow_pass(rl, rect, turn_rgb, large=large, dim_scale=turn_dim)
        rl.end_scissor_mode()
      else:
        rl.begin_scissor_mode(rx, ry, max(1, rw - split_w), rh)
        _draw_ambient_glow_pass(rl, rect, rgb, large=large, dim_scale=dim_scale)
        rl.end_scissor_mode()
        rl.begin_scissor_mode(rx + rw - split_w, ry, max(1, split_w), rh)
        _draw_ambient_glow_pass(rl, rect, turn_rgb, large=large, dim_scale=turn_dim)
        rl.end_scissor_mode()
      return
    except Exception:
      pass

  _draw_ambient_glow_pass(rl, rect, rgb, large=large, dim_scale=dim_scale)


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

  # 1) 콤마 화면 테두리 상황별 진한 숨쉬기 간접등 + 차선변경 2/5 ㄷ자 주황 깜빡이
  _draw_ambient_border(
      rl,
      rect,
      rgb,
      large=large,
      severity=severity,
      standby=("대기" in badge_text),
      lane_change_dir=str(info.get("lane_change_dir", "none")),
  )

  if not large:
    # 2) 콤마4 mici 화면: jetSON 사용 중 배지와 100% 동일한 규격(font=22, pad=10/5, y=12, round=0.35, bg=rgba(0,0,0,150), border=2)
    compact = _compact_mici_text(badge_text, status_text, severity)
    font_sz = 22
    t_sz = measure_text_cached(font, compact, font_sz)
    pad_x, pad_y = 10, 5
    box_w = t_sz.x + pad_x * 2
    box_h = t_sz.y + pad_y * 2
    center_x = rect.x + (rect.width - box_w) / 2.0
    max_right_x = rect.x + rect.width * 0.50 - box_w - 8.0
    box_x = max(rect.x + rect.width * 0.17, min(center_x, max_right_x))
    box_y = rect.y + 12
    box_rect = rl.Rectangle(box_x, box_y, box_w, box_h)
    rl.draw_rectangle_rounded(box_rect, 0.35, 8, rl.Color(0, 0, 0, 150))
    try:
      rl.draw_rectangle_rounded_lines_ex(box_rect, 0.35, 8, 2, accent_col)
    except Exception:
      rl.draw_rectangle_rounded_lines(box_rect, 0.35, 8, accent_col)
    rl.draw_text_ex(
        font,
        compact,
        rl.Vector2(box_x + pad_x, box_y + pad_y),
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
