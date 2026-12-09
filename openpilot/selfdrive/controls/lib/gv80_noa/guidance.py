"""GV80 NOA/NOD 운전자 화면 배지·팝업·소리 안내 매퍼.

설계 원칙 (운전자 피로도 0% · 명확한 방향·차로 안내):
- 모드 진입/전환(정차 후 출발 포함)·사전 감속·사전 대기 단계에서는 소리/팝업 없이
  상단 배지·엠비언트·하단 안내 바로만 조용히 표시
- 소리 + 팝업은 운전자 인지가 꼭 필요한 3가지 순간에만 발행:
  1) 실제 차선변경 준비/시작 ("좌측 1차로로 이동 준비" / "우측 2차로로 이동 준비")
  2) 시내 교차로 회전 실행 ("교차로 좌회전" / "교차로 우회전")
  3) 차선변경 실행 중 위험 감지 중단 ("좌측/우측 위험 감지 · 차선변경 중단")
- 측방·후측방 감지는 실시간으로 수행하되, 사전 보류 단계는 무음 하단 대기 문구로만 표시하고
  실제 차선변경 실행 중 중단(lc_abort)일 때만 경고음 + 중앙 빨간 경고창을 띄움
"""
from __future__ import annotations

import re
from dataclasses import dataclass
from typing import Tuple

from openpilot.selfdrive.controls.lib.gv80_noa.planner import GV80NoaInputs, GV80NoaOutput, NoaState

_LANE_RE = re.compile(r"(\d+)\s*/\s*(\d+)\s*차로")


@dataclass(frozen=True)
class DriverGuidanceEvent:
  badge_text: str
  status_text: str
  alert_text1: str
  alert_text2: str
  alert_sound: str    # AudibleAlert 이름 ("none", "laneChange", "audioTurn", "bsdWarning")
  alert_id: int
  severity: str       # "normal" | "action" | "caution" | "warning"


class GV80DriverGuidanceTracker:
  """상태 전이를 추적해 꼭 필요한 순간에만 방향·목표차로가 명확한 안내를 발행."""

  EVENT_COOLDOWN_S = 25.0
  MIN_GLOBAL_SOUND_GAP_S = 3.5
  MIN_WARN_SOUND_GAP_S = 2.0

  def __init__(self) -> None:
    self._last_mode: str = "OFF"
    self._last_event_key: str = ""
    self._last_event_ts: float = -100.0
    self._last_sound_ts: float = -100.0
    self._event_last_ts: dict[str, float] = {}
    self._alert_id: int = 0
    self._active_alert: Tuple[str, str, str] = ("", "", "none")

  @staticmethod
  def _build_badge(out: GV80NoaOutput, *, noa_on: bool, nod_on: bool, hybrid_nav_map: bool) -> str:
    if out.mode == "HIGHWAY_NOA":
      base = "NOA"
    elif out.mode == "CITY_NOD":
      base = "NOD"
    elif out.mode == "GRACEFUL_EXIT":
      base = "NOA 해제중"
    elif noa_on or nod_on:
      base = "NOA 대기"
    else:
      return ""

    tags = []
    if out.lane_pos_label and out.mode in ("HIGHWAY_NOA", "CITY_NOD"):
      tags.append(out.lane_pos_label)
    if hybrid_nav_map and out.mode in ("HIGHWAY_NOA", "CITY_NOD"):
      tags.append("N16 하이브리드")
    if out.dry_run:
      tags.append("시험주행")
    return f"{base} · {' / '.join(tags)}" if tags else base

  @staticmethod
  def _infer_dir_ko(out: GV80NoaOutput) -> str:
    """출력에서 이동 방향('좌측' | '우측' | '')을 정확히 추출."""
    dbg = (out.debug_summary or "").upper()
    if out.desire in ("laneChangeLeft", "turnLeft") or out.blinker_req == "left" or "LEFT" in dbg:
      return "좌측"
    if out.desire in ("laneChangeRight", "turnRight") or out.blinker_req == "right" or "RIGHT" in dbg:
      return "우측"
    return ""

  @staticmethod
  def _target_lane_phrase(out: GV80NoaOutput, dir_ko: str) -> str:
    """현재 차로(예: '1/3차로')와 방향을 결합해 '우측 2차로' / '좌측 1차로'처럼 명확히 표현."""
    m = _LANE_RE.search(out.lane_pos_label or "")
    if m and dir_ko in ("좌측", "우측"):
      cur = int(m.group(1))
      tot = int(m.group(2))
      target = (cur - 1) if dir_ko == "좌측" else (cur + 1)
      if 1 <= target <= tot:
        return f"{dir_ko} {target}차로"
    if dir_ko:
      return f"{dir_ko} 차로"
    return "옆 차로"

  @classmethod
  def _classify_event(cls, inp: GV80NoaInputs, out: GV80NoaOutput) -> Tuple[str, str, str, str, str, str]:
    """(event_key, status_text, alert1, alert2, sound_name, severity) 반환."""
    reason = out.reason or ""
    dist_m = inp.dist_to_turn_m
    dist_str = f"{dist_m / 1000.0:.1f}km" if dist_m >= 1000.0 else f"{int(round(dist_m))}m"
    dir_ko = cls._infer_dir_ko(out)
    target_lane = cls._target_lane_phrase(out, dir_ko)

    if out.mode == "GRACEFUL_EXIT":
      return ("graceful_exit", "일반 주행으로 전환합니다", "", "", "none", "caution")

    if reason == "driver_steering_override":
      return ("driver_yield", "운전자 조향 개입 · 제어 양보", "", "", "none", "caution")

    if reason == "e2e_traffic_light_stop":
      return ("red_stop", "전방 적색 신호 감속 정지", "", "", "none", "caution")

    if out.state == NoaState.SAFETY_HOLD_DECEL:
      # 1) 실제 차선변경 실행 중 위험 감지 중단(lc_abort)일 때만 경고음 + 중앙 빨간 경고창
      if reason.startswith("lc_abort:"):
        side_txt = f"{dir_ko} " if dir_ko else ""
        if "vru_sudden" in reason:
          return (f"lc_abort_{dir_ko}", f"{side_txt}보행자·이륜차 감지 · 차선변경 중단", f"{side_txt}보행자·이륜차 · 중단", f"{side_txt}위험 감지로 현재 차로를 유지합니다", "bsdWarning", "warning")
        if "rear_fast" in reason or "rear_surge" in reason:
          return (f"lc_abort_{dir_ko}", f"{side_txt}후방 고속 차량 급접근 · 차선변경 중단", f"{side_txt}후방 고속 차량 · 중단", f"{side_txt}차량 급접근으로 현재 차로를 유지합니다", "bsdWarning", "warning")
        return (f"lc_abort_{dir_ko}", f"{side_txt}측방 차량 급접근 · 차선변경 중단", f"{side_txt}차량 감지 · 차선변경 중단", f"{side_txt}위험 감지로 현재 차로를 유지합니다", "bsdWarning", "warning")

      # 2) 차선변경 시작 전 사전 보류/대기: 경고음·빨간창 없이 하단 바에만 방향·목표차로·이유를 조용히 표시
      side_txt = f"{dir_ko} " if dir_ko else ""
      if "vru_near" in reason or "vru_adj" in reason:
        return (f"hold_vru_{dir_ko}", f"{side_txt}보행자·이륜차 감지 · {target_lane} 이동 대기", "", "", "none", "caution")
      if "heavy_truck" in reason:
        return (f"hold_heavy_{dir_ko}", f"{side_txt}대형 차량 감지 · {target_lane} 이동 대기", "", "", "none", "caution")
      if "rear_fast_ttc" in reason:
        return (f"hold_rear_{dir_ko}", f"{side_txt}후방 고속 차량 감지 · {target_lane} 이동 대기", "", "", "none", "caution")
      if "bsd_blocked" in reason or "corner_near" in reason:
        return (f"hold_bsd_{dir_ko}", f"{side_txt}측방 차량 감지 · {target_lane} 이동 대기", "", "", "none", "caution")
      if "wall_blocked" in reason or "freespace_stale" in reason:
        return (f"hold_wall_{dir_ko}", f"{side_txt}여유 공간 부족 · {target_lane} 이동 보류", "", "", "none", "caution")
      if "blue_bus_lane" in reason:
        return ("hold_bus_lane", "좌측 버스전용차로 · 진입 차단", "", "", "none", "caution")
      if "solid_line" in reason or "yellow_line" in reason:
        return (f"hold_line_{dir_ko}", f"{side_txt}실선·중앙선 구간 · {target_lane} 이동 대기", "", "", "none", "caution")
      return (f"hold_other_{dir_ko}", f"{target_lane} 안전 확인 중 · 대기", "", "", "none", "caution")

    if out.state == NoaState.PRE_BLINK_CHECK:
      if "_need_driver_confirm_no_bsm" in reason:
        return (
            f"confirm_nobsm_{dir_ko}",
            f"후방 확인 후 {dir_ko} 깜박이 · {target_lane} 이동",
            f"{target_lane} 이동 확인",
            f"사이드미러 확인 후 {dir_ko} 깜박이를 켜주세요",
            "laneChange",
            "caution",
        )
      if "_wait_manual_blinker_only" in reason:
        voice_snd = "blinkLeft" if dir_ko == "좌측" else ("blinkRight" if dir_ko == "우측" else "laneChange")
        return (
            f"wait_lever_{dir_ko}",
            f"{dir_ko} 방향지시등 레버를 켜주세요 · {target_lane} 이동 대기",
            f"{dir_ko} 방향지시등을 켜주세요",
            f"직접 레버를 켜야 {target_lane}로 이동합니다",
            voice_snd,
            "caution",
        )
      if "_need_manual_blinker" in reason:
        voice_snd = "blinkLeft" if dir_ko == "좌측" else ("blinkRight" if dir_ko == "우측" else "laneChange")
        return (
            f"ask_blink_{dir_ko}",
            f"{dir_ko} 방향지시등을 켜주세요 · {target_lane} 이동 준비",
            f"{dir_ko} 방향지시등을 켜주세요",
            f"{target_lane}로 이동 · 미조작 시 안전 확인 후 자동 이동",
            voice_snd,
            "caution",
        )
      if reason.startswith("ramp_exit"):
        return (f"pre_ramp_{dir_ko}", f"출구 {dist_str} 앞 · {target_lane}로 이동합니다", f"{target_lane}로 이동", f"출구 {dist_str} 앞 · 안전 확인 완료", "laneChange", "action")
      if reason.startswith("merge_yield"):
        return (f"pre_merge_{dir_ko}", f"합류 구간 진입 · {target_lane}로 여유 이동", f"{target_lane}로 여유 이동", "우측 합류 차량을 피해 미리 좌측으로 이동합니다", "laneChange", "action")
      if reason.startswith("overtake_return"):
        return (f"pre_return_{dir_ko}", f"추월 완료 · {target_lane}로 복귀합니다", f"{target_lane}로 복귀", "안전 확인 후 주행차로로 돌아갑니다", "laneChange", "action")
      if reason.startswith("overtake"):
        return (f"pre_overtake_{dir_ko}", f"저속 선행차 · {target_lane}로 추월합니다", f"{target_lane}로 추월", "전·후방 레이더 안전 확인 완료", "laneChange", "action")
      return (f"pre_city_{dir_ko}", f"교차로 {dist_str} 앞 · {target_lane}로 이동합니다", f"{target_lane}로 이동", f"교차로 {dist_str} 앞 미리 차로를 확보합니다", "laneChange", "action")

    if out.state == NoaState.EXECUTE_LANE_CHANGE:
      if "_auto_margin_exec" in reason:
        return (
            f"exec_margin_{dir_ko}",
            f"안전 확인 · {target_lane}로 이동 중",
            f"{target_lane}로 이동 중",
            "충분한 안전거리를 확인해 자동으로 이동합니다",
            "none",
            "action",
        )
      return (f"exec_lc_{dir_ko}", f"{target_lane}로 이동 중", "", "", "none", "action")

    if out.state == NoaState.CITY_TURN_EXEC:
      turn_ko = "좌회전" if dir_ko == "좌측" else "우회전"
      detail = "N16 지도로 교차로를 회전합니다" if reason == "city_turn_hybrid_nav_map" else "안전 확인 후 교차로를 회전합니다"
      return (f"city_turn_{turn_ko}", f"교차로 {turn_ko} 진입", f"교차로 {turn_ko}", detail, "audioTurn", "action")

    if reason == "keep:tollgate_keep":
      tg_d = int(round(inp.tollgate_dist_m))
      spd_txt = "" if out.v_target_ms >= 65.0 else f" · {out.v_target_ms * 3.6:.0f}km/h 감속"
      return ("tollgate_protect", f"하이패스 {tg_d}m 앞{spd_txt}", "", "", "none", "caution")

    if reason == "keep:tunnel_keep":
      return ("tunnel_protect", "터널 구간 · 차로 유지", "", "", "none", "caution")

    if reason == "keep:narrow_merge_keep":
      return ("narrow_merge_protect", "합류·협소 구간 · 차로 유지", "", "", "none", "caution")

    if reason == "keep:wide_plaza_keep":
      return ("wide_plaza_protect", "광장 구간 · 차로 유지", "", "", "none", "normal")

    if reason == "keep:ramp_carry_hold":
      spd_txt = "" if out.v_target_ms >= 65.0 else f" · {out.v_target_ms * 3.6:.0f}km/h 유지"
      return ("ramp_carry_hold", f"램프 진입{spd_txt}", "", "", "none", "caution")

    if out.state == NoaState.RAMP_DECEL_EXIT:
      spd_txt = "" if out.v_target_ms >= 65.0 else f" · {out.v_target_ms * 3.6:.0f}km/h 감속"
      return ("ramp_decel", f"출구 램프 {dist_str} 앞{spd_txt}", "", "", "none", "caution")

    if out.state == NoaState.CITY_TURN_APPROACH:
      return ("city_approach", f"교차로 {dist_str} 앞 · 차로 유지", "", "", "none", "normal")

    if out.mode == "HIGHWAY_NOA":
      spd_txt = "" if out.v_target_ms >= 65.0 else f" · {out.v_target_ms * 3.6:.0f}km/h"
      return ("cruise_hwy", f"고속도로 자동 순항{spd_txt}", "", "", "none", "normal")
    if out.mode == "CITY_NOD":
      spd_txt = "" if out.v_target_ms >= 65.0 else f" · {out.v_target_ms * 3.6:.0f}km/h"
      return ("cruise_city", f"시내·국도 자동 주행{spd_txt}", "", "", "none", "normal")
    return ("off", "", "", "", "none", "normal")

  def update(
      self,
      inp: GV80NoaInputs,
      out: GV80NoaOutput,
      *,
      noa_on: bool,
      nod_on: bool,
      hybrid_nav_map: bool,
  ) -> DriverGuidanceEvent:
    badge = self._build_badge(out, noa_on=noa_on, nod_on=nod_on, hybrid_nav_map=hybrid_nav_map)
    event_key, status_text, alert1, alert2, sound, severity = self._classify_event(inp, out)

    # 모드 진입/전환(정차 후 출발 포함)에는 팝업·소리 없이 상단 배지·엠비언트로만 조용히 표시
    # 수동 깜빡이 레버 필수 대기(wait_lever_)는 레버 미조작 상태가 10초 이상 이어지면 1회 리마인드 음성 발행
    last_same_ts = self._event_last_ts.get(event_key, -100.0)
    manual_lever_remind = bool(
        alert1
        and event_key.startswith("wait_lever_")
        and event_key == self._last_event_key
        and (inp.now_s - last_same_ts) >= 10.0
    )
    if alert1 and (event_key != self._last_event_key or manual_lever_remind):
      same_key_gap = 12.0 if event_key.startswith("lc_abort") else (10.0 if manual_lever_remind else 6.0)
      if (inp.now_s - last_same_ts) >= same_key_gap:
        min_gap = self.MIN_WARN_SOUND_GAP_S if severity == "warning" else self.MIN_GLOBAL_SOUND_GAP_S
        sound_out = sound if (inp.now_s - self._last_sound_ts) >= min_gap else "none"
        self._alert_id += 1
        self._active_alert = (alert1, alert2, sound_out)
        self._last_event_key = event_key
        self._last_event_ts = inp.now_s
        self._event_last_ts[event_key] = inp.now_s
        if sound_out != "none":
          self._last_sound_ts = inp.now_s
      else:
        self._last_event_key = event_key
    elif not alert1:
      # 팝업 없는 상태(순항·사전 대기·감속)로 돌아오면 이전 팝업 문구 즉시 비우기
      self._active_alert = ("", "", "none")
      if event_key in ("cruise_hwy", "cruise_city", "off"):
        self._last_event_key = event_key

    self._last_mode = out.mode
    a1, a2, snd = self._active_alert if out.mode != "OFF" else ("", "", "none")
    return DriverGuidanceEvent(
        badge_text=badge,
        status_text=status_text,
        alert_text1=a1,
        alert_text2=a2,
        alert_sound=snd,
        alert_id=self._alert_id,
        severity=severity,
    )
