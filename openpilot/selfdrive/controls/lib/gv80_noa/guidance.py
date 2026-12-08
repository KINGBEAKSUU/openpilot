"""GV80 NOA/NOD 운전자 화면 배지·팝업·소리 안내 매퍼.

- 콤마 화면 상시 배지(현재 적용된 모드·동작 상태) 생성
- 중요 주행 이벤트 전환 시 중복 없이 한국어 팝업 텍스트 + soundd AudibleAlert 이름 발행
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Tuple

from openpilot.selfdrive.controls.lib.gv80_noa.planner import GV80NoaInputs, GV80NoaOutput, NoaState


@dataclass(frozen=True)
class DriverGuidanceEvent:
  badge_text: str
  status_text: str
  alert_text1: str
  alert_text2: str
  alert_sound: str    # AudibleAlert 이름 ("none", "engage2", "laneChange", "audioTurn", "bsdWarning", "stopping", "speedDown", "radarCutin")
  alert_id: int
  severity: str       # "normal" | "action" | "caution" | "warning"


class GV80DriverGuidanceTracker:
  """상태 전이를 추적해 운전자에게 꼭 필요한 순간에만 화면·소리 안내를 발행."""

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
      base = "고속도로 NOA"
    elif out.mode == "CITY_NOD":
      base = "시내·국도 NOD"
    elif out.mode == "GRACEFUL_EXIT":
      base = "NOA 안전 해제중"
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
  def _classify_event(inp: GV80NoaInputs, out: GV80NoaOutput) -> Tuple[str, str, str, str, str, str]:
    """(event_key, status_text, alert1, alert2, sound_name, severity) 반환."""
    reason = out.reason or ""
    dist_m = inp.dist_to_turn_m
    dist_str = f"{dist_m / 1000.0:.1f}km" if dist_m >= 1000.0 else f"{int(round(dist_m))}m"

    if out.mode == "GRACEFUL_EXIT":
      return ("graceful_exit", "부드럽게 일반 주행으로 전환합니다", "NOA 해제", "속도를 부드럽게 복귀합니다", "prompt", "caution")

    if reason == "driver_steering_override":
      return ("driver_yield", "운전자 조향 개입 · 제어 양보", "", "", "none", "caution")

    if reason == "e2e_traffic_light_stop":
      return ("red_stop", "신호등 빨간불 자동 정지", "신호등 정지", "전방 적색 신호에 맞춰 감속 정지합니다", "stopping", "caution")

    if out.state == NoaState.SAFETY_HOLD_DECEL:
      if reason.startswith("lc_abort:"):
        return ("lc_abort", "차선변경 중 위험 감지 · 안전 복귀", "차선변경 중단", "주변 차량 급접근으로 차로를 유지합니다", "bsdWarning", "warning")
      if "rear_fast_ttc" in reason:
        return ("hold_rear_fast", "후방 고속 접근 차량 감지 · 대기", "후방 고속 차량 주의", "안전 확보 후 차선을 변경합니다", "bsdWarning", "warning")
      if "bsd_blocked" in reason or "corner_near" in reason:
        return ("hold_bsd", "측방 차량 감지 · 차선변경 대기", "측방 차량 주의", "옆 차로 차량 통과 후 이동합니다", "bsdWarning", "warning")
      if "wall_blocked" in reason or "freespace_stale" in reason:
        return ("hold_wall", "측방 벽면·가드레일 감지 · 대기", "측방 여유 공간 부족", "차선변경을 보류합니다", "bsdWarning", "warning")
      if "blue_bus_lane" in reason:
        return ("hold_bus_lane", "버스전용차로(청색선) 감지 · 진입 차단", "버스전용차로 진입 차단", "전용차로 구간에서는 차선을 유지합니다", "none", "caution")
      if "solid_line" in reason or "yellow_line" in reason:
        return ("hold_line", "실선·중앙선 구간 · 차선변경 대기", "실선 구간 대기", "점선 구간 진입 후 이동합니다", "none", "caution")
      return ("hold_other", "안전 확인 중 · 부드럽게 대기", "주변 안전 확인 중", "여유 공간 확보 후 이동합니다", "speedDown", "caution")

    if out.state == NoaState.PRE_BLINK_CHECK:
      dir_ko = "좌측" if ("left" in out.blinker_req or "LEFT" in out.debug_summary) else "우측"
      if "_need_driver_confirm_no_bsm" in reason:
        return (
            f"confirm_nobsm_{dir_ko}",
            f"후방 센서 없음 · 사이드미러 확인 후 {dir_ko} 깜박이",
            f"후방 확인 후 {dir_ko} 깜박이",
            "후방 센서가 없어 직접 깜박이를 켜면 차선을 변경합니다",
            "laneChange",
            "caution",
        )
      if "_need_manual_blinker" in reason:
        return (
            f"ask_blink_{dir_ko}",
            f"{dir_ko} 깜박이 필요 · 미조작 시 안전마진 확인 후 자동 이동",
            f"{dir_ko} 깜박이를 켜주세요",
            "미조작 시 안전거리 확인 후 자동으로 차선을 바꿉니다",
            "laneChange",
            "caution",
        )
      if reason.startswith("ramp_exit"):
        return (f"pre_ramp_{dir_ko}", f"출구 {dist_str} 앞 · {dir_ko} 미리 이동 준비", f"{dir_ko} 차선변경 준비", f"출구 {dist_str} 앞 · 안전 확인 완료", "laneChange", "action")
      if reason.startswith("overtake_return"):
        return (f"pre_return_{dir_ko}", "추월 완료 · 우측 주행차로 복귀 준비", "주행차로 복귀 준비", "우측 차로 안전 확인 완료", "laneChange", "action")
      if reason.startswith("overtake"):
        return (f"pre_overtake_{dir_ko}", f"저속 선행차 · {dir_ko} 추월 준비", f"{dir_ko} 추월 준비", "전·후방 100m 레이더 안전 확인 완료", "laneChange", "action")
      return (f"pre_city_{dir_ko}", f"교차로 {dist_str} 앞 · {dir_ko} 차로 준비", f"{dir_ko} 차로 이동 준비", f"교차로 {dist_str} 앞 미리 이동합니다", "laneChange", "action")

    if out.state == NoaState.EXECUTE_LANE_CHANGE:
      dir_ko = "좌측" if out.desire == "laneChangeLeft" or "LC_LEFT" in out.debug_summary else "우측"
      if "_auto_margin_exec" in reason:
        return (
            f"exec_margin_{dir_ko}",
            f"안전마진 확보 · {dir_ko} 자동 차선변경 중",
            f"안전 확인 · {dir_ko} 자동 이동",
            "충분한 안전거리를 확인해 자동으로 차선을 변경합니다",
            "laneChange",
            "action",
        )
      return (f"exec_lc_{dir_ko}", f"{dir_ko} 차선변경 실행 중", f"{dir_ko} 차선변경 중", "편안하게 차로를 이동합니다", "none", "action")

    if out.state == NoaState.CITY_TURN_EXEC:
      dir_ko = "좌회전" if "LEFT" in out.debug_summary else "우회전"
      detail = "N16 지도로 교차로를 회전합니다" if reason == "city_turn_hybrid_nav_map" else "안전 확인 후 교차로를 회전합니다"
      return (f"city_turn_{dir_ko}", f"교차로 {dir_ko} 진입", f"교차로 {dir_ko}", detail, "audioTurn", "action")

    if reason == "keep:tollgate_keep":
      tg_d = int(round(inp.tollgate_dist_m))
      return (
          "tollgate_protect",
          f"하이패스 {tg_d}m 앞 · 차로 유지 및 전방 주시",
          "하이패스(요금소) 접근",
          f"{tg_d}m 앞 · 부드럽게 감속하며 차로를 유지합니다",
          "speedDown",
          "caution",
      )

    if reason == "keep:narrow_merge_keep":
      return (
          "narrow_merge_protect",
          "합류·협소 구간 · 차로 유지 및 주의 주행",
          "",
          "",
          "none",
          "caution",
      )

    if reason == "keep:wide_plaza_keep":
      return (
          "wide_plaza_protect",
          "광장 구간 감지 · 자동 추월 보류 및 차로 유지",
          "",
          "",
          "none",
          "normal",
      )

    if out.state == NoaState.RAMP_DECEL_EXIT:
      return ("ramp_decel", f"출구 램프 접근 · {out.v_target_ms * 3.6:.0f}km/h 스무스 감속", "램프 조기 감속", "부드럽게 속도를 줄입니다", "speedDown", "caution")

    if inp.can_sensors.oem_school_zone_active:
      return ("school_zone", "스쿨존 감지 · 30km/h 감속", "스쿨존 감속", "30km/h 이하로 부드럽게 주행합니다", "speedDown", "caution")

    if inp.can_sensors.oem_speed_bump_active:
      return ("speed_bump", "과속방지턱 감지 · 부드러운 감속", "방지턱 감속", "미리 속도를 줄입니다", "speedDown", "caution")

    if out.state == NoaState.CITY_TURN_APPROACH:
      return ("city_approach", f"교차로 {dist_str} 앞 · 감속 접근 중", "교차로 접근 감속", f"{dist_str} 앞 회전을 준비합니다", "speedDown", "caution")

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

    # 도로 진입 최초 안내 (OFF -> HIGHWAY_NOA / CITY_NOD 진입 시에만 1회 음성·팝업; 고속<->시내 전환은 배지만 조용히 변경)
    if out.mode in ("HIGHWAY_NOA", "CITY_NOD") and self._last_mode == "OFF":
      mode_title = "고속도로 NOA 적용" if out.mode == "HIGHWAY_NOA" else "시내·국도 NOD 적용"
      mode_sub = "N16 지도 하이브리드로 주행합니다" if hybrid_nav_map else "전·후방 100m 레이더로 안전 주행합니다"
      if out.dry_run:
        mode_sub = "시험 주행 모드 (화면 표시만)"
      self._alert_id += 1
      self._active_alert = (mode_title, mode_sub, "engage2")
      self._last_event_key = f"mode_{out.mode}"
      self._last_event_ts = inp.now_s
      self._last_sound_ts = inp.now_s
    elif alert1 and event_key != self._last_event_key:
      # 보류(hold_*) 계열은 잠깐 CRUISE_KEEP을 거쳤다 돌아와도 12초 내 중복 팝업/소리 억제
      last_same_ts = self._event_last_ts.get(event_key, -100.0)
      same_key_gap = 12.0 if event_key.startswith("hold_") else 0.0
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
    elif not alert1 and event_key in ("cruise_hwy", "cruise_city", "off"):
      # 일반 순항으로 복귀하면 다음 새 이벤트가 다시 정상 알림되도록 키 초기화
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
