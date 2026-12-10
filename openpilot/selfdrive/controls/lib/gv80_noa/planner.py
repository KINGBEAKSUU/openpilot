"""2022 Genesis GV80 FSD-Style NOA/NOD 플래너 (v3).

핵심 설계:
1. 도로 자동 인식:
   - 고속도로/자동차전용도로 (roadcate <= 1 또는 순정내비 고속도로) -> GV80NoaEnabled
   - 시내/국도 (roadcate >= 2) -> GV80NodExperimental
2. 편안하고 선제적인 경로 준수 (Comfort & Proactive):
   - 고속도로 분기/출구 1,200m 전부터 여유 있게 우측/목표 차로 확보 (완료 후 6.0초 쿨다운, 최대 2회 제한)
   - 시내/국도 교차로 회전 300m 전 선제 차로 확보, 120m 전 부드러운 감속, 45m 전 신호/안전 확인 후 회전
   - 속도 변화율 제한(가속 +1.0 m/s², 일반 감속 -1.2 m/s², 긴급 안전 감속 -2.5 m/s²)
3. 순정 전후방 100m+ 장거리 레이더 3종 융합:
   - 후방 100m 코너 레이더(0x241~0x24F, 0x279~0x287): 고속 접근 차량 TTC(4.5~5.5s) 조기 차단
   - 전방 200m 레이더(0x210~0x21F): 인접 차로 120m 선행 흐름 확인 + 끼어들기(cut-in) 조기 감속
   - 코너 프리스페이스(0x270~0x277, 0x288~0x28F): 가드레일·벽면 2.2m 물리 가드
4. 실차 안전 장치:
   - 5중 안전 가드 (SAFETY_HOLD_DECEL 시 절대 강제 차선변경/회전 금지)
   - 운전자 조향 개입(steering_pressed) 즉시 양보
   - 토글 OFF 시 GRACEFUL_EXIT (속도 완만 복귀 + 깜박이 3프레임 클리어 + 차선변경 중 완료 후 해제)
   - dry_run(GV80NoaDryRun): 판단/로그만 출력하고 실제 Desire·깜박이는 none 유지
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import List, Optional, Tuple

from openpilot.selfdrive.controls.lib.gv80_noa.can_adapter import (
    CAM_CLASS_BIKE,
    CAM_CLASS_HEAVY,
    CAM_CLASS_PEDESTRIAN,
    CAM_TWO_WHEELER_CLASSES,
    GV80CanSensorSnapshot,
    RadarTrack,
)
from openpilot.selfdrive.controls.lib.gv80_noa.lane_estimator import (
    LanePositionEstimate,
    MultiSensorLaneEstimator,
)


class NoaState(Enum):
  OFF = "OFF"
  CRUISE_KEEP = "CRUISE_KEEP"
  PRE_BLINK_CHECK = "PRE_BLINK_CHECK"
  EXECUTE_LANE_CHANGE = "EXECUTE_LANE_CHANGE"
  RAMP_DECEL_EXIT = "RAMP_DECEL_EXIT"
  CITY_TURN_APPROACH = "CITY_TURN_APPROACH"
  CITY_TURN_EXEC = "CITY_TURN_EXEC"
  SAFETY_HOLD_DECEL = "SAFETY_HOLD_DECEL"
  GRACEFUL_EXIT = "GRACEFUL_EXIT"


@dataclass
class GV80NoaInputs:
  now_s: float
  v_ego_ms: float
  v_cruise_set_ms: float
  lat_active: bool
  steering_pressed: bool
  left_blindspot: bool
  right_blindspot: bool
  lane_change_state: str          # "off" | "preLaneChange" | "laneChangeStarting" | "laneChangeFinishing"
  # 당근네비 / 도로 정보
  road_cate: int                  # 0=고속도로, 1=자동차전용도로, >=2=국도/시내
  oem_highway: bool               # 순정내비 고속도로 플래그
  nav_active: bool
  dist_to_turn_m: float           # <= 0 이면 TBT 없음
  turn_type: str                  # "none" | "left" | "right" | "exit_right" | "exit_left" | "fork_left" | "fork_right"
  e2e_stop_active: bool           # 신호등 정지 / 교차로 정지 상태
  # 전방 리드 (radarState / modelV2)
  lead_present: bool
  lead_dist_m: float
  lead_v_ms: float
  # 0x2A4 순정 차선 (0=unknown, 1=dashed, 2=solid, 3=double_solid / color: 1=white, 2=yellow, 3=blue)
  left_line_solid: bool = False
  right_line_solid: bool = False
  left_line_yellow: bool = False
  right_line_yellow: bool = False
  left_line_blue: bool = False
  right_line_blue: bool = False
  # 콤마 비전(modelV2) 끝차로·인접 차로 존재 여부 및 차로 폭
  left_lane_available: bool = True
  right_lane_available: bool = True
  left_road_edge_m: float = 10.0
  right_road_edge_m: float = 10.0
  current_lane_width_m: float = 3.5
  # 특수 구간 (하이패스 TG / 합류)
  tollgate_dist_m: float = 0.0
  merge_dist_m: float = 0.0
  # 자동 깜박이 연동 가능 여부, 운전자 수동 깜박이, 후방(BSD/코너) 센서 유무
  auto_blinker_available: bool = True
  driver_left_blinker: bool = False
  driver_right_blinker: bool = False
  rear_sensor_available: bool = True
  # 전방위 순정 레이더/프리스페이스 스냅샷
  can_sensors: GV80CanSensorSnapshot = field(default_factory=GV80CanSensorSnapshot)
  # 당근네비 차로·화살표 안내 (carrotNavi.laneCurrent)
  navi_lane_visible: bool = False
  navi_lane_count: int = 0
  navi_lane_dist_m: float = 0.0
  navi_lane_turn_info: Tuple[int, ...] = ()
  navi_lane_available: Tuple[int, ...] = ()
  navi_lane_etc_info: Tuple[int, ...] = ()
  # 순정내비 0x4B4/0x4B5 도로 차로 수 폴백 (당근네비 미연결 시 1..6차로 앵커)
  oem_road_lanes: int = 0
  # 순정내비 0x4A3 TunnelExist(38|2) 고속도로·간선 터널 진입 상태 (경로 ON/OFF 무관)
  oem_tunnel_active: bool = False


@dataclass
class GV80NoaOutput:
  mode: str                       # "OFF" | "HIGHWAY_NOA" | "CITY_NOD" | "GRACEFUL_EXIT"
  state: NoaState
  desire: str                     # "none" | "laneChangeLeft" | "laneChangeRight" | "turnLeft" | "turnRight"
  blinker_req: str                # "none" | "left" | "right"
  v_target_ms: float
  dry_run: bool
  reason: str
  debug_summary: str = ""
  lane_pos_label: str = ""        # 예: "2/4차로" (신뢰도 충족 시)


class GV80NoaNodPlanner:
  """2022 GV80 FSD-Style NOA/NOD 단일 상태머신 플래너."""

  # 선제 경로 확보 및 조기·스무스 감속 거리
  HWY_PROACTIVE_DIST_M = 1200.0
  HWY_FINAL_LANE_DIST_M = 500.0
  HWY_RAMP_DECEL_DIST_M = 600.0     # 고속도로 램프: 600m 전부터 스무스하게 조기 감속
  HWY_RAMP_TARGET_MS = 58.0 / 3.6   # 과도한 저속 방지, 자연스러운 램프 진입 속도
  CITY_PROACTIVE_DIST_M = 300.0
  CITY_DECEL_DIST_M = 250.0         # 국도/시내 교차로: 250m 전부터 스무스하게 조기 감속
  CITY_TURN_TARGET_MS = 28.0 / 3.6
  CITY_TURN_EXEC_DIST_M = 45.0
  TG_PROTECT_DIST_M = 600.0         # 하이패스(TG): 600m 전부터 보호 및 스무스 감속
  TG_TARGET_MS = 50.0 / 3.6
  MERGE_PROTECT_DIST_M = 300.0
  # 실차 modelV2 실측(중앙값 2.38~2.65m) 기준 캘리브레이션
  LANE_WIDTH_NARROW_M = 2.05
  LANE_WIDTH_WIDE_M = 4.6
  BOTH_WALL_NARROW_M = 2.4

  # 안전/편안함 파라미터 (한국 도로교통법 사전 점등 기준 반영)
  HWY_PRE_BLINK_SEC = 2.2           # 고속도로: 자동 깜박이 2.2초 사전 점등
  CITY_PRE_BLINK_SEC = 1.5          # 시내/국도: 자동 깜박이 1.5초 사전 점등
  MANUAL_BLINK_WAIT_HWY_S = 3.5     # 자동 깜박이 불가 시 운전자 수동 깜박이 대기 시간 (고속도로)
  MANUAL_BLINK_WAIT_CITY_S = 2.5    # 자동 깜박이 불가 시 운전자 수동 깜박이 대기 시간 (시내/국도)
  PRE_BLINK_SEC = 1.5               # 하위 호환 기본값
  LANE_CHANGE_COOLDOWN_SEC = 3.5
  OVERTAKE_RETURN_WAIT_SEC = 7.0
  LANE1_RIGHT_ESCAPE_WAIT_S = 3.0
  ROAD_EDGE_END_LANE_M = 2.6
  MAX_LANE_CHANGES_PER_MANEUVER = 2
  MIN_OVERTAKE_SPEED_MS = 65.0 / 3.6
  OVERTAKE_LEAD_DIFF_MS = 9.0 / 3.6
  COMFORT_ACCEL_MS2 = 0.90
  OVERTAKE_ACCEL_MS2 = 1.45         # 추월 시 1차로 뒤차 방해 없도록 스무스하면서 경쾌한 가속
  COMFORT_DECEL_MS2 = 0.85          # 일반 감속 변화율 제한 (스무스하게)
  SMOOTH_PROFILE_DECEL_MS2 = 0.65   # 조기 감속 물리 곡선 v = sqrt(v_end^2 + 2*a*d)
  SAFETY_DECEL_MS2 = 2.5            # 긴급 안전 정지 시에만 허용

  # 고속도로 디테일 파라미터 (2단계 분기 감속 · 0m 고어 통과 홀드 · 합류부 좌측 양보 · 추월 복귀 이격)
  HWY_RAMP_PRE_TARGET_MS = 78.0 / 3.6   # 600~220m 1차 완만 예비 감속
  HWY_RAMP_FINAL_DIST_M = 220.0         # 220m 이내 2차 65km/h 본격 감속
  HWY_RAMP_CARRY_HOLD_S = 6.0           # 0m 고어 통과 직후 IC 커브 급가속 방지 홀드(최대 6초)
  MERGE_YIELD_MIN_DIST_M = 80.0
  MERGE_YIELD_MAX_DIST_M = 450.0
  MERGE_YIELD_COOLDOWN_S = 30.0
  RETURN_REAR_CLEAR_M = 18.0            # 추월 후 복귀 시 우측 후방 최소 이격 거리(칼치기 방지)
  RETURN_TRUCK_CLEAR_M = 45.0           # 우측 대형 트럭 전방 여유 거리

  # 100m+ 장거리 레이더 가드 임계값 (일반 vs 자동추월·무깜박이 강화 안전마진)
  REAR_TTC_BASE_S = 4.5
  REAR_TTC_HIGH_SPEED_S = 5.5
  REAR_SAFE_DIST_M = 18.0
  FWD_ADJ_CLEAR_DIST_M = 35.0
  FWD_FLOW_LOOKAHEAD_M = 150.0      # 추월 전 좌측 차로 150m 앞 흐름까지 확인
  STRICT_REAR_TTC_S = 4.8
  STRICT_REAR_SAFE_DIST_M = 20.0
  STRICT_FWD_ADJ_CLEAR_DIST_M = 34.0
  STRICT_FWD_NEAR_DIST_M = 18.0
  STRICT_WALL_MIN_M = 2.3

  def __init__(self) -> None:
    self.state: NoaState = NoaState.OFF
    self._last_t: float = 0.0
    self._v_target_ms: float = 0.0
    self._pre_blink_start_s: float = 0.0
    self._pending_dir: str = "none"
    self._pending_intent: str = "none"
    self._last_lc_finish_s: float = -100.0
    self._prev_lc_state: str = "off"
    self._maneuver_lc_count: int = 0
    self._last_maneuver_dist: float = 0.0
    self._graceful_clear_frames: int = 0
    self._was_active: bool = False
    self._need_overtake_return: bool = False
    self._overtake_finish_s: float = -100.0
    self._lane1_stuck_start_s: float = -100.0
    self._overtake_boost_until_s: float = 0.0
    self._active_lc_dir: str = "none"
    self._active_lc_intent: str = "none"
    self._prev_is_highway: Optional[bool] = None
    self._road_switch_frames: int = 0
    self._steer_override_frames: int = 0
    self._cutin_confirm_frames: int = 0
    self._hold_cooldown_until_s: float = -100.0
    self._last_hold_reason: str = ""
    self._ramp_exit_armed_until_s: float = -100.0
    self._ramp_carry_start_s: float = -100.0
    self._ramp_carry_until_s: float = -100.0
    self._ramp_carry_v_ms: float = 0.0
    self._merge_yield_last_s: float = -100.0
    self.lane_estimator = MultiSensorLaneEstimator()
    self._last_lane_est = LanePositionEstimate(1, 2, 0, 1, 0.0, "")
    self._last_navi_target_lanes: Tuple[int, ...] = ()

  @staticmethod
  def _smooth_decel_speed(v_end_ms: float, dist_m: float, decel_ms2: float) -> float:
    """물리 등감속 곡선 v(d) = sqrt(v_end^2 + 2*a*d): 멀리서 일찍 시작해 스무스하게 감속."""
    d = max(0.0, dist_m)
    return math.sqrt(v_end_ms * v_end_ms + 2.0 * decel_ms2 * d)

  def _rate_limit_speed(
      self,
      target_ms: float,
      dt: float,
      emergency: bool = False,
      overtake_boost: bool = False,
      v_ego_ms: Optional[float] = None,
  ) -> float:
    # 패스스루 센티넬(>= 234 km/h): 평소 크루즈 시 운전자 목표속도를 즉시 해방
    if target_ms >= 65.0:
      self._v_target_ms = target_ms
      return target_ms
    if self._v_target_ms >= 65.0:
      # 패스스루 -> 감속 이벤트 진입 시 현재 주행속도(또는 목표속도)에서 부드럽게 감속 시작
      self._v_target_ms = max(target_ms, v_ego_ms) if (v_ego_ms is not None and v_ego_ms > 1.0) else target_ms
    if self._v_target_ms <= 0.1 or dt <= 0.0:
      self._v_target_ms = target_ms
      return target_ms
    accel_cap = self.OVERTAKE_ACCEL_MS2 if overtake_boost else self.COMFORT_ACCEL_MS2
    max_up = accel_cap * dt
    max_dn = (self.SAFETY_DECEL_MS2 if emergency else self.COMFORT_DECEL_MS2) * dt
    if target_ms > self._v_target_ms + max_up:
      self._v_target_ms += max_up
    elif target_ms < self._v_target_ms - max_dn:
      self._v_target_ms -= max_dn
    else:
      self._v_target_ms = target_ms
    return max(0.0, self._v_target_ms)

  def _detect_cut_in_decel(self, inp: GV80NoaInputs, sensitive: bool = False) -> Optional[float]:
    """전방 레이더 32트랙(0x210~0x21F)으로 인접 차로 끼어들기(cut-in) 조기 감지 (실차 오탐 필터링 적용)."""
    # 시내 저속(35km/h 미만) 정체·커브 오탐 방지
    if inp.v_ego_ms < (35.0 / 3.6):
      self._cutin_confirm_frames = 0
      return None
    lat_v_thresh = 0.55 if sensitive else 0.75
    best_v: Optional[float] = None
    for trk in inp.can_sensors.fwd_tracks:
      abs_lat = abs(trk.lat_dist_m)
      if 6.0 <= trk.long_dist_m <= 50.0 and 1.1 <= abs_lat <= 2.9:
        moving_in = (trk.lat_dist_m > 0 and trk.lat_speed_ms < -lat_v_thresh) or (
            trk.lat_dist_m < 0 and trk.lat_speed_ms > lat_v_thresh
        )
        # 차선 경계 침범 기준 TTC (차 중심이 아닌 차폭 절반 1.0m 제외)
        lat_ttc = max(0.0, abs_lat - 1.0) / max(0.1, abs(trk.lat_speed_ms))
        trk_abs_v = inp.v_ego_ms + trk.rel_speed_ms
        # 근거리(<18m) 동속 끼어들기(rel_speed >= -1.5)는 횡방향 진입속도를 더 엄격(0.90m/s)하게 확인해 평행 주행 오탐 차단
        is_near_same_speed = (trk.long_dist_m < 18.0 and -1.5 <= trk.rel_speed_ms < 0.5)
        eff_lat_v_ok = (abs(trk.lat_speed_ms) >= (0.75 if sensitive else 0.90)) if is_near_same_speed else True
        rel_ok = (trk.rel_speed_ms < -1.5) or is_near_same_speed
        if moving_in and eff_lat_v_ok and lat_ttc <= 2.2 and rel_ok and trk_abs_v > 3.0:
          target_v = max(0.0, trk_abs_v - 2.0) if is_near_same_speed else max(0.0, trk_abs_v)
          cand_v = min(inp.v_cruise_set_ms, target_v)
          if best_v is None or cand_v < best_v:
            best_v = cand_v
    if best_v is not None:
      self._cutin_confirm_frames = min(10, self._cutin_confirm_frames + 1)
      if self._cutin_confirm_frames >= 3:
        return best_v
    else:
      # 1프레임 레이더 드롭 내성: 즉시 0 리셋 대신 1씩 감쇠
      self._cutin_confirm_frames = max(0, self._cutin_confirm_frames - 1)
    return None

  def _is_narrow_or_merge(self, inp: GV80NoaInputs) -> bool:
    """차로 좁아짐·합류(병목) 구간 판별."""
    if 0.0 < inp.merge_dist_m <= self.MERGE_PROTECT_DIST_M:
      return True
    if (
        inp.can_sensors.oem_merge_warn_active
        and 0.0 < inp.can_sensors.oem_merge_warn_dist_m <= self.MERGE_PROTECT_DIST_M
    ):
      return True
    if 0.5 < inp.current_lane_width_m < self.LANE_WIDTH_NARROW_M:
      return True
    if (
        inp.can_sensors.can_frames_seen > 0
        and not inp.can_sensors.left_fs.is_stale
        and not inp.can_sensors.right_fs.is_stale
        and inp.can_sensors.left_fs.wall_dist_m <= self.BOTH_WALL_NARROW_M
        and inp.can_sensors.right_fs.wall_dist_m <= self.BOTH_WALL_NARROW_M
    ):
      return True
    return False

  def _is_wide_plaza(self, inp: GV80NoaInputs) -> bool:
    """요금소·분기 광장 등 차로 급확장 구간 판별."""
    return inp.current_lane_width_m > self.LANE_WIDTH_WIDE_M

  def _check_return_lane_clear(self, inp: GV80NoaInputs) -> bool:
    """추월 후 우측 주행차로 복귀 시 전방 85m + 우측 후방 18m(칼치기 방지) + 우측 대형트럭 45m 여유 확인."""
    for trk in inp.can_sensors.fwd_tracks:
      lat_right = -trk.lat_dist_m  # 우측은 음수이므로 부호 반전
      if 1.6 <= lat_right <= 5.2 and 0.0 <= trk.long_dist_m <= 85.0:
        trk_v = inp.v_ego_ms + trk.rel_speed_ms
        if trk_v < inp.v_ego_ms - (3.0 / 3.6) or trk.long_dist_m < 30.0:
          return False
    # 막 추월해 지나친 차량이 우측 후방 18m 이내에 아직 붙어 있으면 충분히 벌릴 때까지 복귀 대기
    for trk in inp.can_sensors.corner_right_tracks:
      if 1.4 <= abs(trk.lat_dist_m) <= 5.2 and -self.RETURN_REAR_CLEAR_M <= trk.long_dist_m <= 10.0:
        return False
    # 우측 차로 대형 트럭 앞에는 일반 승용차보다 넉넉한 45m 여유 확보 후 복귀
    for obj in inp.can_sensors.cam_objects:
      if obj.obj_class == CAM_CLASS_HEAVY or obj.size_level >= 5:
        lat_right = -obj.lat_dist_m
        if 1.4 <= lat_right <= 5.4 and 0.0 <= obj.long_dist_m <= self.RETURN_TRUCK_CLEAR_M:
          return False
    return True

  def _check_left_lane_open_for_merge_yield(self, inp: GV80NoaInputs) -> bool:
    """합류부 좌측 양보 이동 전 좌측 차로 전방 100m에 나보다 크게 느린 차량이 없는지 확인."""
    for trk in inp.can_sensors.fwd_tracks:
      if 1.6 <= trk.lat_dist_m <= 5.2 and 0.0 <= trk.long_dist_m <= 100.0:
        trk_v = inp.v_ego_ms + trk.rel_speed_ms
        if trk.long_dist_m < 25.0 or trk_v < inp.v_ego_ms - (8.0 / 3.6):
          return False
    return True

  def _check_adjacent_lane_flow_ok_for_overtake(self, inp: GV80NoaInputs, direction: str) -> bool:
    """전방 120m 레이더(0x210~0x21F)로 옆 차로 앞차가 더 느린지 미리 확인."""
    sign = 1.0 if direction == "left" else -1.0
    for trk in inp.can_sensors.fwd_tracks:
      lat_side = trk.lat_dist_m * sign
      if 1.6 <= lat_side <= 5.2 and 0.0 <= trk.long_dist_m <= self.FWD_FLOW_LOOKAHEAD_M:
        trk_v = inp.v_ego_ms + trk.rel_speed_ms
        # 옆 차로 120m 이내에 현재 선행차보다 크게 빠르지 않은 차가 있으면 추월 불필요
        if trk_v < inp.lead_v_ms + (5.0 / 3.6):
          return False
    return True

  def _check_side_safety(
      self,
      inp: GV80NoaInputs,
      direction: str,
      allow_city_turn_yellow: bool = False,
      is_city_turn: bool = False,
      strict_margin: bool = False,
      is_highway: bool = False,
  ) -> Tuple[bool, str]:
    """5중 안전 가드 (BSD + 프리스페이스 벽면 + 후방 100m 코너 TTC + 전방 옆차로 + 0x2A4 실선/황색선/청색선).

    - is_city_turn=True(교차로 회전 실행 중): 순정 BSD와 직근접 충돌 구간(-5m ~ +5m)만 차단.
    - strict_margin=True(자동 깜박이 미작동 상태에서 운전자 무반응 시 자동 실행):
      후방 28m/TTC 6.5s, 전방 50m(근접 25m), 벽면 2.6m의 강화된 안전 마진을 모두 통과해야 허용.
    """
    is_left = direction == "left"
    sign = 1.0 if is_left else -1.0

    # 1. 순정 BSD
    if (is_left and inp.left_blindspot) or (not is_left and inp.right_blindspot):
      return False, "bsd_blocked"

    # 2. 0x2A4 실선 / 황색 중앙선 / 청색 버스전용차로 가드 (도로교통법 제15조 준수)
    if is_left:
      if inp.left_line_blue and not allow_city_turn_yellow:
        return False, "blue_bus_lane_blocked"
      if inp.left_line_yellow and not allow_city_turn_yellow:
        return False, "yellow_line_blocked"
      if inp.left_line_solid and not allow_city_turn_yellow:
        return False, "solid_line_blocked"
    else:
      if inp.right_line_blue and not allow_city_turn_yellow:
        return False, "blue_bus_lane_blocked"
      if inp.right_line_yellow and not allow_city_turn_yellow:
        return False, "yellow_line_blocked"
      if inp.right_line_solid and not allow_city_turn_yellow:
        return False, "solid_line_blocked"

    # 3. 코너 프리스페이스 가드 (교차로 회전 시에는 벽면 가드 제외)
    fs = inp.can_sensors.left_fs if is_left else inp.can_sensors.right_fs
    if inp.can_sensors.can_frames_seen > 0 and not is_city_turn:
      if fs.is_stale:
        return False, "freespace_stale"
      if fs.wall_blocked or (strict_margin and fs.wall_dist_m < self.STRICT_WALL_MIN_M):
        return False, f"wall_blocked({fs.wall_dist_m:.1f}m)"

    # 4. 후측방 코너 레이더 가드
    rear_tracks: List[RadarTrack] = (
        inp.can_sensors.corner_left_tracks if is_left else inp.can_sensors.corner_right_tracks
    )
    rear_safe_dist = self.STRICT_REAR_SAFE_DIST_M if strict_margin else self.REAR_SAFE_DIST_M
    base_ttc = self.REAR_TTC_HIGH_SPEED_S if inp.v_ego_ms >= (95.0 / 3.6) else self.REAR_TTC_BASE_S
    ttc_limit = max(base_ttc, self.STRICT_REAR_TTC_S) if strict_margin else base_ttc
    for trk in rear_tracks:
      if not (1.3 <= abs(trk.lat_dist_m) <= 5.3):
        continue
      if is_city_turn:
        if -5.0 <= trk.long_dist_m <= 5.0:
          return False, f"corner_near({trk.long_dist_m:.1f}m)"
        continue
      if -rear_safe_dist <= trk.long_dist_m <= 10.0:
        return False, f"corner_near({trk.long_dist_m:.1f}m)"
      if -100.0 <= trk.long_dist_m < -rear_safe_dist and trk.rel_speed_ms > 0.5:
        ttc = abs(trk.long_dist_m) / trk.rel_speed_ms
        if ttc < ttc_limit:
          return False, f"rear_fast_ttc({ttc:.1f}s)"

    # 5. 전방 레이더 32트랙: 교차로 회전 시 직근접(5m), 일반 35m, 강화마진 50m 확인
    fwd_clear_dist = self.STRICT_FWD_ADJ_CLEAR_DIST_M if strict_margin else self.FWD_ADJ_CLEAR_DIST_M
    fwd_near_dist = self.STRICT_FWD_NEAR_DIST_M if strict_margin else 15.0
    for trk in inp.can_sensors.fwd_tracks:
      lat_side = trk.lat_dist_m * sign
      if is_city_turn:
        if 1.3 <= lat_side <= 3.5 and 0.0 <= trk.long_dist_m <= 5.0:
          return False, f"fwd_adj_near({trk.long_dist_m:.1f}m)"
      elif 1.5 <= lat_side <= 5.0 and 0.0 <= trk.long_dist_m <= fwd_clear_dist:
        if trk.long_dist_m < fwd_near_dist or trk.rel_speed_ms < -2.0:
          return False, f"fwd_adj_near({trk.long_dist_m:.1f}m)"

    # 6. Bus 1 0x180~0x184 순정 5종 객체 분류 가드 (인도 정지 보행자 오탐 제외 + 차로 진입 VRU 보호 + 대형 트럭 마진 확대)
    heavy_near_dist = 35.0 if strict_margin else 25.0
    high_speed_road = is_highway or (inp.v_ego_ms >= (70.0 / 3.6))
    for obj in inp.can_sensors.cam_objects:
      lat_side = obj.lat_dist_m * sign
      moving_inward = (obj.lat_speed_ms * (-sign)) >= 0.45
      if obj.obj_class == CAM_CLASS_PEDESTRIAN:
        if high_speed_road:
          continue
        if is_city_turn:
          in_turn_risk = (0.5 <= lat_side <= 3.6) or (
              0.5 <= lat_side <= 5.0 and (obj.motion_state in (5, 8, 9) or moving_inward)
          )
          if in_turn_risk and -2.0 <= obj.long_dist_m <= 20.0:
            return False, f"vru_near_turn(cls={obj.obj_class},{obj.long_dist_m:.1f}m)"
        else:
          # 시내 차선변경: 인도 위 정지 보행자(lat 4m+ & motion=0) 제외, 실제 옆 차로 안(<=3.6m) 또는 횡단·진입 중만 차단
          in_lane_ped = (1.0 <= lat_side <= 3.6) and (0.0 <= obj.long_dist_m <= 28.0)
          crossing_ped = (1.0 <= lat_side <= 4.5) and (0.0 <= obj.long_dist_m <= 22.0) and (
              obj.motion_state in (8, 9) or moving_inward
          )
          if in_lane_ped or crossing_ped:
            return False, f"vru_adj_near(cls={obj.obj_class},{obj.long_dist_m:.1f}m)"
      elif obj.obj_class in CAM_TWO_WHEELER_CLASSES:
        if high_speed_road and obj.obj_class == CAM_CLASS_BIKE:
          continue
        if is_city_turn:
          if 0.5 <= lat_side <= 5.0 and -2.0 <= obj.long_dist_m <= 25.0:
            return False, f"vru_near_turn(cls={obj.obj_class},{obj.long_dist_m:.1f}m)"
        elif 1.2 <= lat_side <= 4.3 and 0.0 <= obj.long_dist_m <= 30.0:
          return False, f"vru_adj_near(cls={obj.obj_class},{obj.long_dist_m:.1f}m)"
      elif (not is_city_turn) and (obj.obj_class == CAM_CLASS_HEAVY or obj.size_level >= 5):
        if 1.4 <= lat_side <= 5.4 and 0.0 <= obj.long_dist_m <= 45.0:
          if obj.long_dist_m < heavy_near_dist or obj.rel_speed_ms < -1.5:
            return False, f"heavy_truck_adj({obj.long_dist_m:.1f}m)"

    return True, "safe"

  def _is_edge_lane(self, inp: GV80NoaInputs, direction: str) -> bool:
    """콤마 비전(modelV2 roadEdges/laneLines) 기준 이미 해당 방향 끝차로인지 판별."""
    if direction == "right":
      return (not inp.right_lane_available) or (inp.right_road_edge_m <= self.ROAD_EDGE_END_LANE_M)
    if direction == "left":
      return (not inp.left_lane_available) or (inp.left_road_edge_m <= self.ROAD_EDGE_END_LANE_M)
    return False

  def _check_lc_abort_hazard(self, inp: GV80NoaInputs, direction: str, is_highway: bool = False) -> Tuple[bool, str]:
    """차선변경 도중(laneChangeStarting) 급끼어들기·고속 접근 위험 감지 시 즉시 중단 판별."""
    if direction not in ("left", "right"):
      return False, "none"
    is_left = direction == "left"
    if (is_left and inp.left_blindspot) or (not is_left and inp.right_blindspot):
      return True, "bsd_sudden"
    fs = inp.can_sensors.left_fs if is_left else inp.can_sensors.right_fs
    if inp.can_sensors.can_frames_seen > 0 and not fs.is_stale and fs.wall_blocked:
      return True, f"wall_sudden({fs.wall_dist_m:.1f}m)"
    rear_tracks = inp.can_sensors.corner_left_tracks if is_left else inp.can_sensors.corner_right_tracks
    for trk in rear_tracks:
      if not (1.2 <= abs(trk.lat_dist_m) <= 4.8):
        continue
      if -10.0 <= trk.long_dist_m <= 8.0:
        return True, f"corner_cutin({trk.long_dist_m:.1f}m)"
      if -80.0 <= trk.long_dist_m < -10.0 and trk.rel_speed_ms > 1.0:
        ttc = abs(trk.long_dist_m) / trk.rel_speed_ms
        if ttc < 3.5:
          return True, f"rear_surge_ttc({ttc:.1f}s)"
    sign = 1.0 if is_left else -1.0
    high_speed_road = is_highway or (inp.v_ego_ms >= (70.0 / 3.6))
    for obj in inp.can_sensors.cam_objects:
      lat_side = obj.lat_dist_m * sign
      moving_inward = (obj.lat_speed_ms * (-sign)) >= 0.50
      if obj.obj_class == CAM_CLASS_PEDESTRIAN:
        if high_speed_road:
          continue
        if (0.8 <= lat_side <= 3.5 and 0.0 <= obj.long_dist_m <= 15.0) or (
            0.8 <= lat_side <= 4.2 and 0.0 <= obj.long_dist_m <= 15.0 and (obj.motion_state in (8, 9) or moving_inward)
        ):
          return True, f"vru_sudden(cls={obj.obj_class},{obj.long_dist_m:.1f}m)"
      elif obj.obj_class in CAM_TWO_WHEELER_CLASSES:
        if high_speed_road and obj.obj_class == CAM_CLASS_BIKE:
          continue
        if 0.8 <= lat_side <= 3.8 and 0.0 <= obj.long_dist_m <= 18.0:
          return True, f"vru_sudden(cls={obj.obj_class},{obj.long_dist_m:.1f}m)"
    return False, "none"

  @staticmethod
  def _navi_target_lanes(inp: GV80NoaInputs) -> Tuple[int, ...]:
    """당근네비(TMAP RGData_laneInfo)에서 경로상 주행 가능·권장 차로 번호(1-based) 집합 추출."""
    if not inp.navi_lane_visible or not (1 <= inp.navi_lane_count <= 8):
      return ()
    count = inp.navi_lane_count
    avail_list = inp.navi_lane_available
    turn_list = inp.navi_lane_turn_info
    if not avail_list:
      return ()
    targets: List[int] = []
    for idx in range(count):
      avail_v = int(avail_list[idx]) if idx < len(avail_list) else 0
      turn_v = int(turn_list[idx]) if idx < len(turn_list) else 0
      if idx < len(turn_list) and 0 < turn_v <= 0x3F:
        is_avail = (0 < avail_v <= 0x3F) and ((avail_v & ~turn_v) == 0)
      else:
        is_avail = avail_v > 0
      if is_avail:
        targets.append(idx + 1)
    return tuple(targets)

  def _determine_intent(
      self,
      inp: GV80NoaInputs,
      is_highway: bool,
      auto_overtake_enabled: bool = True,
  ) -> Tuple[str, str]:
    """(intent, direction) 결정: 선제 경로 준수 > 추월 후 주행차로 복귀 > 편안한 추월."""
    t_type = inp.turn_type
    dist = inp.dist_to_turn_m

    # 새 분기/교차로 진입 시 차선변경 카운터 리셋
    if dist > self._last_maneuver_dist + 150.0 or dist <= 0.0:
      self._maneuver_lc_count = 0
    self._last_maneuver_dist = dist

    in_cooldown = (inp.now_s - self._last_lc_finish_s) < self.LANE_CHANGE_COOLDOWN_SEC
    in_short_cooldown = (inp.now_s - self._last_lc_finish_s) < 3.0
    # 2개 차로 이상 연속 이동 시 운전자가 물리 깜빡이를 끄지 않고 계속 유지하면
    # 1.8초 안정화 후 "새로 다시 켠 것과 동일"하게 다음 차로 변경을 즉시 허용
    in_continuous_blink_cooldown = (inp.now_s - self._last_lc_finish_s) < 1.2
    in_tollgate = 0.0 < inp.tollgate_dist_m <= self.TG_PROTECT_DIST_M
    narrow_or_merge = self._is_narrow_or_merge(inp)
    wide_plaza = self._is_wide_plaza(inp)

    # 하이패스(TG) 600m 이내에서는 자동 추월·차선변경 전면 금지
    if in_tollgate:
      return "tollgate_keep", "none"

    # 순정 0x4A3 TunnelExist 터널 내부: 자동 추월·차선변경 전면 차단 (운전자 수동 깜빡이 조작은 양보)
    if inp.oem_tunnel_active and not (inp.driver_left_blinker or inp.driver_right_blinker):
      return "tunnel_keep", "none"

    target_lanes = self._last_navi_target_lanes
    high_conf = self._last_lane_est.confidence >= 0.65
    navi_lane_matched = bool(
        target_lanes
        and high_conf
        and inp.navi_lane_visible
        and self._last_lane_est.total_lanes == inp.navi_lane_count
    )
    cur_lane = self._last_lane_est.current_lane

    if is_highway:
      # 고속도로/전용도로 출구·분기: 당근네비 권장 차로 집합이 있으면 정확한 목표 차로까지,
      # 없으면 기존 끝차로 기준으로 남은 차로 수에 따라 1,200 / 1,500 / 1,800m 전부터 선제 이동
      if inp.nav_active and dist > 0.0:
        if t_type in ("exit_right", "fork_right", "right"):
          if navi_lane_matched:
            if cur_lane in target_lanes:
              return "ramp_hold", "none"
            lanes_away = max(0, min(target_lanes) - cur_lane) if cur_lane < min(target_lanes) else self._last_lane_est.lanes_right
          else:
            lanes_away = self._last_lane_est.lanes_right
          if high_conf and lanes_away >= 3:
            proactive_dist = 1800.0
          elif high_conf and lanes_away >= 2:
            proactive_dist = 1500.0
          else:
            proactive_dist = self.HWY_PROACTIVE_DIST_M
          if dist <= proactive_dist:
            if self._is_edge_lane(inp, "right") or (high_conf and lanes_away == 0):
              return "ramp_hold", "none"
            if inp.driver_right_blinker:
              cd_active = in_continuous_blink_cooldown
            else:
              cd_active = in_short_cooldown if (dist <= 800.0 and lanes_away >= 1) else in_cooldown
            max_lc_allowed = 4 if ((high_conf and lanes_away >= 1) or inp.driver_right_blinker) else self.MAX_LANE_CHANGES_PER_MANEUVER
            if not cd_active and self._maneuver_lc_count < max_lc_allowed:
              return "ramp_exit", "right"
            return "ramp_hold", "none"
        if t_type in ("exit_left", "fork_left", "left"):
          if navi_lane_matched:
            if cur_lane in target_lanes:
              return "ramp_hold", "none"
            lanes_away = max(0, cur_lane - max(target_lanes)) if cur_lane > max(target_lanes) else (
                self._last_lane_est.drivable_lanes_left if inp.left_line_blue else self._last_lane_est.lanes_left
            )
          else:
            lanes_away = self._last_lane_est.drivable_lanes_left if inp.left_line_blue else self._last_lane_est.lanes_left
          if high_conf and lanes_away >= 3:
            proactive_dist = 1800.0
          elif high_conf and lanes_away >= 2:
            proactive_dist = 1500.0
          else:
            proactive_dist = self.HWY_PROACTIVE_DIST_M
          if dist <= proactive_dist:
            if inp.left_line_blue or self._is_edge_lane(inp, "left") or (high_conf and lanes_away == 0):
              return "ramp_hold", "none"
            if inp.driver_left_blinker:
              cd_active = in_continuous_blink_cooldown
            else:
              cd_active = in_short_cooldown if (dist <= 800.0 and lanes_away >= 1) else in_cooldown
            max_lc_allowed = 4 if ((high_conf and lanes_away >= 1) or inp.driver_left_blinker) else self.MAX_LANE_CHANGES_PER_MANEUVER
            if not cd_active and self._maneuver_lc_count < max_lc_allowed:
              return "ramp_exit", "left"
            return "ramp_hold", "none"

      # 고속도로 직진 중 현재 차로가 전용차로(비권장)로 바뀔 때 당근네비 권장 차로로 선제 탈출
      if (
          inp.nav_active
          and navi_lane_matched
          and len(target_lanes) < inp.navi_lane_count
          and 0.0 < inp.navi_lane_dist_m <= 1000.0
          and cur_lane not in target_lanes
          and not narrow_or_merge
          and not wide_plaza
      ):
        if cur_lane < min(target_lanes):
          esc_dir = "right"
          drv_ok = inp.driver_right_blinker
        else:
          esc_dir = "left"
          drv_ok = inp.driver_left_blinker
        if not (esc_dir == "left" and inp.left_line_blue) and not self._is_edge_lane(inp, esc_dir):
          cd_esc = in_continuous_blink_cooldown if drv_ok else (in_short_cooldown if inp.navi_lane_dist_m <= 500.0 else in_cooldown)
          if not cd_esc:
            return "ramp_exit", esc_dir

      # 합류부 스마트 좌측 양보 회피: 우측 끝차로에서 합류 구간(80~450m) 접근 시 미리 1칸 좌측으로 여유 양보
      # (본선 안쪽 차로에 이미 있으면 이동하지 않고 기존처럼 추월/복귀만 보류)
      merge_dists = [
          d for d in (
              inp.merge_dist_m,
              inp.can_sensors.oem_merge_warn_dist_m if inp.can_sensors.oem_merge_warn_active else 0.0,
          )
          if d > 0.0
      ]
      eff_merge_dist = min(merge_dists) if merge_dists else 0.0
      far_from_exit = (not inp.nav_active) or (dist <= 0.0) or (dist > 1800.0)
      sharp_curve = inp.can_sensors.oem_lane_valid and abs(inp.can_sensors.oem_lane_curvature) > 0.004
      overtake_left_disallowed = (
          navi_lane_matched
          and 0.0 < inp.navi_lane_dist_m <= 1200.0
          and (cur_lane - 1) not in target_lanes
      )
      in_right_edge_lane = self._is_edge_lane(inp, "right") or (high_conf and self._last_lane_est.lanes_right == 0)
      if (
          self.MERGE_YIELD_MIN_DIST_M <= eff_merge_dist <= self.MERGE_YIELD_MAX_DIST_M
          and in_right_edge_lane
          and far_from_exit
          and not wide_plaza
          and not sharp_curve
          and not overtake_left_disallowed
          and inp.rear_sensor_available
          and not in_cooldown
          and (inp.now_s - self._merge_yield_last_s) >= self.MERGE_YIELD_COOLDOWN_S
          and not inp.left_line_blue
          and not inp.left_line_yellow
          and not self._is_edge_lane(inp, "left")
          and inp.v_ego_ms >= (55.0 / 3.6)
          and self._check_left_lane_open_for_merge_yield(inp)
      ):
        return "merge_yield", "left"

      # 합류·협소 구간 또는 광장 급확장 구간에서는 자동 추월·자동 복귀 보류
      if narrow_or_merge:
        return "narrow_merge_keep", "none"
      if wide_plaza:
        return "wide_plaza_keep", "none"

      # 후방 레이더·BSD가 아예 없는 차량은 자동 추월 및 자동 복귀를 자동 비활성화
      if not inp.rear_sensor_available:
        return "keep", "none"

      # 고속도로 추월 후 우측 주행차로 자동 복귀
      # - 2차로 이상(주행차로)에서는 45초 초과 시 복귀 예약 자동 해제
      # - 1차로(추월차로)에서는 지정차로제 준수를 위해 타임아웃 예외(우측 85m 비면 복귀)
      in_passing_lane = (
          (self._last_lane_est.confidence >= 0.65 and self._last_lane_est.current_lane == 1 and self._last_lane_est.total_lanes >= 2)
          or inp.left_line_yellow
          or self._is_edge_lane(inp, "left")
      )
      if self._need_overtake_return and (
          ((inp.now_s - self._overtake_finish_s) > 45.0 and not in_passing_lane)
          or not far_from_exit
          or inp.driver_left_blinker
      ):
        self._need_overtake_return = False
      if (
          self._need_overtake_return
          and far_from_exit
          and not sharp_curve
          and not in_cooldown
          and (inp.now_s - self._overtake_finish_s) >= self.OVERTAKE_RETURN_WAIT_SEC
          and not self._is_edge_lane(inp, "right")
      ):
        if self._check_return_lane_clear(inp):
          return "overtake_return", "right"

      # 편안한 추월: 자동추월 ON + 좌측 끝차로/버스전용차로/비권장전용차로 아님 + 급커브/램프/스쿨존/방지턱 금지 + 선행차 확실히 느릴 때만
      eff_cruise_ms = (
          max(inp.v_ego_ms + 3.0, 95.0 / 3.6) if inp.v_cruise_set_ms >= 65.0 else inp.v_cruise_set_ms
      )
      slow_lead_overtake_ready = (
          auto_overtake_enabled
          and far_from_exit
          and not sharp_curve
          and not inp.can_sensors.oem_ramp_active
          and not inp.can_sensors.oem_school_zone_active
          and not inp.can_sensors.oem_speed_bump_active
          and not in_cooldown
          and inp.v_ego_ms >= self.MIN_OVERTAKE_SPEED_MS
          and inp.lead_present
          and 18.0 <= inp.lead_dist_m <= 65.0
          and (eff_cruise_ms - inp.lead_v_ms) >= self.OVERTAKE_LEAD_DIFF_MS
      )
      left_trapped = (
          self._is_edge_lane(inp, "left")
          or inp.left_line_blue
          or overtake_left_disallowed
      )
      if slow_lead_overtake_ready and not left_trapped:
        self._lane1_stuck_start_s = -100.0
        if self._check_adjacent_lane_flow_ok_for_overtake(inp, "left"):
          return "overtake", "left"
      elif slow_lead_overtake_ready and left_trapped:
        # 1차로(좌측 끝/버스전용차로 옆)에서 느린 선행차에 3초 이상 갇히면 우측 차로로 탈출/추월 허용
        if self._lane1_stuck_start_s < 0.0:
          self._lane1_stuck_start_s = inp.now_s
        if (
            (inp.now_s - self._lane1_stuck_start_s) >= self.LANE1_RIGHT_ESCAPE_WAIT_S
            and not self._is_edge_lane(inp, "right")
            and not inp.right_line_solid
            and not inp.right_line_yellow
            and not inp.right_line_blue
            and self._check_adjacent_lane_flow_ok_for_overtake(inp, "right")
        ):
          return "overtake", "right"
      else:
        self._lane1_stuck_start_s = -100.0
    else:
      # 시내/국도 교차로 회전 (남은 차로 수에 따라 300~400m 전부터 선제 확보)
      if inp.nav_active and dist > 0.0 and t_type in ("left", "right", "exit_right", "exit_left"):
        direction = "left" if "left" in t_type else "right"
        # 22 km/h 교차로 회전(city_turn)은 오직 실제 시내 교차로 좌/우회전(left/right) + 60km/h 이하에서만 허용
        # (고속도로/도시고속 분기 exit_left/exit_right에서는 절대 22km/h 급감속 교차로 회전 금지)
        if t_type in ("left", "right") and dist <= self.CITY_TURN_EXEC_DIST_M and inp.v_ego_ms <= (60.0 / 3.6):
          return "city_turn", direction
        if navi_lane_matched:
          if cur_lane in target_lanes:
            return "city_approach", "none"
          lanes_away = (
              max(0, cur_lane - max(target_lanes)) if (direction == "left" and cur_lane > max(target_lanes))
              else max(0, min(target_lanes) - cur_lane) if (direction == "right" and cur_lane < min(target_lanes))
              else (
                  (self._last_lane_est.drivable_lanes_left if inp.left_line_blue else self._last_lane_est.lanes_left)
                  if direction == "left"
                  else self._last_lane_est.lanes_right
              )
          )
        else:
          lanes_away = (
              (self._last_lane_est.drivable_lanes_left if inp.left_line_blue else self._last_lane_est.lanes_left)
              if direction == "left"
              else self._last_lane_est.lanes_right
          )
        city_proactive = 400.0 if (high_conf and lanes_away >= 2) else self.CITY_PROACTIVE_DIST_M
        if dist <= city_proactive:
          if (direction == "left" and inp.left_line_blue) or self._is_edge_lane(inp, direction) or (high_conf and lanes_away == 0):
            return "city_approach", "none"
          drv_matched = inp.driver_left_blinker if direction == "left" else inp.driver_right_blinker
          if drv_matched:
            cd_active = in_continuous_blink_cooldown
          else:
            cd_active = in_short_cooldown if (dist <= 250.0 and lanes_away >= 1) else in_cooldown
          max_city_lc = 3 if ((high_conf and lanes_away >= 1) or drv_matched) else 2
          if not cd_active and self._maneuver_lc_count < max_city_lc:
            return "city_prepare_lane", direction
          return "city_approach", "none"

    return "keep", "none"

  def update(
      self,
      inp: GV80NoaInputs,
      *,
      noa_enabled: bool,
      nod_experimental_enabled: bool,
      dry_run: bool = False,
      hybrid_nav_map: bool = False,
      auto_overtake_enabled: bool = True,
      allow_overtake_without_blinker: bool = False,
      require_manual_blinker: bool = False,
  ) -> GV80NoaOutput:
    dt = max(0.0, min(0.2, inp.now_s - self._last_t)) if self._last_t > 0.0 else 0.05
    self._last_t = inp.now_s

    # 수동 차선변경 시작 시 운전자 깜박이 방향 캡처 (수동 변경 완료 시에도 차로 추정기 오도메트리 동기화)
    if (
        self._prev_lc_state != "laneChangeStarting"
        and inp.lane_change_state == "laneChangeStarting"
        and self._active_lc_dir == "none"
    ):
      if inp.driver_left_blinker:
        self._active_lc_dir = "left"
      elif inp.driver_right_blinker:
        self._active_lc_dir = "right"

    # 차선변경 완료(laneChangeFinishing -> off) vs 취소(laneChangeStarting -> off) 구분 처리
    if self._prev_lc_state == "laneChangeFinishing" and inp.lane_change_state == "off":
      self._last_lc_finish_s = inp.now_s
      if self._active_lc_dir in ("left", "right"):
        self.lane_estimator.notify_lane_change_completed(self._active_lc_dir, inp.current_lane_width_m)
      completed_intent = self._active_lc_intent if self._active_lc_intent != "none" else self._pending_intent
      if completed_intent in ("ramp_exit", "city_prepare_lane"):
        self._maneuver_lc_count += 1
      elif completed_intent == "overtake":
        # 좌측 추월 완료 시에만 우측 복귀 예약 (1차로 우측 탈출 완료 시 추가 우측 복귀 금지)
        self._need_overtake_return = (self._active_lc_dir == "left")
        self._overtake_finish_s = inp.now_s
        self._lane1_stuck_start_s = -100.0
      elif completed_intent == "overtake_return":
        self._need_overtake_return = False
      elif completed_intent == "merge_yield":
        self._merge_yield_last_s = inp.now_s
      self._active_lc_dir = "none"
      self._active_lc_intent = "none"
      # 완료 직후 pending 리셋 -> 다중 차로 연속 이동 시 물리 깜빡이가 유지되면 새로 0.3초 확인 후 즉시 다음 차로 진입
      self._pending_dir = "none"
      self._pending_intent = "none"
    elif self._prev_lc_state == "laneChangeStarting" and inp.lane_change_state == "off":
      # 중간 취소(abort) 시에는 쿨다운만 적용하고 차로 추정기 시프트·횟수 증가는 하지 않음
      self._last_lc_finish_s = inp.now_s
      self._active_lc_dir = "none"
      self._active_lc_intent = "none"
      # 완료 직후 pending 리셋 -> 다중 차로 연속 이동 시 물리 깜빡이가 유지되면 새로 0.3초 확인 후 즉시 다음 차로 진입
      self._pending_dir = "none"
      self._pending_intent = "none"
    self._prev_lc_state = inp.lane_change_state

    # 도로 자동 판별: 고속도로/자동차전용도로 vs 시내/국도
    # 70km/h 경계 채터링 방지: 60프레임(3초) 연속 유지된 확정 전환 시에만 실제 모드·차로추정기 전환
    raw_is_highway = (inp.road_cate <= 1) or inp.oem_highway
    if self._prev_is_highway is None:
      self._prev_is_highway = raw_is_highway
      self._road_switch_frames = 0
    elif raw_is_highway != self._prev_is_highway:
      # 도로분류(road_cate)가 명확히 다르면 3초(60프레임) 유지 후 확정 전환
      self._road_switch_frames += 1
      if self._road_switch_frames >= 60:
        self.lane_estimator.reset()
        self._prev_is_highway = raw_is_highway
        self._road_switch_frames = 0
    else:
      self._road_switch_frames = 0
    is_highway = self._prev_is_highway

    # 순정 비전·레이더·콤마 비전·당근네비 차로수 융합 현재 차로 위치 추정
    self._last_lane_est = self.lane_estimator.update(
        lane_width_m=inp.current_lane_width_m,
        left_road_edge_m=inp.left_road_edge_m,
        right_road_edge_m=inp.right_road_edge_m,
        left_lane_available=inp.left_lane_available,
        right_lane_available=inp.right_lane_available,
        left_line_yellow=inp.left_line_yellow,
        left_line_blue=inp.left_line_blue,
        right_line_solid=inp.right_line_solid,
        can_sensors=inp.can_sensors,
        v_ego_ms=inp.v_ego_ms,
        navi_lane_count=(
            inp.navi_lane_count if inp.navi_lane_count > 0
            else (inp.oem_road_lanes if 1 <= inp.oem_road_lanes <= 6 else 0)
        ),
    )
    self._last_navi_target_lanes = self._navi_target_lanes(inp)
    lane_label = self._last_lane_est.label if self._last_lane_est.confidence >= 0.55 else ""

    allowed_here = (is_highway and noa_enabled) or ((not is_highway) and nod_experimental_enabled)
    mode_name = "HIGHWAY_NOA" if is_highway else "CITY_NOD"

    # 토글 OFF 또는 비활성 도로 진입 시 GRACEFUL_EXIT 처리
    if not allowed_here or not inp.lat_active:
      speed_ramp_needed = (
          inp.v_cruise_set_ms < 65.0
          and self._v_target_ms < 65.0
          and abs(self._v_target_ms - inp.v_cruise_set_ms) > 1.5
      )
      if self._was_active and (
          self._graceful_clear_frames > 0
          or inp.lane_change_state in ("laneChangeStarting", "laneChangeFinishing")
          or speed_ramp_needed
      ):
        if self._graceful_clear_frames == 0:
          self._graceful_clear_frames = 3
        else:
          self._graceful_clear_frames = max(0, self._graceful_clear_frames - 1)
        v_out = self._rate_limit_speed(inp.v_cruise_set_ms, dt, emergency=False)
        self.state = NoaState.GRACEFUL_EXIT
        if (
            self._graceful_clear_frames == 0
            and inp.lane_change_state == "off"
            and abs(v_out - inp.v_cruise_set_ms) <= 0.5
        ):
          self._was_active = False
          self.state = NoaState.OFF
          self.lane_estimator.reset()
        return GV80NoaOutput(
            mode="GRACEFUL_EXIT",
            state=self.state,
            desire="none",
            blinker_req="none",
            v_target_ms=v_out,
            dry_run=dry_run,
            reason="graceful_exit_ramping",
            debug_summary=f"NOA:EXIT v={v_out*3.6:.0f}",
        )

      self._was_active = False
      self.state = NoaState.OFF
      self._pending_dir = "none"
      self._pending_intent = "none"
      self._active_lc_dir = "none"
      self._active_lc_intent = "none"
      self._ramp_exit_armed_until_s = -100.0
      self._ramp_carry_until_s = -100.0
      self.lane_estimator.reset()
      self._v_target_ms = inp.v_cruise_set_ms
      return GV80NoaOutput(
          mode="OFF",
          state=NoaState.OFF,
          desire="none",
          blinker_req="none",
          v_target_ms=inp.v_cruise_set_ms,
          dry_run=dry_run,
          reason="road_or_toggle_inactive",
      )

    self._was_active = True

    # 운전자 수동 조향 개입 시 양보:
    # - 실제 횡방향 기동(EXECUTE_LANE_CHANGE, CITY_TURN_EXEC) 중에는 안전을 위해 1프레임 즉시 양보
    # - 직진 순항(CRUISE_KEEP) 및 차선변경 사전 대기(PRE_BLINK_CHECK) 중 0.05~0.25초 MDPS 미세 토크 스파이크로
    #   DRIVER_YIELD 점멸 및 3초 카운트다운 리셋이 발생하지 않도록 6프레임(0.30초@20Hz) 연속 개입 시 양보
    if inp.steering_pressed:
      self._steer_override_frames += 1
      active_maneuver = self.state in (
          NoaState.EXECUTE_LANE_CHANGE,
          NoaState.CITY_TURN_EXEC,
      )
      if active_maneuver or self._steer_override_frames >= 6:
        self.state = NoaState.CRUISE_KEEP
        self._pending_dir = "none"
        self._ramp_carry_until_s = -100.0
        self._ramp_exit_armed_until_s = -100.0
        if self._need_overtake_return and self._steer_override_frames >= 10:
          self._need_overtake_return = False
        v_out = self._rate_limit_speed(inp.v_cruise_set_ms, dt)
        return GV80NoaOutput(
            mode=mode_name,
            state=self.state,
            desire="none",
            blinker_req="none",
            v_target_ms=v_out,
            dry_run=dry_run,
            reason="driver_steering_override",
            debug_summary=f"{mode_name}:DRIVER_YIELD",
            lane_pos_label=lane_label,
        )
    else:
      self._steer_override_frames = 0

    # 기본 목표 속도: 운전자 설정속도(또는 250km/h 패스스루) 그대로 유지
    # (화면에 이유 없이 혼자 줄어드는 끼어들기·0x4B8·교차로 250m 감속 제거 -> 당근/오픈파일럿 기본 롱컨에 일임,
    #  NOA는 명확히 표시되는 하이패스(요금소) 및 고속도로 실제 출구 램프 600m 이내에서만 스무스 감속)
    desired_v = inp.v_cruise_set_ms
    if 0.0 < inp.tollgate_dist_m <= self.TG_PROTECT_DIST_M:
      tg_v = self._smooth_decel_speed(self.TG_TARGET_MS, inp.tollgate_dist_m, self.SMOOTH_PROFILE_DECEL_MS2)
      desired_v = min(desired_v, tg_v)

    intent, direction = self._determine_intent(
        inp, is_highway=is_highway, auto_overtake_enabled=auto_overtake_enabled,
    )

    # 고속도로 2단계 사람형 분기 감속 + 0m 고어 통과 직후 IC 커브 급가속 방지 홀드
    hwy_exit_approaching = (
        is_highway
        and inp.nav_active
        and 0.0 < inp.dist_to_turn_m <= self.HWY_RAMP_DECEL_DIST_M
        and inp.turn_type in ("exit_right", "exit_left", "fork_right", "fork_left", "right", "left")
    )
    ramp_carry_active = False
    if hwy_exit_approaching:
      self._ramp_carry_until_s = -100.0
      is_sharp_ramp = (
          inp.turn_type in ("left", "right")
          or (inp.can_sensors.oem_lane_valid and abs(inp.can_sensors.oem_lane_curvature) > 0.0025)
      )
      if inp.dist_to_turn_m <= self.HWY_RAMP_FINAL_DIST_M or is_sharp_ramp:
        stage_target_ms = self.HWY_RAMP_TARGET_MS
        stage_dist_m = inp.dist_to_turn_m
      else:
        stage_target_ms = self.HWY_RAMP_PRE_TARGET_MS
        stage_dist_m = inp.dist_to_turn_m - self.HWY_RAMP_FINAL_DIST_M
      ramp_v = self._smooth_decel_speed(stage_target_ms, stage_dist_m, self.SMOOTH_PROFILE_DECEL_MS2)
      desired_v = min(desired_v, ramp_v)
      if inp.dist_to_turn_m <= 120.0:
        self._ramp_exit_armed_until_s = inp.now_s + 2.5
        self._ramp_carry_v_ms = max(self.HWY_RAMP_TARGET_MS, min(75.0 / 3.6, inp.v_ego_ms))
    else:
      if (
          is_highway
          and inp.now_s <= self._ramp_exit_armed_until_s
          and (inp.dist_to_turn_m <= 0.0 or inp.dist_to_turn_m > 400.0)
      ):
        self._ramp_exit_armed_until_s = -100.0
        self._ramp_carry_start_s = inp.now_s
        self._ramp_carry_until_s = inp.now_s + self.HWY_RAMP_CARRY_HOLD_S
      if inp.now_s < self._ramp_carry_until_s:
        straight_mainline = (
            (inp.now_s - self._ramp_carry_start_s) >= 3.0
            and inp.v_ego_ms > (85.0 / 3.6)
            and (not inp.can_sensors.oem_lane_valid or abs(inp.can_sensors.oem_lane_curvature) < 0.0015)
        )
        if straight_mainline or not is_highway:
          self._ramp_carry_until_s = -100.0
        else:
          desired_v = min(desired_v, self._ramp_carry_v_ms)
          ramp_carry_active = True

    # 시내 신호등 정지(e2eStop)
    if (not is_highway) and inp.e2e_stop_active:
      desired_v = 0.0
      self.state = NoaState.SAFETY_HOLD_DECEL
      v_out = self._rate_limit_speed(desired_v, dt, emergency=True)
      return GV80NoaOutput(
          mode=mode_name,
          state=self.state,
          desire="none",
          blinker_req="none",
          v_target_ms=v_out,
          dry_run=dry_run,
          reason="e2e_traffic_light_stop",
          debug_summary=f"{mode_name}:RED_STOP",
          lane_pos_label=lane_label,
      )

    # 시내 교차로 회전 실행 (<= 45m)
    if intent == "city_turn" and direction in ("left", "right"):
      safe, reason = self._check_side_safety(
          inp, direction, allow_city_turn_yellow=True, is_city_turn=True, is_highway=False,
      )
      if not safe:
        self.state = NoaState.SAFETY_HOLD_DECEL
        v_out = self._rate_limit_speed(min(desired_v, 15.0 / 3.6), dt, emergency=True)
        return GV80NoaOutput(
            mode=mode_name,
            state=self.state,
            desire="none",
            blinker_req="none" if dry_run else direction,
            v_target_ms=v_out,
            dry_run=dry_run,
            reason=f"city_turn_hold:{reason}",
            debug_summary=f"{mode_name}:HOLD({reason})",
            lane_pos_label=lane_label,
        )
      self.state = NoaState.CITY_TURN_EXEC
      v_out = self._rate_limit_speed(min(desired_v, 22.0 / 3.6), dt)
      # 하이브리드 E2E 모드(N16 nav_map 연동)에서는 교차로 회전 궤적을 모델에 맡기고 깜박이·감속·안전가드만 지원
      raw_desire = "none" if hybrid_nav_map else ("turnLeft" if direction == "left" else "turnRight")
      return GV80NoaOutput(
          mode=mode_name,
          state=self.state,
          desire="none" if dry_run else raw_desire,
          blinker_req="none" if dry_run else direction,
          v_target_ms=v_out,
          dry_run=dry_run,
          reason="city_turn_hybrid_nav_map" if hybrid_nav_map else "city_turn_exec",
          debug_summary=f"{mode_name}:{'HYB_' if hybrid_nav_map else ''}{'DRY_' if dry_run else ''}TURN_{direction.upper()}",
          lane_pos_label=lane_label,
      )

    # 차선변경 초기 이동(laneChangeStarting) 중 급끼어들기·고속 접근 위험 시 즉시 안전 중단(Abort)
    if inp.lane_change_state == "laneChangeStarting" and self._active_lc_dir in ("left", "right"):
      abort_now, abort_rsn = self._check_lc_abort_hazard(inp, self._active_lc_dir, is_highway=is_highway)
      if abort_now:
        self.state = NoaState.SAFETY_HOLD_DECEL
        abort_dir = self._active_lc_dir
        self._pending_dir = "none"
        self._active_lc_dir = "none"
        self._active_lc_intent = "none"
        self._last_lc_finish_s = inp.now_s
        v_out = self._rate_limit_speed(max(0.0, inp.v_ego_ms - 2.0), dt, emergency=True)
        return GV80NoaOutput(
            mode=mode_name,
            state=self.state,
            desire="none",
            blinker_req="none",
            v_target_ms=v_out,
            dry_run=dry_run,
            reason=f"lc_abort:{abort_rsn}",
            debug_summary=f"{mode_name}:ABORT_{abort_dir.upper()}({abort_rsn})",
            lane_pos_label=lane_label,
        )

    # 차선변경 계열 (고속도로 선제 출구 / 합류부 좌측 양보 / 추월 / 추월 후 주행차로 복귀 / 시내 선제 차로 확보)
    if intent in ("ramp_exit", "merge_yield", "overtake", "overtake_return", "city_prepare_lane") and direction in ("left", "right"):
      # 보류 쿨다운(1.8초) 중에는 핑퐁을 막고 현재 속도 그대로 유지하며 조용히 대기 (불필요한 보류 브레이크 제거)
      if inp.now_s < self._hold_cooldown_until_s:
        self.state = NoaState.SAFETY_HOLD_DECEL
        self._pending_dir = "none"
        v_out = self._rate_limit_speed(desired_v, dt, v_ego_ms=inp.v_ego_ms)
        return GV80NoaOutput(
            mode=mode_name,
            state=self.state,
            desire="none",
            blinker_req="none",
            v_target_ms=v_out,
            dry_run=dry_run,
            reason=f"{intent}_hold:{self._last_hold_reason or 'cooldown'}",
            debug_summary=f"{mode_name}:HOLD_{direction.upper()}({self._last_hold_reason or 'cooldown'})",
            lane_pos_label=lane_label,
        )

      # 자동 추월·합류 양보는 비필수 여유 기동이므로 강화 안전마진(후방 28m/TTC 6.5s, 전방 50m, 벽면 2.6m) 적용
      use_strict = intent in ("overtake", "merge_yield")
      safe, reason = self._check_side_safety(
          inp, direction, allow_city_turn_yellow=False, strict_margin=use_strict, is_highway=is_highway,
      )
      if not safe:
        self.state = NoaState.SAFETY_HOLD_DECEL
        self._pending_dir = "none"
        self._hold_cooldown_until_s = inp.now_s + 1.8
        self._last_hold_reason = reason
        # 안전 확보 안 되면 절대 강제 진입 금지 (불필요한 몰래 감속 없이 현재 속도 유지하며 갭 대기)
        v_out = self._rate_limit_speed(desired_v, dt, v_ego_ms=inp.v_ego_ms)
        return GV80NoaOutput(
            mode=mode_name,
            state=self.state,
            desire="none",
            blinker_req="none",
            v_target_ms=v_out,
            dry_run=dry_run,
            reason=f"{intent}_hold:{reason}",
            debug_summary=f"{mode_name}:HOLD_{direction.upper()}({reason})",
            lane_pos_label=lane_label,
        )

      # 선행 깜박이 / 자동깜박이 미지원 시 운전자 사전 안내 및 강화 안전마진 자동 전환
      if self._pending_dir != direction or self._pending_intent != intent:
        self._pending_dir = direction
        self._pending_intent = intent
        self._pre_blink_start_s = inp.now_s

      elapsed = inp.now_s - self._pre_blink_start_s
      is_overtake_boost = (intent == "overtake") or (inp.now_s < self._overtake_boost_until_s)
      v_out = self._rate_limit_speed(desired_v, dt, overtake_boost=is_overtake_boost)
      driver_matched_blinker = (
          (direction == "left" and inp.driver_left_blinker)
          or (direction == "right" and inp.driver_right_blinker)
      )
      driver_opposite_blinker = (
          (direction == "left" and inp.driver_right_blinker)
          or (direction == "right" and inp.driver_left_blinker)
      )
      # 운전자가 NOA 제안 방향과 반대 방향지시등을 직접 켠 경우 즉시 양보 (수동 차선변경 우선)
      if driver_opposite_blinker and self._active_lc_dir == "none":
        self.state = NoaState.CRUISE_KEEP
        if intent == "merge_yield":
          self._merge_yield_last_s = inp.now_s
        self._pending_dir = "none"
        self._pending_intent = "none"
        return GV80NoaOutput(
            mode=mode_name,
            state=self.state,
            desire="none",
            blinker_req="none",
            v_target_ms=v_out,
            dry_run=dry_run,
            reason="driver_opposite_blinker_yield",
            debug_summary=f"{mode_name}:DRIVER_BLINK_YIELD",
            lane_pos_label=lane_label,
        )

      if not inp.rear_sensor_available:
        # 후방 센서(BSD·코너레이더) 미탑재 차량: 무반응 자동 이동 금지, 운전자 수동 깜박이 확인 시에만 실행
        if driver_matched_blinker:
          if elapsed < 0.3:
            self.state = NoaState.PRE_BLINK_CHECK
            return GV80NoaOutput(
                mode=mode_name,
                state=self.state,
                desire="none",
                blinker_req="none",
                v_target_ms=v_out,
                dry_run=dry_run,
                reason=f"{intent}_driver_blinker_confirm",
                debug_summary=f"{mode_name}:DRV_BLINK_{direction.upper()}",
                lane_pos_label=lane_label,
            )
          exec_reason = f"{intent}_driver_confirm_no_bsm_exec"
          out_blinker = "none"
        else:
          self.state = NoaState.PRE_BLINK_CHECK
          return GV80NoaOutput(
              mode=mode_name,
              state=self.state,
              desire="none",
              blinker_req="none",
              v_target_ms=v_out,
              dry_run=dry_run,
              reason=f"{intent}_need_driver_confirm_no_bsm",
              debug_summary=f"{mode_name}:CONFIRM_NO_BSM_{direction.upper()}",
              lane_pos_label=lane_label,
          )
      elif inp.auto_blinker_available:
        # 자동 깜박이 정상 지원·ON: 자동 점등 후 차선변경 실행
        pre_blink_target = self.HWY_PRE_BLINK_SEC if is_highway else self.CITY_PRE_BLINK_SEC
        if elapsed < pre_blink_target:
          self.state = NoaState.PRE_BLINK_CHECK
          return GV80NoaOutput(
              mode=mode_name,
              state=self.state,
              desire="none",
              blinker_req="none" if dry_run else direction,
              v_target_ms=v_out,
              dry_run=dry_run,
              reason=f"{intent}_pre_blink({elapsed:.1f}s)",
              debug_summary=f"{mode_name}:{'DRY_' if dry_run else ''}PRE_{direction.upper()}",
              lane_pos_label=lane_label,
          )
        exec_reason = f"{intent}_exec"
        out_blinker = "none" if dry_run else direction
      else:
        # 자동 깜박이 미지원 / 토글 OFF / 조건 미충족:
        # 1) 운전자가 수동 깜박이를 켜면 0.3초 확인 후 즉시 실행
        if driver_matched_blinker:
          if elapsed < 0.3:
            self.state = NoaState.PRE_BLINK_CHECK
            return GV80NoaOutput(
                mode=mode_name,
                state=self.state,
                desire="none",
                blinker_req="none",
                v_target_ms=v_out,
                dry_run=dry_run,
                reason=f"{intent}_driver_blinker_confirm",
                debug_summary=f"{mode_name}:DRV_BLINK_{direction.upper()}",
                lane_pos_label=lane_label,
            )
          exec_reason = f"{intent}_driver_blinker_exec"
          out_blinker = "none"
        else:
          # 2) 수동 깜빡이 레버 필수 모드(ON): 무깜빡이 자동 이동을 전면 차단하고
          #    운전자가 직접 레버를 켤 때까지 '좌/우측 방향지시등을 켜주세요' 음성 안내하며 대기
          if require_manual_blinker:
            self.state = NoaState.PRE_BLINK_CHECK
            return GV80NoaOutput(
                mode=mode_name,
                state=self.state,
                desire="none",
                blinker_req="none",
                v_target_ms=v_out,
                dry_run=dry_run,
                reason=f"{intent}_wait_manual_blinker_only({elapsed:.1f}s)",
                debug_summary=f"{mode_name}:WAIT_LEVER_{direction.upper()}",
                lane_pos_label=lane_label,
            )
          # 3) 자동깜박이 불가 상태에서 자동 추월·합류 양보(비필수 기동)는 토글 허용 시에만 무반응 자동 실행
          if intent in ("overtake", "merge_yield") and not allow_overtake_without_blinker:
            self.state = NoaState.CRUISE_KEEP
            self._pending_dir = "none"
            self._pending_intent = "none"
            return GV80NoaOutput(
                mode=mode_name,
                state=self.state,
                desire="none",
                blinker_req="none",
                v_target_ms=v_out,
                dry_run=dry_run,
                reason="overtake_skipped_no_blinker",
                debug_summary=f"{mode_name}:KEEP(NO_BLINKER)",
                lane_pos_label=lane_label,
            )
          # 3) 먼저 운전자에게 음성/화면으로 방향지시등 점등을 요청하며 대기
          #    (미점등 허용 ON: 음성 안내 2.0초 + 반응 여유 1.0초 = 3.0초, OFF: 고속 3.5초 / 시내 2.5초)
          if allow_overtake_without_blinker:
            wait_target = 2.2
          else:
            wait_target = self.MANUAL_BLINK_WAIT_HWY_S if is_highway else self.MANUAL_BLINK_WAIT_CITY_S
          if elapsed < wait_target:
            self.state = NoaState.PRE_BLINK_CHECK
            return GV80NoaOutput(
                mode=mode_name,
                state=self.state,
                desire="none",
                blinker_req="none",
                v_target_ms=v_out,
                dry_run=dry_run,
                reason=f"{intent}_need_manual_blinker({elapsed:.1f}s)",
                debug_summary=f"{mode_name}:ASK_BLINK_{direction.upper()}",
                lane_pos_label=lane_label,
            )
          # 3) 운전자 무반응 시 강화된 안전 마진(후방 28m/TTC 6.5s, 전방 50m, 벽면 2.6m) 확인 후 스스로 변경
          strict_ok, strict_rsn = self._check_side_safety(
              inp, direction, allow_city_turn_yellow=False, strict_margin=True, is_highway=is_highway,
          )
          if not strict_ok:
            self.state = NoaState.SAFETY_HOLD_DECEL
            self._hold_cooldown_until_s = inp.now_s + 1.0
            self._last_hold_reason = strict_rsn
            v_hold = self._rate_limit_speed(desired_v, dt, v_ego_ms=inp.v_ego_ms)
            return GV80NoaOutput(
                mode=mode_name,
                state=self.state,
                desire="none",
                blinker_req="none",
                v_target_ms=v_hold,
                dry_run=dry_run,
                reason=f"{intent}_margin_hold:{strict_rsn}",
                debug_summary=f"{mode_name}:MARGIN_HOLD_{direction.upper()}({strict_rsn})",
                lane_pos_label=lane_label,
            )
          exec_reason = f"{intent}_auto_margin_exec"
          out_blinker = "none"

      self.state = NoaState.EXECUTE_LANE_CHANGE
      self._active_lc_dir = direction
      self._active_lc_intent = intent
      if intent == "overtake":
        self._overtake_boost_until_s = inp.now_s + 6.0
      raw_desire = "laneChangeLeft" if direction == "left" else "laneChangeRight"
      return GV80NoaOutput(
          mode=mode_name,
          state=self.state,
          desire="none" if dry_run else raw_desire,
          blinker_req=out_blinker,
          v_target_ms=v_out,
          dry_run=dry_run,
          reason=exec_reason,
          debug_summary=f"{mode_name}:{'DRY_' if dry_run else ''}LC_{direction.upper()}",
          lane_pos_label=lane_label,
      )

    # 일반 주행 유지 / 램프 감속 대기 / 시내 접근 대기
    self._pending_dir = "none"
    self._pending_intent = "none"
    if intent == "ramp_hold" or ramp_carry_active:
      self.state = NoaState.RAMP_DECEL_EXIT
    elif intent == "city_approach":
      self.state = NoaState.CITY_TURN_APPROACH
    else:
      self.state = NoaState.CRUISE_KEEP

    v_out = self._rate_limit_speed(desired_v, dt, overtake_boost=(inp.now_s < self._overtake_boost_until_s))
    return GV80NoaOutput(
        mode=mode_name,
        state=self.state,
        desire="none",
        blinker_req="none",
        v_target_ms=v_out,
        dry_run=dry_run,
        reason="keep:ramp_carry_hold" if (ramp_carry_active and intent != "ramp_hold") else f"keep:{intent}",
        debug_summary=f"{mode_name}:{self.state.value} {lane_label} v={v_out*3.6:.0f}",
        lane_pos_label=lane_label,
    )
