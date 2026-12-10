"""순정 비전(0x2A4) + 전방위 레이더(프리스페이스·전방/코너 트랙) + 콤마 비전(modelV2) 융합 차로 위치 추정기.

정밀지도(HD Map) 없이도 아래 4가지 독립 증거를 실시간 융합하여
편도 총 차로 수(total_lanes)와 현재 차로 번호(current_lane: 1=1차로 .. total_lanes=끝차로)를 추정합니다:
1. 순정 비전(0x2A4): 황색 중앙선(1차로) / 청색 버스전용차로 경계(버스차로 바로 옆)
2. 순정 프리스페이스(0x270~0x28F): 좌·우 가드레일/벽면까지의 1cm 해상도 거리
3. 콤마 비전(modelV2): roadEdges 좌·우 도로경계 거리 및 인접 차로 존재 여부
4. 전방 200m / 코너 100m 레이더 트랙: 인접 1차로(±3.4m)·2차로(±6.8m) 주행 차량 분포
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

from openpilot.selfdrive.controls.lib.gv80_noa.can_adapter import GV80CanSensorSnapshot


@dataclass(frozen=True)
class LanePositionEstimate:
  current_lane: int          # 1 = 1차로(좌측 끝), total_lanes = 우측 끝차로
  total_lanes: int           # 추정 편도 차로 수 (1..6)
  lanes_left: int            # 내 왼쪽에 남은 차로 수
  lanes_right: int           # 내 오른쪽에 남은 차로 수
  confidence: float          # 0.0 ~ 1.0
  label: str                 # 예: "2/4차로"
  drivable_lanes_left: int = 0  # 버스전용차로 등을 제외한 실제 주행 가능 좌측 차로 수


class MultiSensorLaneEstimator:
  """순정 비전·레이더·콤마 비전 융합 실시간 차로 추정기 (EMA + 15프레임 히스테리시스 + 차선변경 오도메트리)."""

  DEFAULT_LANE_W = 3.20
  MAX_TOTAL_LANES = 6
  HYSTERESIS_FRAMES = 25          # 1.25초(20Hz) 연속 유지 시에만 차로 번호 갱신 (채터링 방지)
  TOTAL_CHANGE_HYSTERESIS = 40    # 총 차로 수 급변(예: 4->2->5)은 2.0초 연속 유지 요구
  MULTILANE_JUMP_HYSTERESIS = 40  # 차선변경 없이 2차로 이상 순간 점프(예: 3/3->1/3) 억제
  NAVI_ANCHOR_HOLD_FRAMES = 600   # 내비 차로 수 미수신 공백 시 30초(20Hz) 직전 앵커 유지

  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    """비활성 전환 또는 도로 유형 전환 시 잔류 EMA·히스테리시스 상태 초기화."""
    self._ema_left_m: Optional[float] = None
    self._ema_right_m: Optional[float] = None
    self._last_est = LanePositionEstimate(1, 2, 0, 1, 0.0, "", 0)
    self._cand_key: Optional[tuple] = None
    self._cand_frames: int = 0
    self._initialized: bool = False
    self._oncoming_left_cap_m: Optional[float] = None
    self._oncoming_hold_frames: int = 0
    self._prev_n_left: int = 0
    self._prev_n_right: int = 1
    self._sticky_navi_count: int = 0
    self._sticky_navi_hold: int = 0

  def notify_lane_change_completed(self, direction: str, lane_w: float = DEFAULT_LANE_W) -> None:
    """차선변경 완료 시 EMA 추정 거리를 즉시 1차로 폭만큼 시프트하고 히스테리시스 즉시 반영."""
    w = max(2.6, min(4.2, lane_w))
    if direction == "left":
      if self._ema_left_m is not None:
        self._ema_left_m = max(0.5 * w, self._ema_left_m - w)
      if self._ema_right_m is not None:
        self._ema_right_m = min(22.0, self._ema_right_m + w)
      if self._oncoming_left_cap_m is not None:
        self._oncoming_left_cap_m = max(0.5 * w, self._oncoming_left_cap_m - w)
    elif direction == "right":
      if self._ema_right_m is not None:
        self._ema_right_m = max(0.5 * w, self._ema_right_m - w)
      if self._ema_left_m is not None:
        self._ema_left_m = min(22.0, self._ema_left_m + w)
      if self._oncoming_left_cap_m is not None:
        self._oncoming_left_cap_m = min(22.0, self._oncoming_left_cap_m + w)
    self._initialized = False  # 차선변경 직후 1회 즉시 갱신 허용

  @staticmethod
  def _radar_min_lanes_on_side(
      can_sensors: GV80CanSensorSnapshot,
      is_left: bool,
      lane_w: float,
      v_ego_ms: float = 0.0,
  ) -> int:
    """전방 + 코너 레이더에서 '동방향 주행 차량'만 곡률 보정해 최소 차로 수 하한 추정."""
    sign = 1.0 if is_left else -1.0
    max_lat = 0.0
    all_tracks = list(can_sensors.fwd_tracks) + (
        list(can_sensors.corner_left_tracks) if is_left else list(can_sensors.corner_right_tracks)
    )
    # 저속 정체 구간에서도 정지물체·반대차량 제외 (절대속도 >= max(3.0m/s, 0.35*v_ego))
    min_abs_v = max(3.0, 0.35 * v_ego_ms)
    curv = can_sensors.oem_lane_curvature if can_sensors.oem_lane_valid else 0.0
    for trk in all_tracks:
      if not (-40.0 <= trk.long_dist_m <= 50.0):
        continue
      trk_abs_v = v_ego_ms + trk.rel_speed_ms
      if trk_abs_v < min_abs_v:
        continue
      # 곡선 도로 전방/후방 차량 횡거리 곡률 편차 보정 (ISO 8855: y = +0.5*curv*x^2)
      lat_corr = trk.lat_dist_m - 0.5 * curv * (trk.long_dist_m * trk.long_dist_m)
      lat = lat_corr * sign
      if 2.0 <= lat <= 8.5 and lat > max_lat:
        max_lat = lat
    if max_lat <= 0.0:
      return 0
    # 2차로 판정은 보수적으로 1.75*lane_w 이상일 때만 인정
    if max_lat >= 1.75 * lane_w:
      return 2
    if max_lat >= 0.65 * lane_w:
      return 1
    return 0

  @staticmethod
  def _radar_oncoming_left_bound_m(
      can_sensors: GV80CanSensorSnapshot,
      lane_w: float,
      v_ego_ms: float = 0.0,
  ) -> Optional[float]:
    """좌측에서 마주 오는(역주행 상대) 차량의 최소 횡거리로 중앙선(반대차선 경계) 상한 추정.

    - 절대속도(v_ego + v_rel) <= -3.5 m/s (반대 방향 12.6 km/h 이상 주행)인 트랙만 인정
    - 곡률 보정 후 좌측 1.6m ~ 14.0m 내 최근접 마주 오는 차의 우측 경계(min_lat - 0.5*lane_w)를
      순방향 좌측 차로 경계 상한으로 반환 (중앙선 색상이 안 보이는 빗길·야간에도 반대차선 오인 차단)
    """
    curv = can_sensors.oem_lane_curvature if can_sensors.oem_lane_valid else 0.0
    tracks = list(can_sensors.fwd_tracks) + list(can_sensors.corner_left_tracks)
    min_lat: Optional[float] = None
    for trk in tracks:
      if not (-15.0 <= trk.long_dist_m <= 80.0):
        continue
      trk_abs_v = v_ego_ms + trk.rel_speed_ms
      if trk_abs_v > -3.5:
        continue
      lat_corr = trk.lat_dist_m - 0.5 * curv * (trk.long_dist_m * trk.long_dist_m)
      if 1.6 <= lat_corr <= 14.0:
        if min_lat is None or lat_corr < min_lat:
          min_lat = lat_corr
    if min_lat is None:
      return None
    # 마주 오는 차 중심에서 반 차로(0.5*w) 안쪽이 중앙선 위치
    return max(0.5 * lane_w, min_lat - 0.5 * lane_w)

  @staticmethod
  def _has_adjacent_near_track(can_sensors: GV80CanSensorSnapshot, is_left: bool) -> bool:
    """인접 차로 근거리(-15~25m, 횡 2.0~4.5m)에 실제 차량(트럭 등) 레이더 트랙 존재 여부 확인."""
    sign = 1.0 if is_left else -1.0
    tracks = list(can_sensors.fwd_tracks) + (
        list(can_sensors.corner_left_tracks) if is_left else list(can_sensors.corner_right_tracks)
    )
    for trk in tracks:
      lat = trk.lat_dist_m * sign
      if -15.0 <= trk.long_dist_m <= 25.0 and 2.0 <= lat <= 4.5:
        return True
    return False

  def update(
      self,
      *,
      lane_width_m: float,
      left_road_edge_m: float,
      right_road_edge_m: float,
      left_lane_available: bool,
      right_lane_available: bool,
      left_line_yellow: bool,
      left_line_blue: bool,
      right_line_solid: bool,
      can_sensors: GV80CanSensorSnapshot,
      v_ego_ms: float = 0.0,
      navi_lane_count: int = 0,
  ) -> LanePositionEstimate:
    w = lane_width_m if 2.4 <= lane_width_m <= 4.2 else self.DEFAULT_LANE_W

    # 1. 좌측 경계 거리 후보 수집 (roadEdge vs 프리스페이스 명시 분리 + 레이더 트럭 교차검증)
    re_l_m = left_road_edge_m if 1.0 <= left_road_edge_m <= 22.0 else None
    fs_l_m = (
        can_sensors.left_fs.wall_dist_m
        if (can_sensors.can_frames_seen > 0 and not can_sensors.left_fs.is_stale and 1.0 <= can_sensors.left_fs.wall_dist_m <= 22.0)
        else None
    )
    left_truck_interference = False
    if re_l_m is not None and fs_l_m is not None:
      if (re_l_m - fs_l_m) > 2.5 and left_lane_available and self._has_adjacent_near_track(can_sensors, is_left=True):
        raw_left_m = re_l_m
        left_truck_interference = True
      else:
        raw_left_m = min(re_l_m, fs_l_m)
    elif re_l_m is not None:
      raw_left_m = re_l_m
    elif fs_l_m is not None:
      raw_left_m = fs_l_m
    else:
      raw_left_m = 0.5 * w if not left_lane_available else 1.5 * w

    # 순정 비전(0x2A4) 황색 중앙선: 내 차가 정확히 좌측 끝(1차로)
    if left_line_yellow:
      raw_left_m = 0.5 * w
    elif left_line_blue:
      # 청색 버스전용차로 경계: 왼쪽에 버스전용차로 1개 존재(일반차 기준 최좌측)
      raw_left_m = max(1.2 * w, min(raw_left_m, 1.5 * w))

    # 좌측 반대차선(역주행 마주 오는 차) 레이더 감지: 빗길·야간에 황색 중앙선이 안 보여도 반대차선 경계 확정
    oncoming_bound = self._radar_oncoming_left_bound_m(can_sensors, lane_w=w, v_ego_ms=v_ego_ms)
    if oncoming_bound is not None:
      if self._oncoming_left_cap_m is None or oncoming_bound < self._oncoming_left_cap_m:
        self._oncoming_left_cap_m = oncoming_bound
      else:
        self._oncoming_left_cap_m = 0.35 * oncoming_bound + 0.65 * self._oncoming_left_cap_m
      self._oncoming_hold_frames = 100  # 20Hz 기준 5초 유지
    elif self._oncoming_hold_frames > 0:
      self._oncoming_hold_frames -= 1
      if self._oncoming_hold_frames == 0:
        self._oncoming_left_cap_m = None

    oncoming_adjacent_left = False
    if self._oncoming_left_cap_m is not None:
      raw_left_m = min(raw_left_m, self._oncoming_left_cap_m)
      if self._oncoming_left_cap_m <= 0.85 * w:
        oncoming_adjacent_left = True

    # 2. 우측 경계 거리 후보 수집 (roadEdge vs 프리스페이스 명시 분리 + 레이더 트럭 교차검증)
    re_r_m = right_road_edge_m if 1.0 <= right_road_edge_m <= 22.0 else None
    fs_r_m = (
        can_sensors.right_fs.wall_dist_m
        if (can_sensors.can_frames_seen > 0 and not can_sensors.right_fs.is_stale and 1.0 <= can_sensors.right_fs.wall_dist_m <= 22.0)
        else None
    )
    right_truck_interference = False
    if re_r_m is not None and fs_r_m is not None:
      if (re_r_m - fs_r_m) > 2.5 and right_lane_available and self._has_adjacent_near_track(can_sensors, is_left=False):
        raw_right_m = re_r_m
        right_truck_interference = True
      else:
        raw_right_m = min(re_r_m, fs_r_m)
    elif re_r_m is not None:
      raw_right_m = re_r_m
    elif fs_r_m is not None:
      raw_right_m = fs_r_m
    else:
      raw_right_m = 0.5 * w if not right_lane_available else 1.5 * w
    if not right_lane_available and right_line_solid:
      raw_right_m = min(raw_right_m, 0.6 * w)

    # 3. 부드러운 EMA 필터링 (황색선/끝차로 확실 시 빠르게 수렴)
    alpha_l = 0.45 if left_line_yellow or not left_lane_available else 0.18
    alpha_r = 0.45 if not right_lane_available else 0.18
    self._ema_left_m = raw_left_m if self._ema_left_m is None else (alpha_l * raw_left_m + (1.0 - alpha_l) * self._ema_left_m)
    self._ema_right_m = raw_right_m if self._ema_right_m is None else (alpha_r * raw_right_m + (1.0 - alpha_r) * self._ema_right_m)

    # 4. 좌/우 차로 수 계산
    # - 당근네비 총 차로 수(navi_lane_count: 1..8)가 있으면 Ground Truth 앵커로 고정하고,
    #   양쪽 벽면 일관성 가중 융합 + 순정 차선/레이더로 1..N 내 현재 차로를 정밀 산출
    # - 없으면 기존 센서 단독(슈미트 트리거 ±0.22w 데드밴드 + 레이더 하한 보정) 사용
    raw_nl_f = (self._ema_left_m - 0.5 * w) / w
    raw_nr_f = (self._ema_right_m - 0.5 * w) / w
    raw_navi_cnt = int(navi_lane_count)
    if 1 <= raw_navi_cnt <= 8:
      self._sticky_navi_count = raw_navi_cnt
      self._sticky_navi_hold = self.NAVI_ANCHOR_HOLD_FRAMES
      eff_navi_cnt = raw_navi_cnt
    elif self._sticky_navi_hold > 0 and 1 <= self._sticky_navi_count <= 8:
      self._sticky_navi_hold -= 1
      eff_navi_cnt = self._sticky_navi_count
    else:
      self._sticky_navi_count = 0
      eff_navi_cnt = 0
    navi_anchored = 1 <= eff_navi_cnt <= 8
    rad_l = self._radar_min_lanes_on_side(can_sensors, is_left=True, lane_w=w, v_ego_ms=v_ego_ms)
    rad_r = self._radar_min_lanes_on_side(can_sensors, is_left=False, lane_w=w, v_ego_ms=v_ego_ms)

    if navi_anchored:
      total = eff_navi_cnt
      if left_line_yellow or not left_lane_available or oncoming_adjacent_left:
        cur_lane = 1
      elif left_line_blue and total >= 2:
        cur_lane = 2
      elif not right_lane_available:
        cur_lane = total
      else:
        lane_from_l = max(1.0, min(float(total), 1.0 + raw_nl_f))
        lane_from_r = max(1.0, min(float(total), float(total) - raw_nr_f))
        has_l_meas = (re_l_m is not None) or (fs_l_m is not None)
        has_r_meas = (re_r_m is not None) or (fs_r_m is not None)
        if has_l_meas and has_r_meas:
          # 카메라 roadEdge와 프리스페이스 괴리가 큰 쪽(트럭/장애물 간섭 가능)은 가중치 축소
          w_l = 0.25 if (re_l_m is not None and fs_l_m is not None and abs(re_l_m - fs_l_m) > 2.0) else 1.0
          w_r = 0.25 if (re_r_m is not None and fs_r_m is not None and abs(re_r_m - fs_r_m) > 2.0) else 1.0
          est_lane_f = (w_l * lane_from_l + w_r * lane_from_r) / (w_l + w_r)
        elif has_l_meas:
          est_lane_f = lane_from_l
        elif has_r_meas:
          est_lane_f = lane_from_r
        else:
          est_lane_f = float(max(1, min(total, self._prev_n_left + 1)))

        if self._initialized:
          prev_lane = max(1, min(total, self._prev_n_left + 1))
          cur_lane = prev_lane if abs(est_lane_f - prev_lane) < 0.72 else int(round(est_lane_f))
        else:
          cur_lane = int(round(est_lane_f))

        # 레이더 동방향 인접 차량 하한 및 마주 오는 차 상한 적용
        if rad_l > 0:
          cur_lane = max(cur_lane, 1 + rad_l)
        if rad_r > 0:
          cur_lane = min(cur_lane, total - rad_r)
        if self._oncoming_left_cap_m is not None:
          max_left_by_oncoming = max(0, int(round((self._oncoming_left_cap_m - 0.5 * w) / w)))
          cur_lane = min(cur_lane, 1 + max_left_by_oncoming)

      cur_lane = max(1, min(total, cur_lane))
      n_left = cur_lane - 1
      n_right = max(0, total - cur_lane)
    else:
      if self._initialized:
        # 기존 차로 수와 ±0.72 이내(즉 반올림 경계 ±0.22w 데드밴드 안)면 기존 차로 수 유지
        n_left = self._prev_n_left if abs(raw_nl_f - self._prev_n_left) < 0.72 else max(0, int(round(raw_nl_f)))
        n_right = self._prev_n_right if abs(raw_nr_f - self._prev_n_right) < 0.72 else max(0, int(round(raw_nr_f)))
      else:
        n_left = max(0, int(round(raw_nl_f)))
        n_right = max(0, int(round(raw_nr_f)))

      if left_line_yellow or not left_lane_available or oncoming_adjacent_left:
        n_left = 0
      else:
        n_left = max(n_left, rad_l)
        if self._oncoming_left_cap_m is not None:
          max_left_by_oncoming = max(0, int(round((self._oncoming_left_cap_m - 0.5 * w) / w)))
          n_left = min(n_left, max_left_by_oncoming)

      if not right_lane_available:
        n_right = 0
      else:
        n_right = max(n_right, rad_r)

      # 총 차로 수 상한 클램프 (좌/우 비대칭 절단 방지를 위해 더 큰 쪽부터 균형 축소)
      while (n_left + 1 + n_right) > self.MAX_TOTAL_LANES:
        if n_left >= n_right and n_left > 0:
          n_left -= 1
        elif n_right > 0:
          n_right -= 1
        else:
          break
      total = max(1, n_left + 1 + n_right)
      cur_lane = max(1, min(total, n_left + 1))
      n_right = max(0, total - cur_lane)

    # 주의: _prev_n_left / _prev_n_right는 히스테리시스 확정 시에만 갱신하여
    # 미확정 프레임 글리치가 슈미트 트리거(±0.22w) 기준점을 오염시키지 않도록 보호

    # 5. 추정 신뢰도 산출 (독립 센서 출처가 많을수록 상승, 센서 간 괴리 시 감점, 확인된 트럭 간섭은 완화)
    has_left = (re_l_m is not None) or (fs_l_m is not None)
    has_right = (re_r_m is not None) or (fs_r_m is not None)
    conf = 0.35
    if navi_anchored:
      conf += 0.15
    if has_left and has_right:
      conf += 0.30
    if can_sensors.can_frames_seen > 0 and not can_sensors.left_fs.is_stale and not can_sensors.right_fs.is_stale:
      conf += 0.20
    if left_line_yellow or left_line_blue or not left_lane_available or not right_lane_available:
      conf += 0.15
    if re_l_m is not None and fs_l_m is not None and abs(re_l_m - fs_l_m) > 2.5:
      conf -= 0.05 if left_truck_interference else 0.20
    if re_r_m is not None and fs_r_m is not None and abs(re_r_m - fs_r_m) > 2.5:
      conf -= 0.05 if right_truck_interference else 0.20
    conf = max(0.0, min(1.0, conf))

    drivable_left = 0 if (left_line_yellow or left_line_blue or oncoming_adjacent_left) else (cur_lane - 1)

    # 6. 히스테리시스 확정 (초기화 직후/차선변경 직후에는 즉시 반영, 대기 중에도 최신 confidence·drivable_lanes_left 실시간 반영)
    key = (cur_lane, total)
    if not self._initialized:
      self._initialized = True
      self._cand_key = key
      self._cand_frames = self.HYSTERESIS_FRAMES
      self._prev_n_left = cur_lane - 1
      self._prev_n_right = n_right
      self._last_est = LanePositionEstimate(cur_lane, total, cur_lane - 1, n_right, conf, f"{cur_lane}/{total}차로", drivable_left)
      return self._last_est

    if key == (self._last_est.current_lane, self._last_est.total_lanes):
      self._cand_key = key
      self._cand_frames = 0
      self._prev_n_left = cur_lane - 1
      self._prev_n_right = n_right
      self._last_est = LanePositionEstimate(cur_lane, total, cur_lane - 1, n_right, conf, f"{cur_lane}/{total}차로", drivable_left)
      return self._last_est

    if key == self._cand_key:
      self._cand_frames += 1
    else:
      self._cand_key = key
      self._cand_frames = 1

    req_frames = self.HYSTERESIS_FRAMES
    if total != self._last_est.total_lanes:
      req_frames = max(req_frames, self.TOTAL_CHANGE_HYSTERESIS)
    if abs(cur_lane - self._last_est.current_lane) > 1:
      req_frames = max(req_frames, self.MULTILANE_JUMP_HYSTERESIS)
    if conf < 0.70:
      req_frames = max(req_frames, self.HYSTERESIS_FRAMES * 2)

    if self._cand_frames >= req_frames:
      self._prev_n_left = cur_lane - 1
      self._prev_n_right = n_right
      self._last_est = LanePositionEstimate(cur_lane, total, cur_lane - 1, n_right, conf, f"{cur_lane}/{total}차로", drivable_left)
      return self._last_est

    # 히스테리시스 대기 중: 차로 번호는 유지하되 최신 confidence와 drivable_lanes_left를 즉시 반영
    prev = self._last_est
    prev_drivable_left = 0 if (left_line_yellow or left_line_blue) else prev.lanes_left
    return LanePositionEstimate(
        prev.current_lane, prev.total_lanes, prev.lanes_left, prev.lanes_right,
        conf, prev.label, prev_drivable_left,
    )
