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


class MultiSensorLaneEstimator:
  """순정 비전·레이더·콤마 비전 융합 실시간 차로 추정기 (EMA + 15프레임 히스테리시스 + 차선변경 오도메트리)."""

  DEFAULT_LANE_W = 3.20
  MAX_TOTAL_LANES = 6
  HYSTERESIS_FRAMES = 15   # 0.75초(20Hz) 연속 유지 시에만 차로 번호 갱신 (채터링 방지)

  def __init__(self) -> None:
    self._ema_left_m: Optional[float] = None
    self._ema_right_m: Optional[float] = None
    self._last_est = LanePositionEstimate(1, 2, 0, 1, 0.0, "")
    self._cand_key: Optional[tuple] = None
    self._cand_frames: int = 0
    self._initialized: bool = False

  def notify_lane_change_completed(self, direction: str, lane_w: float = DEFAULT_LANE_W) -> None:
    """차선변경 완료 시 EMA 추정 거리를 즉시 1차로 폭만큼 시프트하고 히스테리시스 즉시 반영."""
    w = max(2.6, min(4.2, lane_w))
    if direction == "left":
      if self._ema_left_m is not None:
        self._ema_left_m = max(0.5 * w, self._ema_left_m - w)
      if self._ema_right_m is not None:
        self._ema_right_m = min(22.0, self._ema_right_m + w)
    elif direction == "right":
      if self._ema_right_m is not None:
        self._ema_right_m = max(0.5 * w, self._ema_right_m - w)
      if self._ema_left_m is not None:
        self._ema_left_m = min(22.0, self._ema_left_m + w)
    self._initialized = False  # 차선변경 직후 1회 즉시 갱신 허용

  @staticmethod
  def _radar_min_lanes_on_side(
      can_sensors: GV80CanSensorSnapshot,
      is_left: bool,
      lane_w: float,
      v_ego_ms: float = 0.0,
  ) -> int:
    """전방 200m + 코너 100m 레이더에서 '같은 방향 주행 차량'만 걸러 최소 차로 수 하한 추정."""
    sign = 1.0 if is_left else -1.0
    max_lat = 0.0
    all_tracks = list(can_sensors.fwd_tracks) + (
        list(can_sensors.corner_left_tracks) if is_left else list(can_sensors.corner_right_tracks)
    )
    # 정지물체·반대차로 마주오는 차량 제외 (절대속도가 자차의 35% 이상인 동방향 차량만)
    min_rel_v = -max(4.0, 0.65 * v_ego_ms)
    for trk in all_tracks:
      lat = trk.lat_dist_m * sign
      if -50.0 <= trk.long_dist_m <= 100.0 and 2.0 <= lat <= 8.5 and trk.rel_speed_ms >= min_rel_v:
        if lat > max_lat:
          max_lat = lat
    if max_lat <= 0.0:
      return 0
    return min(2, max(0, int(round(max_lat / lane_w))))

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
  ) -> LanePositionEstimate:
    w = lane_width_m if 2.4 <= lane_width_m <= 4.2 else self.DEFAULT_LANE_W

    # 1. 좌측 경계 거리 후보 수집 (콤마 비전 roadEdge + 순정 프리스페이스)
    left_cands = []
    if 1.0 <= left_road_edge_m <= 22.0:
      left_cands.append(left_road_edge_m)
    if can_sensors.can_frames_seen > 0 and not can_sensors.left_fs.is_stale and 1.0 <= can_sensors.left_fs.wall_dist_m <= 22.0:
      left_cands.append(can_sensors.left_fs.wall_dist_m)
    # 옆차로 대형트럭 통과로 프리스페이스만 급격히 짧아진 경우(>2.5m 괴리 + 좌측차로 존재): roadEdge 우선
    if len(left_cands) == 2 and left_lane_available and (left_cands[0] - left_cands[1]) > 2.5:
      raw_left_m = left_cands[0]
    else:
      raw_left_m = min(left_cands) if left_cands else (0.5 * w if not left_lane_available else 1.5 * w)

    # 순정 비전(0x2A4) 황색 중앙선: 내 차가 정확히 좌측 끝(1차로)
    if left_line_yellow:
      raw_left_m = 0.5 * w
    elif left_line_blue:
      # 청색 버스전용차로 경계: 왼쪽에 버스전용차로 1개 존재(일반차 기준 최좌측)
      raw_left_m = max(1.2 * w, min(raw_left_m, 1.5 * w))

    # 2. 우측 경계 거리 후보 수집
    right_cands = []
    if 1.0 <= right_road_edge_m <= 22.0:
      right_cands.append(right_road_edge_m)
    if can_sensors.can_frames_seen > 0 and not can_sensors.right_fs.is_stale and 1.0 <= can_sensors.right_fs.wall_dist_m <= 22.0:
      right_cands.append(can_sensors.right_fs.wall_dist_m)
    if len(right_cands) == 2 and right_lane_available and (right_cands[0] - right_cands[1]) > 2.5:
      raw_right_m = right_cands[0]
    else:
      raw_right_m = min(right_cands) if right_cands else (0.5 * w if not right_lane_available else 1.5 * w)
    if not right_lane_available and right_line_solid:
      raw_right_m = min(raw_right_m, 0.6 * w)

    # 3. 부드러운 EMA 필터링 (황색선/끝차로 확실 시 빠르게 수렴)
    alpha_l = 0.45 if left_line_yellow or not left_lane_available else 0.18
    alpha_r = 0.45 if not right_lane_available else 0.18
    self._ema_left_m = raw_left_m if self._ema_left_m is None else (alpha_l * raw_left_m + (1.0 - alpha_l) * self._ema_left_m)
    self._ema_right_m = raw_right_m if self._ema_right_m is None else (alpha_r * raw_right_m + (1.0 - alpha_r) * self._ema_right_m)

    # 4. 좌/우 차로 수 계산 + 전방위 레이더 차량 분포 하한 보정
    n_left = max(0, int(round((self._ema_left_m - 0.5 * w) / w)))
    n_right = max(0, int(round((self._ema_right_m - 0.5 * w) / w)))

    if left_line_yellow or not left_lane_available:
      n_left = 0
    else:
      n_left = max(n_left, self._radar_min_lanes_on_side(can_sensors, is_left=True, lane_w=w, v_ego_ms=v_ego_ms))

    if not right_lane_available:
      n_right = 0
    else:
      n_right = max(n_right, self._radar_min_lanes_on_side(can_sensors, is_left=False, lane_w=w, v_ego_ms=v_ego_ms))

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

    # 5. 추정 신뢰도 산출 (독립 센서 출처가 많을수록 상승, 센서 간 큰 괴리 시 감점)
    conf = 0.35
    if left_cands and right_cands:
      conf += 0.30
    if can_sensors.can_frames_seen > 0 and not can_sensors.left_fs.is_stale and not can_sensors.right_fs.is_stale:
      conf += 0.20
    if left_line_yellow or left_line_blue or not left_lane_available or not right_lane_available:
      conf += 0.15
    if len(left_cands) == 2 and abs(left_cands[0] - left_cands[1]) > 2.5:
      conf -= 0.20
    if len(right_cands) == 2 and abs(right_cands[0] - right_cands[1]) > 2.5:
      conf -= 0.20
    conf = max(0.0, min(1.0, conf))

    # 6. 히스테리시스 확정 (초기화 직후/차선변경 직후에는 즉시 반영, 주행 중에는 15프레임 연속 유지 시 변경)
    key = (cur_lane, total)
    if not self._initialized:
      self._initialized = True
      self._cand_key = key
      self._cand_frames = self.HYSTERESIS_FRAMES
      self._last_est = LanePositionEstimate(cur_lane, total, cur_lane - 1, n_right, conf, f"{cur_lane}/{total}차로")
      return self._last_est

    if key == (self._last_est.current_lane, self._last_est.total_lanes):
      self._cand_key = key
      self._cand_frames = 0
      self._last_est = LanePositionEstimate(cur_lane, total, cur_lane - 1, n_right, conf, f"{cur_lane}/{total}차로")
      return self._last_est

    if key == self._cand_key:
      self._cand_frames += 1
    else:
      self._cand_key = key
      self._cand_frames = 1

    if self._cand_frames >= self.HYSTERESIS_FRAMES:
      self._last_est = LanePositionEstimate(cur_lane, total, cur_lane - 1, n_right, conf, f"{cur_lane}/{total}차로")
    return self._last_est
