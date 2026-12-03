"""GV80 순정 P6 HUD(ADRV_0x1ea) 4모서리 차량 표시용 순수 매칭/패킹 로직.

corner241 코너 레이더 객체(openpilot 좌표계: 전방 +x, 좌측 +y)를
LF/RF/LR/RR 사분면으로 분류해 각 사분면의 최근접 유효 차량 1대를 고르고,
ADRV_0x1ea(BO_ 490, hyundai_canfd_generated.dbc) 신호값으로 변환한다.

이 모듈은 표시 전용이다. 종방향/컷인 제어 경로는 이 결과를 읽지 않는다.
"""

import math

SIDES = ("LF", "RF", "LR", "RR")

# 사분면 판정: 인접 차로 대역 (m)
LANE_MIN_ABS_Y = 1.5
LANE_MAX_ABS_Y = 5.2

# HUD 표시용 옆 차로 중앙 스냅 횡위치 (m) — raw 코너레이더 y 흔들림(지그재그) 방지
SNAP_LANE_LATERAL = 3.4

# ADRV_0x1ea 비트폭 상한 (DBC BO_ 490, 0.1 m 단위)
FRONT_MAX_DISTANCE = 204.7   # LF/RF_DETECT_DISTANCE 11-bit
FRONT_MAX_LATERAL = 12.7     # LF/RF_DETECT_LATERAL 7-bit
REAR_MAX_DISTANCE = 25.5     # LR/RR_DETECT_DISTANCE 8-bit -> 255 * 0.1
REAR_MAX_LATERAL = 6.3       # LR/RR_DETECT_LATERAL 6-bit -> 63 * 0.1

# 레이더 유효성: corner241 파서와 동일하게 REL_SPEED <= -99는 무효 센티넬
INVALID_VREL = -99.0
# 매칭 대상 종방향 범위: 원거리 노이즈를 줄이기 위해 전방 45 m, 후방 25.5 m로 제한
MAX_FRONT_X = 45.0
MAX_REAR_X = 25.5

# 정지 물체 필터는 시속 약 30 km/h (8.3 m/s) 이상 주행 시에만 적용해
# 시내·정체 구간 옆 차로 서행/정차 차량이 사라지지 않게 한다.
STATIONARY_FILTER_MIN_VEGO = 8.3

# 기본 소실 홀드 및 진입 디바운스/스무딩 파라미터
HOLD_UPDATES = 10
ENTER_UPDATES = 1
DIST_EMA_ALPHA = 0.25
DIST_JUMP_RESET_M = 18.0

# leadOne 중복 판정 및 전방 범퍼 보정 (m)
# corner241 LONG_DIST는 차량 중심 기준, leadOne.dRel은 앞차 뒤범퍼 기준이라
# GV80 실차 로그 기준 약 +2.4 m 차이가 난다.
CORNER241_CENTER_TO_BUMPER_OFFSET = 2.4
LEAD_DEDUP_DX = 2.5
LEAD_DEDUP_DY = 1.5

# 주차 스모크 테스트 고정 객체: 전 사분면 거리 8.0 m, 횡 3.2 m
SMOKE_TEST_DISTANCE = 8.0
SMOKE_TEST_LATERAL = 3.2


def quadrant_of(x: float, y: float):
  """(x, y) -> 'LF'/'RF'/'LR'/'RR' 또는 None (인접 차로 대역 밖)."""
  if not (LANE_MIN_ABS_Y <= abs(y) <= LANE_MAX_ABS_Y):
    return None
  if x >= 0.0:
    return "LF" if y > 0.0 else "RF"
  return "LR" if y > 0.0 else "RR"


def select_corner_objects(points, lead_one=None, v_ego=None, snap_lateral: bool = True):
  """레이더 객체 목록에서 사분면별 최근접 유효 차량을 고른다.

  points: (x, y, v_rel) iterable. x는 차량 중심 기준 부호 있는 종방향 거리(m).
  lead_one: (d_rel, y_rel) 또는 None. 전방 후보가 leadOne과 같은 객체면 제외.
  v_ego: 자차 속도(m/s). 고속 주행(>= 8.3 m/s) 중 정지 물체(|v_rel + v_ego| < 0.5)만 제외.
  snap_lateral: True면 횡위치를 옆 차로 중앙(SNAP_LANE_LATERAL)으로 고정해 지그재그를 막는다.
  반환: {side: (distance, lateral) or None}. distance/lateral은 절댓값(m).
  """
  best = {side: None for side in SIDES}
  best_abs_x = {side: math.inf for side in SIDES}
  for point in points:
    x, y, v_rel = float(point[0]), float(point[1]), float(point[2])
    if not all(math.isfinite(v) for v in (x, y, v_rel)):
      continue
    if v_rel <= INVALID_VREL:
      continue
    if x >= 0.0 and x > MAX_FRONT_X:
      continue
    if x < 0.0 and -x > MAX_REAR_X:
      continue
    if v_ego is not None and v_ego >= STATIONARY_FILTER_MIN_VEGO and abs(v_rel + v_ego) < 0.5:
      continue  # 고속 주행 중 정지 구조물(가드레일 등) 제외, 저속 정체 구간 옆차는 유지
    side = quadrant_of(x, y)
    if side is None:
      continue
    if lead_one is not None and x >= 0.0:
      x_bumper = x - CORNER241_CENTER_TO_BUMPER_OFFSET
      if abs(x_bumper - float(lead_one[0])) <= LEAD_DEDUP_DX and abs(y - float(lead_one[1])) <= LEAD_DEDUP_DY:
        continue  # 앞차는 별도 표시 경로가 담당하므로 모서리에서 중복 제거
    if abs(x) < best_abs_x[side]:
      best_abs_x[side] = abs(x)
      dist = max(0.0, x - CORNER241_CENTER_TO_BUMPER_OFFSET) if x >= 0.0 else abs(x)
      lat = SNAP_LANE_LATERAL if snap_lateral else abs(y)
      best[side] = (dist, lat)
  return best


class CornerObjectHold:
  """사분면별 진입 디바운스 + 거리 EMA 스무딩 + 소실 홀드.

  - enter_updates: 연속 N회 감지돼야 표시 시작 (1프레임 유령 깜빡임 차단)
  - ema_alpha: 표시 중 거리 변화에 이동평균 적용 (순간이동·지그재그 억제)
  - hold_updates: 짧은 소실 시 직전 값을 유지해 끊김 방지
  """

  def __init__(self, hold_updates: int = HOLD_UPDATES, enter_updates: int = ENTER_UPDATES,
               ema_alpha: float = DIST_EMA_ALPHA):
    self.hold_updates = hold_updates
    self.enter_updates = max(1, enter_updates)
    self.ema_alpha = ema_alpha
    self._values = {side: None for side in SIDES}
    self._misses = {side: 0 for side in SIDES}
    self._hits = {side: 0 for side in SIDES}

  def update(self, selected):
    out = {}
    for side in SIDES:
      value = selected.get(side)
      if value is not None:
        self._misses[side] = 0
        if self._values[side] is None:
          self._hits[side] += 1
          if self._hits[side] >= self.enter_updates:
            self._values[side] = value
            self._hits[side] = 0
        else:
          prev_d, _ = self._values[side]
          new_d, new_lat = value
          if abs(new_d - prev_d) >= DIST_JUMP_RESET_M or self.ema_alpha >= 1.0:
            smooth_d = new_d
          else:
            smooth_d = prev_d + self.ema_alpha * (new_d - prev_d)
          self._values[side] = (smooth_d, new_lat)
      else:
        self._hits[side] = 0
        if self._values[side] is not None:
          self._misses[side] += 1
          if self._misses[side] > self.hold_updates:
            self._values[side] = None
            self._misses[side] = 0
      out[side] = self._values[side]
    return out


def corner_values(objects):
  """{side: (distance, lateral) or None} -> ADRV_0x1ea 신호값 dict.

  횡위치는 DBC상 부호 없는 절댓값으로 인코딩된다 (좌/우는 신호 이름으로 구분).
  거리도 전방은 +x, 후방은 |x|를 그대로 넣는다 (후방 8-bit 상한 25.5 m로 클리핑).
  """
  values = {}
  for side in SIDES:
    obj = objects.get(side) if objects else None
    if obj is None:
      values[f"{side}_DETECT"] = 0
      values[f"{side}_DETECT_DISTANCE"] = 0.0
      values[f"{side}_DETECT_LATERAL"] = 0.0
      continue
    distance, lateral = float(obj[0]), float(obj[1])
    if side in ("LF", "RF"):
      distance = min(max(distance, 0.0), FRONT_MAX_DISTANCE)
      lateral = min(max(lateral, 0.0), FRONT_MAX_LATERAL)
    else:
      distance = min(max(distance, 0.0), REAR_MAX_DISTANCE)
      lateral = min(max(lateral, 0.0), REAR_MAX_LATERAL)
    values[f"{side}_DETECT"] = 1  # 1 = 회색 블록
    values[f"{side}_DETECT_DISTANCE"] = distance
    values[f"{side}_DETECT_LATERAL"] = lateral
  return values


def smoke_test_objects():
  """주차 스모크 테스트용 고정 객체: 4모서리 모두 거리 8.0 m, 횡 3.2 m."""
  return {side: (SMOKE_TEST_DISTANCE, SMOKE_TEST_LATERAL) for side in SIDES}
