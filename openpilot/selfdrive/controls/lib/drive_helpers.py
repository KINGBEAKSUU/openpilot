import math
import os
import time

import numpy as np
from openpilot.cereal import log
from opendbc.car.hyundai.values import CAR as HYUNDAI_CAR
from opendbc.car.vehicle_model import ACCELERATION_DUE_TO_GRAVITY
from openpilot.common.realtime import DT_CTRL, DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from opendbc.car.volkswagen.values import VolkswagenFlags


def is_volkswagen_meb(CP) -> bool:
  # VW MEB(ID.4/ID.5) 판별 단일 소스. 플랫폼 플래그 기반이라 향후 다른 VW angle 제어
  # 차종이 추가되어도 MEB 전용 경로(곡률 폐루프, 리드선택, FCW 게이트)가 오활성되지 않음.
  return CP.brand == "volkswagen" and bool(CP.flags & VolkswagenFlags.MEB)
import numpy as np

MIN_SPEED = 1.0
CONTROL_N = 17
CAR_ROTATION_RADIUS = 0.0
# This is a turn radius smaller than most cars can achieve
MAX_CURVATURE = 0.2
MAX_VEL_ERR = 5.0  # m/s

# EU guidelines (relaxed slightly for smoother high-speed curve authority)
MAX_LATERAL_JERK = 5.0  # m/s^3
MAX_LATERAL_ACCEL_NO_ROLL = 3.0  # m/s^2
MAX_LATERAL_ACCEL_NO_ROLL_LOW_SPEED = 4.5  # m/s^2

def apply_deadzone(error, deadzone):
  if error > deadzone:
    error -= deadzone
  elif error < - deadzone:
    error += deadzone
  else:
    error = 0.
  return error

def get_lag_adjusted_curvature(CP, v_ego, psis, curvatures, steer_actuator_delay, distances):
  if len(psis) != CONTROL_N:
    psis = [0.0]*CONTROL_N
    curvatures = [0.0]*CONTROL_N
    distances = [0.0] * CONTROL_N
  v_ego = max(MIN_SPEED, v_ego)

  # TODO this needs more thought, use .2s extra for now to estimate other delays
  delay = max(0.01, steer_actuator_delay)

  # MPC can plan to turn the wheel and turn back before t_delay. This means
  # in high delay cases some corrections never even get commanded. So just use
  # psi to calculate a simple linearization of desired curvature
  current_curvature_desired = curvatures[0]
  delayed_curvature_desired = np.interp(delay, ModelConstants.T_IDXS[:CONTROL_N], curvatures)
  future_curvature_desired = np.interp(1.2, ModelConstants.T_IDXS[:CONTROL_N], curvatures)

  psi = np.interp(delay, ModelConstants.T_IDXS[:CONTROL_N], psis)

  distance = max(np.interp(delay, ModelConstants.T_IDXS[:CONTROL_N], distances), 0.001)
  #average_curvature_desired = psi / (v_ego * delay)

  # curve -> straight or reverse curve
  if v_ego > 5 and abs(current_curvature_desired) > 0.002 and \
     (abs(future_curvature_desired) < 0.001 or np.sign(current_curvature_desired) != np.sign(future_curvature_desired)):
    psis_damping = 0.2
  else:
    psis_damping = 1.0
  #psi *= psis_damping


  average_curvature_desired = psi / distance
  desired_curvature = 2 * average_curvature_desired - current_curvature_desired

  # This is the "desired rate of the setpoint" not an actual desired rate
  max_curvature_rate = MAX_LATERAL_JERK / (v_ego**2) # inexact calculation, check https://github.com/commaai/openpilot/pull/24755
  safe_desired_curvature = np.clip(desired_curvature,
                                current_curvature_desired - max_curvature_rate * DT_MDL,
                                current_curvature_desired + max_curvature_rate * DT_MDL)
  return safe_desired_curvature

def clamp(val, min_val, max_val):
  clamped_val = float(np.clip(val, min_val, max_val))
  return clamped_val, clamped_val != val

def smooth_value(val, prev_val, tau, dt=DT_MDL):
  alpha = 1 - np.exp(-dt/tau) if tau > 0 else 1
  return alpha * val + (1 - alpha) * prev_val


# Laneless curvature smoothing: keep the baseline 0.10 s above 30 km/h and during real turns,
# while adding gentle low-speed damping on straight/mild-curvature driving below 30 km/h where
# 1/v^2 amplifies Jetson/big-model action noise into visible left-right steering wobble.
LANELESS_CURVATURE_SMOOTH_TAU = 0.10
LANELESS_LOW_SPEED_SMOOTH_EXTRA_TAU = 0.16
LANELESS_LOW_SPEED_SMOOTH_BP_MS = (3.0, 30.0 / 3.6)  # ~11..30 km/h
LANELESS_LOW_SPEED_CURV_BP = (0.006, 0.015)          # 1/m (R ~ 167..67 m): full damping straight, 0 on turns


def laneless_curvature_smooth_tau(v_ego: float, target_curvature: float, prev_curvature: float) -> float:
  speed_weight = float(np.interp(v_ego, LANELESS_LOW_SPEED_SMOOTH_BP_MS, [1.0, 0.0]))
  if speed_weight <= 0.0:
    return LANELESS_CURVATURE_SMOOTH_TAU
  curv_mag = max(abs(float(target_curvature)), abs(float(prev_curvature)))
  straight_weight = float(np.interp(curv_mag, LANELESS_LOW_SPEED_CURV_BP, [1.0, 0.0]))
  return LANELESS_CURVATURE_SMOOTH_TAU + LANELESS_LOW_SPEED_SMOOTH_EXTRA_TAU * speed_weight * straight_weight

def clip_curvature(v_ego, prev_curvature, new_curvature, roll,
                   max_lat_accel_low=MAX_LATERAL_ACCEL_NO_ROLL_LOW_SPEED,
                   max_lat_accel_high=MAX_LATERAL_ACCEL_NO_ROLL,
                   max_lat_jerk=MAX_LATERAL_JERK):
  # This function respects ISO lateral jerk and acceleration limits + a max curvature.
  # The limits default to the EU-guideline constants; controlsd overrides them with
  # the LatAccelMaxLow/High and LatJerkMax params (ej tab, real-time adjustable).
  v_ego = max(v_ego, MIN_SPEED)
  max_curvature_rate = max_lat_jerk / (v_ego ** 2)  # inexact calculation, check https://github.com/commaai/openpilot/pull/24755
  new_curvature = np.clip(new_curvature,
                          prev_curvature - max_curvature_rate * DT_CTRL,
                          prev_curvature + max_curvature_rate * DT_CTRL)

  roll_compensation = roll * ACCELERATION_DUE_TO_GRAVITY
  # Avoid an abrupt authority drop at 100 km/h. Gradually transition from
  # the low-speed allowance to the high-speed EU-guideline limit.
  max_lateral_accel_no_roll = float(np.interp(
    v_ego,
    [80 / 3.6, 120 / 3.6],
    [max_lat_accel_low, max_lat_accel_high],
  ))
  max_lat_accel = max_lateral_accel_no_roll + roll_compensation
  min_lat_accel = -max_lateral_accel_no_roll + roll_compensation
  new_curvature, limited_accel = clamp(new_curvature, min_lat_accel / v_ego ** 2, max_lat_accel / v_ego ** 2)

  new_curvature, limited_max_curv = clamp(new_curvature, -MAX_CURVATURE, MAX_CURVATURE)
  return float(new_curvature), limited_accel or limited_max_curv


def read_lat_accel_limits(params):
  """clip_curvature에 쓸 횡가속/저크 한도를 파라미터에서 읽는다.

  단위: 파라미터 값은 0.1 m/s^2 (횡가속) / 0.1 m/s^3 (저크) 단위의 정수.
  예: LatAccelMaxLow=45 -> 4.5 m/s^2.
  - 값 파일이 없으면 params_keys.h에 등록된 기본값(저속 45 / 고속 30 / 저크 50)을 쓴다.
  - 키가 등록되지 않은 구 빌드(UnknownKeyName)나 읽기 오류 시 상수 기본값으로 폴백한다.
  - 0 이하나 비정상 값은 안전 범위로 클립한다. 한도가 0이 되면 곡률이 0으로 잘려
    조향이 안 되므로, 하한 0.5 m/s^2를 둔다.
  """
  try:
    low = params.get("LatAccelMaxLow", return_default=True)
    high = params.get("LatAccelMaxHigh", return_default=True)
    jerk = params.get("LatJerkMax", return_default=True)
    low = float(low) * 0.1 if low is not None else MAX_LATERAL_ACCEL_NO_ROLL_LOW_SPEED
    high = float(high) * 0.1 if high is not None else MAX_LATERAL_ACCEL_NO_ROLL
    jerk = float(jerk) * 0.1 if jerk is not None else MAX_LATERAL_JERK
  except Exception:
    return (MAX_LATERAL_ACCEL_NO_ROLL_LOW_SPEED, MAX_LATERAL_ACCEL_NO_ROLL, MAX_LATERAL_JERK)
  if not math.isfinite(low):
    low = MAX_LATERAL_ACCEL_NO_ROLL_LOW_SPEED
  if not math.isfinite(high):
    high = MAX_LATERAL_ACCEL_NO_ROLL
  if not math.isfinite(jerk):
    jerk = MAX_LATERAL_JERK
  return (float(np.clip(low, 0.5, 12.0)),
          float(np.clip(high, 0.5, 10.0)),
          float(np.clip(jerk, 0.5, 20.0)))


# 카메라 오프셋 보정 (CameraOffsetCorrector)
# 카메라 오프셋은 "모델 경로 기준으로 차를 옆으로 일정량 밀어준다"는
# 고정 이동이다. 차선 위치를 보지 않고 모델
# 경로 기준으로 밀어주므로 차선이 0개/1개여도 동작한다 — 1차선 도로와
# 차선 하나만 보이는 도로에서 차가 중앙선 쪽에 붙는 문제를 잡는 것이
# 목적이다. 대신 게이트가 있다: (왼쪽 차선만 보임) 또는 (제일 왼쪽
# 차선)일 때만 작동한다. 게이트가 없으면 평소 주행에서도 차가 한쪽으로
# 치우쳐 있기 때문이다. 계산은 pure pursuit이고, 가드는 확률
# 히스테리시스, 차선변경 홀드오프, 저속 페이드인, 슬루 제한이다.
# 레인리스 최소거리 클램프·차로 중앙 보정은 2026-12-04에 삭제했으므로,
# 오프셋이 차를 선 쪽으로 밀어도 막아 주는 보정은 없다.
CAMERA_OFFSET_PROB_ON = 0.5
CAMERA_OFFSET_PROB_OFF = 0.3
# 먼왼쪽 차선([0])은 검출이 약해서 0.5 기준이면 2차선에서도 확률이
# 0.46~0.54로 경계에 걸려 오판함 (2026-11-24 rlog__5__3 확인 — 1차선에서는
# 0.02~0.03으로 명확히 꺼짐). 먼 차선 존재 판단은 0.35 기준으로 본다.
CAMERA_OFFSET_FAR_PROB_ON = 0.35
CAMERA_OFFSET_FAR_PROB_OFF = 0.25
CAMERA_OFFSET_LOOKAHEAD_TIME = 1.0  # s, 룩어헤드 거리 = 속도 x 1초
CAMERA_OFFSET_LOOKAHEAD_MIN = 5.0  # m
CAMERA_OFFSET_LOOKAHEAD_MAX = 30.0  # m
CAMERA_OFFSET_MAX_LAT_ACCEL = 1.5  # m/s^2, 보정이 만드는 횡가속 상한
CAMERA_OFFSET_MAX_CURVATURE = 0.02  # 1/m, 보정 곡률 절대 상한 (저속 과조향 방지)
CAMERA_OFFSET_DEFAULT_M = 0.0  # m, 기본값 0 = 꺼짐
CAMERA_OFFSET_MAX_M = 0.5  # m, 카탈로그 ±50cm
CAMERA_OFFSET_LANE_CHANGE_HOLDOFF_SEC = 2.0  # s
CAMERA_OFFSET_SLEW_RATE = 0.01  # 1/m/s
CAMERA_OFFSET_GATE_ON_SEC = 1.0  # s, 게이트 조건이 이만큼 유지돼야 켜짐
CAMERA_OFFSET_GATE_OFF_HOLD_SEC = 2.0  # s, 조건 상실 후 이만큼 유지돼야 꺼짐
CAMERA_OFFSET_FILE_REREAD_SEC = 1.0  # s, 백킹 파일 폴백 재읽기 간격


class CameraOffsetCorrector:
  """레인리스 조향용 카메라 오프셋 보정기.

  update()는 모델 곡률에 더할 곡률 보정(1/m)을 반환한다.
  부호 규약 (controlsd와 동일): 양의 곡률 = 우회전(+y 방향). y는 +가 우측.
  오프셋이 양수면 차를 오른쪽으로, 음수면 왼쪽으로 일정량 밀어준다.

  게이트 판정:
  - 왼쪽만 보임: 왼쪽 차선([1]) 활성 AND 오른쪽 차선([2]) 비활성.
    오른쪽만 보일 때는 제외한다 — 오른쪽 끝 차선에서 오른쪽으로 밀면
    연석 쪽으로 가기 때문이다.
  - 제일 왼쪽: 왼쪽 차선 활성 AND 먼왼쪽 차선([0]) 비활성. 왼쪽에 차선이
    더 있으면 [0]이 보인다. 먼 차선은 검출이 약해서 0.35/0.25 기준을 쓴다.
  게이트 조건이 1초 유지돼야 켜지고, 상실 후 2초 유지돼야 꺼진다
  (차선 확률 출렁임에 보정이 껐다 켜졌다 하지 않게).

  모델 데이터가 불완전하거나 파라미터 읽기에 실패하면 0.0을 반환해
  controlsd가 죽지 않는다.
  """

  def __init__(self, params):
    self.params = params
    self.left_active = False
    self.right_active = False
    self.far_left_active = False
    self.last_correction = 0.0
    self._lane_change_holdoff_until = 0.0
    self._prev_kappa = 0.0
    self._prev_time = None
    # 게이트 상태: 조건 유지 시작 시각 / 조건 상실 시작 시각.
    self._gate_on = False
    self._gate_cond_since = None
    self._gate_lost_since = None
    # 백킹 파일 폴백 상태: 키 미등록(구 빌드) 시 typed getter가 예외를
    # 던지므로, 한 번 실패하면 등록 안 됨으로 기억하고 파일만 본다
    # (매 사이클 예외를 던지는 비용 방지). 파일은 1초마다 다시 읽는다.
    # 리빌드 후에는 controlsd가 재시작되며 상태가 초기화된다.
    self._key_registered = None
    self._file_offset_cm = None
    self._file_reread_until = 0.0

  def _read_offset_file_cm(self):
    """백킹 파일(/data/params/d/CameraOffset)을 직접 읽어 cm 값을 반환한다.

    웹 서버는 미등록 키도 파일에 직접 쓰므로(services/params.py), 재빌드
    전에도 이 폴백으로 오프셋 값을 읽을 수 있다. 1초마다 다시 읽는다
    (매 사이클 파일 읽기는 금지). 없거나 읽을 수 없으면 마지막으로 읽은
    값을 유지하고, 한 번도 못 읽었으면 None.
    carrot_param_cache.py의 _read_param_file과 동일한 경로 검증
    (경로 이탈 방지).
    """
    now = time.monotonic()
    if now < self._file_reread_until:
      return self._file_offset_cm
    self._file_reread_until = now + CAMERA_OFFSET_FILE_REREAD_SEC
    try:
      key = "CameraOffset"
      param_dir = os.path.abspath(self.params.get_param_path())
      param_path = os.path.abspath(self.params.get_param_path(key))
      if os.path.normcase(os.path.dirname(param_path)) != os.path.normcase(param_dir):
        return self._file_offset_cm
      with open(param_path, "rb") as f:
        raw = f.read().decode("utf-8", errors="replace").strip()
      self._file_offset_cm = float(raw)
    except Exception:
      pass
    return self._file_offset_cm

  def _read_settings(self):
    """오프셋(m)을 읽는다. 양수 = 우측 이동.

    get(..., return_default=True)을 쓴다. 키 미등록(구 빌드) 시
    UnknownKeyName이 던져지므로, 그때는 백킹 파일을 직접 읽는다.
    파일이 없거나 읽기에 실패하면 0.0 (꺼짐). ±50cm로 자른다.
    """
    raw = None
    if self._key_registered is not False:
      try:
        raw = self.params.get("CameraOffset", return_default=True)
        self._key_registered = True
      except Exception:
        self._key_registered = False
    if self._key_registered is False:
      raw = self._read_offset_file_cm()
    if raw is None:
      return CAMERA_OFFSET_DEFAULT_M
    try:
      offset_m = float(raw) * 0.01
    except (TypeError, ValueError):
      return CAMERA_OFFSET_DEFAULT_M
    if not math.isfinite(offset_m):
      return CAMERA_OFFSET_DEFAULT_M
    return float(np.clip(offset_m, -CAMERA_OFFSET_MAX_M, CAMERA_OFFSET_MAX_M))

  def update(self, md, v_ego, lane_changing):
    """모델 곡률에 더할 곡률 보정(1/m)을 계산한다. 양수 = 우회전."""
    kappa = self._update_impl(md, v_ego, lane_changing)
    kappa = self._slew_limit(kappa)
    self.last_correction = kappa
    return kappa

  def _slew_limit(self, kappa):
    """보정 곡률의 변화율을 제한한다 (급조향 방지)."""
    now = time.monotonic()
    if self._prev_time is None or (now - self._prev_time) > 0.5:
      self._prev_time = now
      self._prev_kappa = 0.0
      return 0.0
    dt = min(max(now - self._prev_time, 0.0), 0.1)
    self._prev_time = now
    max_delta = CAMERA_OFFSET_SLEW_RATE * dt
    self._prev_kappa += float(np.clip(kappa - self._prev_kappa, -max_delta, max_delta))
    return self._prev_kappa

  def _reset_gate(self):
    self._gate_on = False
    self._gate_cond_since = None
    self._gate_lost_since = None

  def _update_impl(self, md, v_ego, lane_changing):
    """update()의 본체. 보정 곡률만 계산한다."""
    self.last_correction = 0.0
    offset_m = self._read_settings()
    if offset_m == 0.0:
      self.left_active = False
      self.right_active = False
      self.far_left_active = False
      self._reset_gate()
      return 0.0
    # 차선변경 중에는 선을 넘는 것이 의도된 동작이므로 보정하지 않는다.
    # 종료 후 홀드오프(2초) 동안도 보정하지 않는다 (새 차선 안착 전 큰 오차 방지).
    now = time.monotonic()
    if lane_changing:
      self.left_active = False
      self.right_active = False
      self.far_left_active = False
      self._reset_gate()
      self._lane_change_holdoff_until = now + CAMERA_OFFSET_LANE_CHANGE_HOLDOFF_SEC
      return 0.0
    if now < self._lane_change_holdoff_until:
      self._reset_gate()
      return 0.0
    # 저속 페이드인: 5km/h 이하 0, 10km/h 이상 100%
    strength = float(np.interp(v_ego * 3.6, [5.0, 10.0], [0.0, 1.0]))
    if strength <= 0.0:
      self._reset_gate()
      return 0.0
    try:
      return self._compute(md, v_ego, offset_m, strength)
    except Exception:
      self._reset_gate()
      return 0.0

  def _compute(self, md, v_ego, offset_m, strength):
    # 오프셋 보정은 차선 위치가 아니라 확률만 본다. 확률 4개가 없으면
    # 게이트를 판단할 수 없으므로 보정하지 않는다.
    if len(md.laneLineProbs) < 4:
      return 0.0

    # 확률 히스테리시스: 인접 차선은 0.5 켜짐 / 0.3 꺼짐,
    # 먼 차선은 검출이 약해서 0.35 켜짐 / 0.25 꺼짐.
    l_prob = float(md.laneLineProbs[1])
    r_prob = float(md.laneLineProbs[2])
    f_prob = float(md.laneLineProbs[0])
    if l_prob > CAMERA_OFFSET_PROB_ON:
      self.left_active = True
    elif l_prob < CAMERA_OFFSET_PROB_OFF:
      self.left_active = False
    if r_prob > CAMERA_OFFSET_PROB_ON:
      self.right_active = True
    elif r_prob < CAMERA_OFFSET_PROB_OFF:
      self.right_active = False
    if f_prob > CAMERA_OFFSET_FAR_PROB_ON:
      self.far_left_active = True
    elif f_prob < CAMERA_OFFSET_FAR_PROB_OFF:
      self.far_left_active = False

    # 게이트 조건: (왼쪽 차선만 보임) 또는 (제일 왼쪽 차선).
    left_only = self.left_active and not self.right_active
    leftmost = self.left_active and not self.far_left_active
    cond = left_only or leftmost
    # 디바운스: 조건이 1초 유지돼야 켜지고, 상실 후 2초 유지돼야 꺼진다.
    # 차선 확률이 출렁여도 보정이 껐다 켜졌다 하지 않게 한다.
    now = time.monotonic()
    if cond:
      if self._gate_cond_since is None:
        self._gate_cond_since = now
      self._gate_lost_since = None
      if now - self._gate_cond_since >= CAMERA_OFFSET_GATE_ON_SEC:
        self._gate_on = True
    else:
      if self._gate_lost_since is None:
        self._gate_lost_since = now
      self._gate_cond_since = None
      if now - self._gate_lost_since >= CAMERA_OFFSET_GATE_OFF_HOLD_SEC:
        self._gate_on = False
    if not self._gate_on:
      return 0.0

    # 룩어헤드 거리: 1초 앞 지점 (5~30m).
    lookahead = float(np.clip(v_ego * CAMERA_OFFSET_LOOKAHEAD_TIME,
                              CAMERA_OFFSET_LOOKAHEAD_MIN, CAMERA_OFFSET_LOOKAHEAD_MAX))
    # 곡률 변환 (pure pursuit): κ = 2·offset / L². 양의 오프셋(우측 이동)은
    # 양의 곡률(우회전)이다. L = v×1초이므로 보정이 만드는 횡가속은
    # 2·offset으로 속도와 무관하다 (30cm → 0.6 m/s²).
    kappa = 2.0 * offset_m * strength / (lookahead ** 2)
    max_kappa = min(CAMERA_OFFSET_MAX_LAT_ACCEL / max(v_ego, MIN_SPEED) ** 2,
                    CAMERA_OFFSET_MAX_CURVATURE)
    kappa = float(np.clip(kappa, -max_kappa, max_kappa))
    self.last_correction = kappa
    return kappa


def get_accel_from_plan(speeds, accels, t_idxs, action_t=DT_MDL, vEgoStopping=0.05):
  if len(speeds) == len(t_idxs):
    v_now = speeds[0]
    a_now = accels[0]
    v_target = np.interp(action_t, t_idxs, speeds)
    a_target = 2 * (v_target - v_now) / (action_t) - a_now
    v_target_1sec = np.interp(action_t + 1.0, t_idxs, speeds)
    v_max = np.max(speeds)
  else:
    v_now = 0.0
    a_now = 0.0
    v_target = 0.0
    v_target_1sec = 0.0
    a_target = 0.0
    v_max = 0.0
  should_stop = (v_target < vEgoStopping and
                 v_target_1sec < vEgoStopping)
  return a_target, should_stop, v_now, v_max #v_target #v_now

def curv_from_psis(psi_target, psi_rate, vego, action_t):
  vego = np.clip(vego, MIN_SPEED, np.inf)
  curv_from_psi = psi_target / (vego * action_t)
  return 2*curv_from_psi - psi_rate / vego

def get_curvature_from_plan(yaws, yaw_rates, t_idxs, vego, action_t):
  psi_target = np.interp(action_t, t_idxs, yaws)
  psi_rate = yaw_rates[0]
  return curv_from_psis(psi_target, psi_rate, vego, action_t)


# 진입 전용 선행 조향 (LatEntryLead). EV4 커브·램프 진입 11건(2026-11-17/18/21 로그)에서
# 실제 회전이 목표 곡률을 0.26초 늦게 따라가 진입 동안 목표의 약 80%만 돌았다. 꾸준한
# 곡률 구간은 이미 안쪽(11~25cm)이라 조향비를 올리면 완만한 커브에서 파고든다.
# 그래서 |목표 곡률|이 커지는 동안에만 곡률 변화율 × 선행시간만큼 미리 더 꺾는다.
ENTRY_LEAD_RATE_TAU = 0.15     # s, 곡률 변화율 저역 필터 (모델 20Hz 계단을 평탄화)
ENTRY_LEAD_MAX_FRACTION = 0.35  # 선행량 상한: 현재 |목표 곡률|의 35%
ENTRY_LEAD_MAX_CURVATURE = 0.01  # 1/m, 절대 상한
ENTRY_LEAD_SPEED_BP = (8.0, 12.0)  # m/s, 이 구간에서 0 -> 100% 페이드인
ENTRY_LEAD_MAX_SECONDS = 0.5
ENTRY_LEAD_PARAM_PERIOD = 50   # 프레임마다 파라미터 재읽기 (0.5초)


class EntryLeadCorrector:
  """커브 진입(목표 곡률 크기가 커지는 중)에만 선행 곡률을 낸다. 양수/음수 부호는 목표 곡률과 같다.

  LatEntryLead 파라미터: 1/100초 단위 선행시간, 0이면 꺼짐(기본). 꾸준한 곡률과
  탈출(크기가 줄어드는 중)에는 0이며, 상한은 현재 목표 곡률의 일정 비율로 묶어
  직선에서 출렁이지 않게 한다. 결과는 LaC에 넘기는 곡률에만 더하고 목표 곡률
  상태(평활·한도·로그)는 바꾸지 않는다.
  """

  def __init__(self, params, dt=DT_CTRL):
    self.params = params
    self.dt = dt
    self.lead_time = 0.0
    self._frame = 0
    self.reset()

  def reset(self):
    self._prev = None
    self._rate = 0.0
    self.last_lead = 0.0

  def _read_lead_time(self):
    try:
      raw = self.params.get("LatEntryLead", return_default=True)
      value = float(raw) * 0.01 if raw is not None else 0.0
    except Exception:
      value = 0.0
    if not math.isfinite(value):
      value = 0.0
    return float(np.clip(value, 0.0, ENTRY_LEAD_MAX_SECONDS))

  def update(self, desired_curvature, v_ego, active, suppress=False):
    if self._frame % ENTRY_LEAD_PARAM_PERIOD == 0:
      self.lead_time = self._read_lead_time()
    self._frame += 1

    k = float(desired_curvature)
    if not active or not math.isfinite(k) or not math.isfinite(v_ego):
      self.reset()
      return 0.0
    if self._prev is None:
      self._prev = k
    raw_rate = (k - self._prev) / self.dt
    self._prev = k
    alpha = self.dt / (ENTRY_LEAD_RATE_TAU + self.dt)
    self._rate += alpha * (raw_rate - self._rate)

    # 필터된 변화율과 이번 프레임 변화율이 모두 '커지는 중'일 때만 (정점 직후 필터 지연으로 더 꺾지 않게)
    if suppress or self.lead_time <= 0.0 or self._rate * k <= 0.0 or raw_rate * k <= 0.0:
      self.last_lead = 0.0
      return 0.0
    strength = float(np.interp(v_ego, ENTRY_LEAD_SPEED_BP, [0.0, 1.0]))
    limit = min(ENTRY_LEAD_MAX_FRACTION * abs(k), ENTRY_LEAD_MAX_CURVATURE)
    self.last_lead = float(np.clip(self.lead_time * self._rate * strength, -limit, limit))
    return self.last_lead
