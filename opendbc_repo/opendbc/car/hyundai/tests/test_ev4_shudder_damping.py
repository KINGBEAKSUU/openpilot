import math

import numpy as np

from opendbc.car import DT_CTRL
from opendbc.car.hyundai.shudder_damping import AngleStepSmoother, ShudderDamper

FULL = 250.0


def run_damper(torques, v_ego=8.0, active=True):
  d = ShudderDamper(FULL)
  return d, [d.update(t, v_ego, active) for t in torques]


def sine(freq, amp, seconds, offset=0.0):
  n = int(seconds / DT_CTRL)
  return [offset + amp * math.sin(2 * math.pi * freq * i * DT_CTRL) for i in range(n)]


def test_full_torque_without_oscillation():
  rng = np.random.default_rng(0)
  _, caps = run_damper(list(40 + 5 * rng.standard_normal(500)))
  assert min(caps) == FULL


def test_slow_driver_like_torque_keeps_full_torque():
  # 1 Hz, large amplitude: driver input / road crown, not shudder.
  _, caps = run_damper(sine(1.0, 150, 3.0))
  assert min(caps) == FULL


def test_10hz_ringing_drops_then_recovers():
  torques = sine(10.0, 120, 1.0) + [0.0] * 150
  d, caps = run_damper(torques, v_ego=8.0)
  assert min(caps) <= 151.0
  low = next(i for i, c in enumerate(caps) if c < FULL)
  assert low * DT_CTRL <= 0.3  # reacts within ~3 cycles of 10 Hz
  assert caps[-1] == FULL and not d.active


def test_damped_torque_rises_with_speed():
  _, slow = run_damper(sine(10.0, 120, 1.0), v_ego=5.0)
  _, fast = run_damper(sine(10.0, 120, 1.0), v_ego=20.0)
  assert min(slow) == 150.0
  assert min(fast) == 190.0


def test_inactive_resets():
  d = ShudderDamper(FULL)
  for t in sine(10.0, 120, 1.0):
    d.update(t, 8.0, True)
  assert d.update(0.0, 8.0, False) == FULL
  assert not d.active


def test_smoother_low_speed_only():
  s = AngleStepSmoother()
  s.update(0.0, 5.0, True)
  assert 0.0 < s.update(1.0, 5.0, True) < 1.0
  s = AngleStepSmoother()
  s.update(0.0, 20.0, True)
  assert s.update(1.0, 20.0, True) == 1.0


def test_smoother_tracks_ramp_with_small_lag():
  s = AngleStepSmoother()
  out = [s.update(0.2 * i, 5.0, True) for i in range(200)]
  assert abs(out[-1] - 0.2 * 199) < 0.5  # ~18 ms * 20 deg/s


def test_smoother_resets_to_target_when_inactive():
  s = AngleStepSmoother()
  s.update(0.0, 5.0, True)
  assert s.update(30.0, 5.0, False) == 30.0
