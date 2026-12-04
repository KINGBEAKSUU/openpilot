import numpy as np
import pytest

from openpilot.selfdrive.controls.lib import drive_helpers as dh


class Settings:
  def __init__(self, **values):
    self.values = values

  def get(self, key, return_default=False):
    return self.values.get(key)


def test_path_clamp_keeps_configured_distance_and_yields_for_lane_change():
  from openpilot.selfdrive.controls.lib.lane_planner_2 import LanePlanner

  planner = LanePlanner()
  planner.params = Settings(ClampMinDistLane=140)
  planner.ll_x = np.array([0.0, 20.0])
  planner.lll_y = np.array([-1.7, -1.7])
  planner.rll_y = np.array([1.7, 1.7])
  planner.l_prob = planner.r_prob = 0.9
  path = np.array([[0.0, -1.0, 0.0], [20.0, 1.0, 0.0]])
  assert planner.apply_min_distance_clamp(path.copy(), 10.0)[:, 1] == pytest.approx([-0.3, 0.3])
  planner.lane_change_multiplier = 0.0
  assert np.array_equal(planner.apply_min_distance_clamp(path.copy(), 10.0), path)


def test_ej_lateral_limit_settings_and_curvature_envelope():
  defaults = (4.5, 3.0, 5.0)
  assert dh.read_lat_accel_limits(Settings()) == defaults
  assert dh.read_lat_accel_limits(Settings(LatAccelMaxLow=999, LatAccelMaxHigh=999, LatJerkMax=999)) == (12.0, 10.0, 20.0)
  low, high, jerk = dh.read_lat_accel_limits(Settings(LatAccelMaxLow=30, LatAccelMaxHigh=25, LatJerkMax=40))
  assert (low, high, jerk) == (3.0, 2.5, 4.0)
  v_ego = 20.0
  curvature, limited = dh.clip_curvature(v_ego, 0.02, 0.02, 0.0,
                                         max_lat_accel_low=low, max_lat_accel_high=high, max_lat_jerk=jerk)
  assert limited and curvature * v_ego ** 2 == pytest.approx(low)
  curvature, _ = dh.clip_curvature(v_ego, 0.0, 0.02, 0.0, max_lat_jerk=jerk)
  assert curvature * v_ego ** 2 == pytest.approx(jerk * dh.DT_CTRL)


def test_requested_lateral_setting_maxima_reach_curvature_reader():
  assert dh.read_lat_accel_limits(Settings(LatAccelMaxLow=120, LatAccelMaxHigh=80, LatJerkMax=150)) == (12., 8., 15.)


def test_laneless_low_speed_smooth_tau_damps_straight_wobble_only():
  # Above 30 km/h: always baseline 0.10 s.
  assert dh.laneless_curvature_smooth_tau(30.0 / 3.6, 0.001, 0.001) == pytest.approx(0.10)
  assert dh.laneless_curvature_smooth_tau(25.0, 0.001, 0.001) == pytest.approx(0.10)
  # Straight low-speed (<= ~11 km/h): full 0.26 s damping.
  assert dh.laneless_curvature_smooth_tau(3.0, 0.002, 0.001) == pytest.approx(0.26)
  # Mid low-speed (20 km/h): smooth interpolation between 0.10 and 0.26 s.
  mid_tau = dh.laneless_curvature_smooth_tau(20.0 / 3.6, 0.002, 0.002)
  assert 0.15 < mid_tau < 0.22
  # Tight low-speed intersection turn (|curv| >= 0.015): immediately returns baseline 0.10 s (zero turn lag).
  assert dh.laneless_curvature_smooth_tau(3.0, 0.020, 0.005) == pytest.approx(0.10)
  assert dh.laneless_curvature_smooth_tau(3.0, 0.002, -0.020) == pytest.approx(0.10)
