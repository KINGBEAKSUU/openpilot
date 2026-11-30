import ast
import math
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.carrot.radar_motion.lane_change_gap import LaneChangeGapTracker, CHECK_TIMES

V_EGO = 25.0
T_FOLLOW = 0.7
STOP_DISTANCE = 5.0
MAX_ACCEL = 0.8


def radar_lead(distance, speed, lateral=0.0, track=1, accel=0.0, status=True):
  return NS(status=status, radar=True, radarTrackId=track, dRel=distance, yRel=lateral,
            vRel=speed - V_EGO, vLead=speed, aLeadK=accel)


def simulate(*, fast=True, lead_distance=60.0, lead_speed=21.0, direction=-1, yaw=0.04, blindspot=False,
             path_reentry=False, second=None, side=None, swap_primary_at=None, second_from=None, frames=50):
  """EV4-like overtake: ego yaws toward the destination at `yaw` rad/s while the
  departing lead stays in its lane (radar yRel left-positive, model y right-positive)."""
  tracker = LaneChangeGapTracker()
  heading = ego_y = 0.0
  plans, leads = [], []
  for i in range(frames):
    t = 10.0 + i * 0.05
    if i:
      ego_y += V_EGO * math.sin(heading + direction * yaw * 0.025) * 0.05
      heading += direction * yaw * 0.05
    distance = lead_distance + (lead_speed - V_EGO) * i * 0.05
    radar_y = -(0.0 - ego_y - distance * math.sin(heading)) / math.cos(heading)
    times = np.linspace(0, 4, 81)
    world_y = direction * (3.6 - (3.6 - direction * ego_y) * np.exp(-times))
    if path_reentry:
      world_y[times > 2.0] = 0.0
    xs = V_EGO * times
    ys = (world_y - ego_y - xs * math.sin(heading)) / math.cos(heading)
    track = 9 if swap_primary_at is not None and i >= swap_primary_at else 1
    primary = radar_lead(distance, lead_speed, radar_y, track=track)
    secondary = second if second_from is None or i >= second_from else None
    plans.append(tracker.update(
      now=t, direction=direction, v_ego=V_EGO, yaw_rate=direction * yaw,
      path_t=tuple(times), path_x=tuple(xs), path_y=tuple(ys),
      primary=primary, secondary=secondary, blindspot=blindspot, side_lead=side, fast=fast,
    ))
    leads.append(primary)
  return plans, leads


def credit(plan, primary):
  return plan.credit(primary, CHECK_TIMES, V_EGO, MAX_ACCEL, T_FOLLOW, STOP_DISTANCE, 1.0)


def test_clear_destination_lane_grants_full_follow_release_in_fast_mode_only():
  plans, leads = simulate(fast=True)
  assert plans[-1].confidence == 1.0, plans[-1].reason
  values = credit(plans[-1], leads[-1])
  assert values.max() == pytest.approx(T_FOLLOW * V_EGO)
  assert values[0] == 0.0  # the current obstacle never steps

  slow, slow_leads = simulate(fast=False)
  assert all(p.confidence == 0.0 for p in slow)
  assert not np.any(credit(slow[-1], slow_leads[-1]))


def test_fast_credit_starts_well_before_radar_handoff():
  plans, leads = simulate(fast=True)
  first = next(i for i, (p, l) in enumerate(zip(plans, leads, strict=True)) if np.any(credit(p, l)))
  assert first * 0.05 <= 1.0  # EV4 logs: radard handed off leadOne after 2.0-3.3 s


def test_credit_ramps_in_without_a_step():
  plans, leads = simulate(fast=True)
  amounts = [credit(p, l).max() for p, l in zip(plans, leads, strict=True)]
  first = next(i for i, a in enumerate(amounts) if a > 0.0)
  assert amounts[first] < 0.5 * T_FOLLOW * V_EGO
  assert amounts[first + 3] == pytest.approx(T_FOLLOW * V_EGO)


@pytest.mark.parametrize('distance,speed', [(14.6, 24.6), (20.0, 24.7), (25.0, 20.0)])
def test_close_departing_lead_is_not_released_while_still_in_lane(distance, speed):
  plans, leads = simulate(fast=True, lead_distance=distance, lead_speed=speed, frames=30)
  for plan, lead in zip(plans, leads, strict=True):
    if plan.clearance_s == 0.0:
      assert not np.any(credit(plan, lead))


@pytest.mark.parametrize('kwargs', [{'blindspot': True}, {'path_reentry': True}, {'yaw': 0.0}])
def test_blindspot_reentry_and_no_motion_never_grant_credit(kwargs):
  plans, leads = simulate(fast=True, **kwargs)
  assert not any(np.any(credit(p, l)) for p, l in zip(plans, leads, strict=True))


def test_slower_close_destination_lead_blocks_and_faster_one_allows():
  slower = radar_lead(12.0, 18.0, lateral=3.5, track=1105)
  plans, leads = simulate(fast=True, side=slower)
  assert not np.any(credit(plans[-1], leads[-1]))

  faster = radar_lead(12.0, 30.0, lateral=3.5, track=1105)
  plans, leads = simulate(fast=True, side=faster)
  assert np.any(credit(plans[-1], leads[-1]))
  assert plans[-1].targets[-1].radarTrackId == 1105


def test_destination_lead_appearing_mid_manoeuvre_is_checked_not_fatal():
  far_target = radar_lead(120.0, 26.0, lateral=3.5, track=2)
  plans, leads = simulate(fast=True, second=far_target, second_from=20)
  assert np.any(credit(plans[-1], leads[-1]))


def test_departing_lead_replacement_revokes_for_rest_of_manoeuvre():
  plans, leads = simulate(fast=True, swap_primary_at=30)
  assert np.any(credit(plans[25], leads[25]))
  assert all(not np.any(credit(p, l)) for p, l in zip(plans[30:], leads[30:], strict=True))


def test_fast_credit_never_exceeds_following_time_part():
  plans, leads = simulate(fast=True, lead_distance=80.0, lead_speed=24.0)
  for plan, lead in zip(plans, leads, strict=True):
    assert credit(plan, lead).max() <= T_FOLLOW * V_EGO + 1e-9


def test_production_adapter_passes_side_lead_only_in_fast_mode():
  path = Path(__file__).resolve().parents[1] / 'carrot_functions.py'
  source = path.read_text(encoding='utf-8')
  tree = ast.parse(source)
  method = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == '_update_lane_change_gap')
  text = ast.get_source_segment(source, method)
  assert "radar.leadLeft if direction == -1 else radar.leadRight) if fast else None" in text
  assert "fast=fast" in text


def _accel_helpers():
  path = Path(__file__).resolve().parents[1] / 'carrot_functions.py'
  tree = ast.parse(path.read_text(encoding='utf-8'))
  names = ('ramp_lane_change_accel_scale', 'lane_change_accel_limit')
  body = [n for n in tree.body if isinstance(n, ast.Assign)
          and any(isinstance(t, ast.Name) and t.id.startswith('LANE_CHANGE_ACCEL_') for t in n.targets)]
  body += [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name in names]
  namespace = {}
  exec(compile(ast.Module(body=body, type_ignores=[]), str(path), 'exec'), namespace)
  return namespace


@pytest.mark.parametrize('user,expected', [(0.7, 1.05), (0.8, 1.2), (1.0, 1.2), (1.6, 1.6), (0.0, 0.0)])
def test_lane_change_raises_low_accel_ceilings_but_never_lowers_high_ones(user, expected):
  ns = _accel_helpers()
  assert ns['lane_change_accel_limit'](user, 1.0) == user
  assert ns['lane_change_accel_limit'](user, 1.5) == pytest.approx(expected)


def test_lane_change_accel_scale_ramps_in_and_out_without_steps():
  ns = _accel_helpers()
  ramp, scale, dt = ns['ramp_lane_change_accel_scale'], 1.0, 0.05
  rising = []
  for _ in range(20):
    scale = ramp(scale, True, dt)
    rising.append(scale)
  assert rising[0] < 1.1 and rising[-1] == pytest.approx(1.5)
  assert sum(1 for s in rising if s < 1.5) == pytest.approx(9, abs=1)  # ~0.5 s
  falling = []
  for _ in range(40):
    scale = ramp(scale, False, dt)
    falling.append(scale)
  assert all(b <= a for a, b in zip(falling, falling[1:], strict=False))
  assert falling[0] > 1.45 and falling[-1] == 1.0
  assert sum(1 for s in falling if s > 1.0) == pytest.approx(29, abs=1)  # ~1.5 s
