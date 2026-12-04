"""Exercise the roadside exception without an MPC, device, or CAN connection."""

from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib.lane_avoidance import LaneAvoidanceGuard


EGO_SPEED = 12.0
STEP = 0.05
START_TIME = 100.0
X = np.linspace(0.0, 80.0, 33)


def line(y):
  return SimpleNamespace(x=X.copy(), y=np.broadcast_to(y, X.shape).copy())


def model(side=1):
  return SimpleNamespace(
    position=line(-0.5 * side),
    laneLines=[line(-5.0), line(-1.9), line(1.9), line(5.0)],
    laneLineProbs=[0.0, 0.99, 0.99, 0.0],
    laneLineStds=[1.0, 0.10, 0.10, 1.0],
    roadEdges=[line(-3.0), line(3.0)],
    roadEdgeStds=[0.10, 0.10],
    velocity=SimpleNamespace(x=np.full(X.shape, EGO_SPEED)),
  )


def point(track_id, source, distance, model_y, *, speed=0.0, lateral_speed=0.0, measured=True):
  return SimpleNamespace(track_id=track_id, source=source, d_rel=distance, y_rel=-model_y,
                         v_rel=speed - EGO_SPEED, v_lead=speed, yv_rel=lateral_speed, measured=measured,
                         radar_track_state=2)


def pair(distance, side=1, *, speed=0.0):
  return (point(1, 'frontRadar', distance, side * 2.15, speed=speed),
          point(2, 'corner235', distance + 0.25, side * 2.20, speed=speed))


def step(guard, md, points, frame, *, radar_time=None, speed=EGO_SPEED, curvature=0.0, **kwargs):
  now = START_TIME + frame * STEP
  return guard.update(now, md, points, now if radar_time is None else radar_time, speed, curvature, **kwargs)


def drive(guard, md, side=1, *, start_distance=18.0, frames=16, object_speed=0.0):
  return [step(guard, md, pair(start_distance - (EGO_SPEED - object_speed) * STEP * n, side,
                               speed=object_speed), n)
          for n in range(frames)]


@pytest.mark.parametrize('fingerprint', ['KIA_EV4', 'KIA_K8_HEV_1ST_GEN'])
@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('object_speed', [0.0, 1.5])
def test_stationary_and_creeping_roadside_vehicles_are_mirrored(side, object_speed, fingerprint):
  results = drive(LaneAvoidanceGuard.for_vehicle(fingerprint), model(side), side, object_speed=object_speed)
  assert all(r.status == 'confirming' and r.strength == 0.0 for r in results[:6])
  assert results[-1].status == 'tracked'
  assert results[-1].side == side
  assert results[-1].strength == 1.0
  assert all(a.strength <= b.strength for a, b in zip(results, results[1:]))


@pytest.mark.parametrize('fingerprint', ['KIA_EV4', 'KIA_K8_HEV_1ST_GEN'])
@pytest.mark.parametrize('scenario', ['stopped_queue', 'front_only', 'corner_only', 'scc_only', 'unmeasured', 'centered'])
def test_rejects_unsupported_or_non_avoiding_paths(scenario, fingerprint):
  guard, md = LaneAvoidanceGuard.for_vehicle(fingerprint), model()
  if scenario == 'stopped_queue':
    md.velocity.x[4:] = 0.0
  if scenario == 'centered':
    md.position = line(0.0)
  for n in range(16):
    points = pair(18.0 - EGO_SPEED * n * STEP)
    if scenario == 'front_only':
      points = points[:1]
    elif scenario == 'corner_only':
      points = points[1:]
    elif scenario == 'scc_only':
      points = (point(1, 'scc', points[0].d_rel, 2.15), points[1])
    elif scenario == 'unmeasured':
      points[0].measured = False
    assert step(guard, md, points, n).strength == 0.0


def test_repeated_radar_sample_cannot_build_confirmation():
  guard, md = LaneAvoidanceGuard(), model()
  for n in range(8):
    sample_at = START_TIME if n < 4 else START_TIME + 4 * STEP
    assert step(guard, md, pair(18.0 - EGO_SPEED * STEP * n), n, radar_time=sample_at).strength == 0.0
  assert guard.result.status == 'confirming'


def test_near_track_loss_holds_then_returns_smoothly_after_passing():
  guard, md = LaneAvoidanceGuard(), model()
  assert drive(guard, md, start_distance=14.0)[-1].strength == 1.0
  results = [step(guard, md, (), n) for n in range(16, 62)]
  assert results[0].status == 'passing' and results[0].strength == 1.0
  release = [r.strength for r in results if r.status == 'releasing']
  assert len(release) >= 10 and release[0] < 1.0
  assert all(0.0 < a - b <= 0.08 for a, b in zip(release, release[1:]))
  assert results[-1].strength == 0.0


@pytest.mark.parametrize('stale,status', [(False, 'inactive'), (True, 'stale')])
def test_far_or_stale_track_loss_does_not_hold(stale, status):
  guard, md = LaneAvoidanceGuard(), model()
  assert drive(guard, md)[-1].strength == 1.0
  result = step(guard, md, (), 16, radar_time=START_TIME if stale else None)
  assert result.status == status
  assert result.strength == 0.0


@pytest.mark.parametrize('scenario,status', [
  ('driver', 'inhibited'), ('curve', 'speedOrCurve'), ('blindspot', 'traffic'), ('oncoming', 'traffic'),
])
def test_driver_sharp_curve_and_traffic_cancel_existing_exception(scenario, status):
  guard, md = LaneAvoidanceGuard(), model()
  assert drive(guard, md)[-1].strength == 1.0
  points = pair(18.0 - EGO_SPEED * 16 * STEP)
  if scenario == 'oncoming':
    points += (point(3, 'frontRadar', 16.0, -1.75, speed=-EGO_SPEED),)
  result = step(guard, md, points, 16, allowed=scenario != 'driver',
                left_occupied=scenario == 'blindspot', curvature=0.02 if scenario == 'curve' else 0.0)
  assert result.status == status
  assert result.strength == 0.0


@pytest.mark.parametrize('scenario', ['narrow', 'split', 'edge', 'weak_line', 'crossed', 'nonmonotonic', 'short'])
def test_rejects_unreliable_geometry_or_paths_outside_vehicle_envelope(scenario):
  guard, md = LaneAvoidanceGuard(), model()
  if scenario == 'narrow':
    md.laneLines[2] = line(1.05)
  elif scenario == 'split':
    md.laneLines[2] = line(np.interp(X, (0.0, 35.0, 80.0), (1.8, 2.6, 2.6)))
  elif scenario == 'edge':
    md.roadEdges[0] = line(-1.45)
  elif scenario == 'weak_line':
    md.laneLineProbs[1] = 0.65
  elif scenario == 'crossed':
    md.laneLines[1] = line(2.0)
  elif scenario == 'nonmonotonic':
    md.position.x[7] = md.position.x[6]
  elif scenario == 'short':
    md.position.x *= 0.15
  assert all(r.strength == 0.0 for r in drive(guard, md))


def test_uncertain_edge_requires_room_for_its_inward_uncertainty_margin():
  md = model()
  md.roadEdgeStds = [1.0, 0.1]
  assert drive(LaneAvoidanceGuard(), md)[-1].strength == 0.0
  md.roadEdges[0] = line(-4.0)
  assert drive(LaneAvoidanceGuard(), md)[-1].strength == 1.0


@pytest.mark.parametrize('fingerprint', ['', 'KIA_EV9', 'HYUNDAI_IONIQ_5_PE'])
def test_unrequested_vehicles_do_not_construct_avoidance(fingerprint):
  assert LaneAvoidanceGuard.for_vehicle(fingerprint) is None
