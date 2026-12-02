from types import SimpleNamespace
import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper


def make_car_state(left_blinker=False):
  return SimpleNamespace(
    canValid=True,
    cruiseState=SimpleNamespace(enabled=False),
    leftBlinker=left_blinker,
    rightBlinker=False,
    rightBlindspot=False,
    vEgo=20.0,
    aEgo=0.0,
    trailerConnected=False,
    steeringTorque=0.0,
    steeringPressed=False,
  )


class TestDesireHelperDriverIntent:
  def setup_method(self):
    self.helper = DesireHelper()
    self.helper._update_params_periodic = lambda: None
    self.helper._process_sides = lambda car, model, radar: None
    self.helper._check_desire_state = lambda model, car, maneuver: None
    self.helper.laneChangeNeedTorque = 0
    self.helper.laneChangeBsd = 0
    self.helper.laneLineCheck = 0

    side = self.helper.left
    side.lane_available = True
    side.edge_available = False
    side.dist_to_edge_far = 2.0
    side.lane_change_available_geom = True
    side.lane_change_available = True
    side.side_object_detected = False
    side.bsd_hold_counter = 0
    side.lane_line_info_mod = 0
    side.lane_line_info_edge_detect = False
    side.lane_change_available_released = False
    side.lane_available_trigger = False
    side.lane_appeared = False
    side.lane_exist_count.counter = 10

    self.carrot_man = SimpleNamespace(
      atcType="fork left",
      carrotCmdIndex=0,
      carrotCmd="",
      carrotArg="",
    )

  def update(self, left_blinker=False, lateral_active=True):
    self.helper.update(
      make_car_state(left_blinker),
      SimpleNamespace(),
      lateral_active,
      0.1,
      self.carrot_man,
      SimpleNamespace(),
    )

  def test_driver_blinker_rearms_lane_change_while_atc_desire_is_already_active(self):
    # The first ATC frame is intentionally ignored when its type changes.
    self.update()

    # ATC keeps the combined desire high while lateral control leaves the FSM off.
    self.update(lateral_active=False)
    assert self.helper.prev_desire_enabled
    assert self.helper.lane_change_state == log.LaneChangeState.off

    # A new physical blinker request must be treated as fresh driver intent even
    # though the combined ATC/driver desire has no rising edge.
    self.update(left_blinker=True)
    assert self.helper.lane_change_state == log.LaneChangeState.preLaneChange

    self.update(left_blinker=True)
    assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting

  def test_atc_desire_alone_does_not_rearm_lane_change(self):
    self.update()
    self.update(lateral_active=False)

    self.update()

    assert self.helper.lane_change_state == log.LaneChangeState.off

  @pytest.mark.parametrize('block', ['inactive', 'can', 'speed', 'trailer'])
  def test_bluetooth_lane_request_rejected_by_existing_gates(self, block):
    state = make_car_state()
    state.canValid = block != 'can'
    state.vEgo = 0 if block == 'speed' else 20
    state.trailerConnected = block == 'trailer'
    self.carrot_man.atcType = ''
    seen = []
    self.helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: seen.append(allowed))
    self.helper.update(state, SimpleNamespace(), block != 'inactive', .1, self.carrot_man, SimpleNamespace())
    assert seen == [False]
    assert self.helper.lane_change_state == log.LaneChangeState.off

  def test_bluetooth_lane_request_does_not_skip_blindspot(self):
    self.carrot_man.atcType = ''
    self.helper.laneChangeBsd = 1
    self.helper.left.bsd_hold_counter = 10
    self.helper.left.lane_change_available = False
    self.helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: 'laneLeft' if allowed else None)
    self.update()
    self.update()
    assert self.helper.lane_change_state != log.LaneChangeState.laneChangeStarting

  def test_vehicle_navi_junction_assist_blocks_auto_overtake_not_manual_blinker(self):
    self.helper.vehicleNaviJunctionAssist = True
    self.helper.autoOvertakeEnabled = True
    state = make_car_state(left_blinker=False)
    state.cruiseState = SimpleNamespace(enabled=True, speed=25.0)
    state.vEgo = 25.0
    carrot_man = SimpleNamespace(
      atcType="straight",
      carrotCmdIndex=0,
      carrotCmd="",
      carrotArg="",
      vehicleNaviJunctionType=1,
      vehicleNaviJunctionDistance=320,
    )
    assert self.helper._vehicle_navi_junction_overtake_blocked(state, carrot_man)
    state.vehicleNaviFrwInfo = 2
    carrot_man.vehicleNaviJunctionType = 0
    assert self.helper._vehicle_navi_junction_overtake_blocked(state, carrot_man)

    self.helper.auto_overtake_slow_timer = 12.0
    self.helper._update_auto_overtake(
      state, lateral_active=True, below_lane_change_speed=False,
      trailer_maneuver_blocked=False, carrotMan=carrot_man, radarState=SimpleNamespace(),
      driver_enabled=False, stalk_press=0, remote=False,
    )
    assert self.helper.auto_overtake_slow_timer == 0.0

    # Manual blinker lane change remains completely unblocked inside junction zones.
    self.update(left_blinker=True)
    self.update(left_blinker=True)
    assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting


class TestAtcPreLaneMove:
  def setup_method(self):
    self.helper = DesireHelper()
    self.helper._update_params_periodic = lambda: None
    self.helper._process_sides = lambda car, model, radar: None
    self.helper._check_desire_state = lambda model, car, maneuver: None
    self.helper.laneChangeNeedTorque = 0
    self.helper.laneChangeBsd = 0
    self.helper.laneLineCheck = 0
    self.helper.laneChangeDelay = 0.0
    self.helper.atcPreLaneChange = True
    for side in (self.helper.left, self.helper.right):
      side.lane_available = True
      side.edge_available = False
      side.dist_to_edge_far = 2.0
      side.lane_change_available_geom = True
      side.lane_change_available = True
      side.side_object_detected = False
      side.bsd_hold_counter = 0
      side.lane_line_info_mod = 0
      side.lane_line_info_edge_detect = False
      side.lane_change_available_released = False
      side.lane_available_trigger = False   # no newly appearing exit lane: an existing lane to move into
      side.lane_appeared = False
      side.lane_exist_count.counter = 10    # a lane exists on that side -> not the last lane

  def run(self, atc_type, dist, *, highway=True, frames=3, stock_atc=False):
    car = make_car_state()
    car.vehicleNaviControlledAccessRoad = highway
    carrot_man = SimpleNamespace(atcType=atc_type, xDistToTurn=dist, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    carrot_man.vehicleNaviAtcActive = stock_atc
    for _ in range(frames):
      self.helper.update(car, SimpleNamespace(), True, 0.1, carrot_man, SimpleNamespace())
    return self.helper.lane_change_state, self.helper.lane_change_direction

  @pytest.mark.parametrize('atc_type,direction', [
    ('fork right prepare', log.LaneChangeDirection.right),   # 1.5 km before the exit, still in a middle lane
    ('fork left prepare', log.LaneChangeDirection.left),     # left forks move automatically too
    ('fork right', log.LaneChangeDirection.right),
    ('fork left', log.LaneChangeDirection.left),
  ])
  def test_moves_toward_fork_within_2km_on_freeway(self, atc_type, direction):
    state, lc_dir = self.run(atc_type, 1500)
    assert state == log.LaneChangeState.laneChangeStarting and lc_dir == direction

  @pytest.mark.parametrize('stock,separate,shared,stock_pre_move,expected', [
    (False, True, True, False, True),
    (False, True, False, True, False),
    (True, False, True, False, True),
    (True, False, False, True, False),
    (True, True, True, False, False),
    (True, True, False, True, True),
  ])
  def test_pre_lane_move_uses_settings_for_active_navigation(self, stock, separate, shared, stock_pre_move, expected):
    self.helper.atcPreLaneChange = shared
    self.helper.vehicleNaviAtcSeparateSettings = separate
    self.helper.vehicleNaviAtcPreLaneChange = stock_pre_move
    state, _ = self.run('fork left prepare', 1500, stock_atc=stock)
    assert (state == log.LaneChangeState.laneChangeStarting) == expected

  @pytest.mark.parametrize('kwargs', [
    {'atc_type': 'fork right prepare', 'dist': 2500},                    # beyond 2 km
    {'atc_type': 'fork right prepare', 'dist': 1500, 'highway': False},  # city road
  ])
  def test_no_pre_lane_move_outside_window(self, kwargs):
    state, _ = self.run(**kwargs)
    assert state == log.LaneChangeState.off

  def test_stops_in_last_lane_and_respects_blindspot(self):
    self.helper.right.lane_exist_count.counter = 0
    self.helper.right.lane_change_available_geom = False
    self.helper.right.lane_change_available = False
    assert self.run('fork right prepare', 1500)[0] == log.LaneChangeState.off   # already in the last lane
    self.setup_method()
    self.helper.right.bsd_hold_counter = 10
    self.helper.right.lane_change_available = False
    assert self.run('fork right prepare', 1500)[0] != log.LaneChangeState.laneChangeStarting

  def test_disabled_setting_keeps_previous_behavior(self):
    self.helper.atcPreLaneChange = False
    assert self.run('fork right prepare', 1500)[0] == log.LaneChangeState.off
    assert self.run('fork left', 150)[0] != log.LaneChangeState.laneChangeStarting   # left stays manual-only


  def test_city_left_atc_lane_change_is_automatic(self):
    # Left-turn pocket appearing on a city road: same automatic gate as a right one, no driver blinker needed.
    self.helper.left.lane_exist_count.counter = 0
    self.helper.left.lane_change_available_geom = False
    self.helper.left.lane_appeared = True
    self.helper.left.edge_available = True
    car = make_car_state()
    car.vehicleNaviControlledAccessRoad = False
    carrot_man = SimpleNamespace(atcType="atc left", xDistToTurn=120, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    for _ in range(2):
      self.helper.update(car, SimpleNamespace(), True, 0.1, carrot_man, SimpleNamespace())
    assert self.helper.lane_change_state == log.LaneChangeState.preLaneChange
    self.helper.left.lane_change_available_geom = True
    self.helper.left.lane_change_available = True
    self.helper.update(car, SimpleNamespace(), True, 0.1, carrot_man, SimpleNamespace())
    assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting
    assert self.helper.lane_change_direction == log.LaneChangeDirection.left


class TestAutoOvertakeAndReturn:
  def setup_method(self):
    self.helper = DesireHelper()
    self.helper._update_params_periodic = lambda: None
    self.helper._process_sides = lambda car, model, radar: None
    self.helper._check_desire_state = lambda model, car, maneuver: None
    self.helper.autoOvertakeEnabled = True
    self.helper.autoOvertakeReturnEnabled = True
    self.helper.laneChangeNeedTorque = 0
    self.helper.laneChangeBsd = 0
    self.helper.laneLineCheck = 0
    self.helper.laneChangeDelay = 0.8  # > old 0.2 s pulse bug
    for side in (self.helper.left, self.helper.right):
      side.lane_available = True
      side.edge_available = False
      side.lane_change_available_geom = True
      side.lane_change_available = True
      side.side_object_detected = False
      side.bsd_hold_counter = 0
      side.lane_line_info_mod = 0
      side.lane_line_info_edge_detect = False
      side.lane_change_available_released = False

  def _car(self, v_kph=82.0, v_cruise_kph=110.0, *, left_blinker=False):
    car = make_car_state(left_blinker=left_blinker)
    car.vEgo = v_kph / 3.6
    car.vCruise = v_cruise_kph
    car.cruiseState = SimpleNamespace(enabled=True, speed=v_cruise_kph / 3.6)
    return car

  def _radar(self, has_lead=True):
    return SimpleNamespace(leadOne=SimpleNamespace(status=has_lead, dRel=18.0))

  def test_distant_highway_fork_prepare_allows_overtake_and_return(self):
    # Real 000003ac seg 10/12 bug: highway navigation holds atcType='fork right prepare' 10-50 km ahead.
    far_cm = SimpleNamespace(atcType="fork right prepare", xDistToTurn=14000.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    near_cm = SimpleNamespace(atcType="fork right prepare", xDistToTurn=1500.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    active_cm = SimpleNamespace(atcType="fork right", xDistToTurn=250.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    assert not DesireHelper._atc_blocks_auto_overtake(far_cm)
    assert DesireHelper._atc_blocks_auto_overtake(near_cm)
    assert DesireHelper._atc_blocks_auto_overtake(active_cm)

    # 1. Trigger left overtake while cruising under distant 'fork right prepare' (even with LaneChangeDelay=0.8 s).
    car = self._car(82.0, 110.0)
    radar = self._radar(True)
    self.helper.auto_overtake_slow_timer = 14.95
    for _ in range(25):  # 1.25 s > 0.8 s LaneChangeDelay
      self.helper.update(car, SimpleNamespace(), True, 0.1, far_cm, radar)
      if self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting:
        break
    assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting
    assert self.helper.lane_change_direction == log.LaneChangeDirection.left
    assert self.helper.auto_overtake_in_progress

    # 2. Same-side kicked left blinker echo during laneChangeStarting/Finishing must NOT cancel return scheduling.
    kicked_car = self._car(88.0, 110.0, left_blinker=True)
    self.helper.update(kicked_car, SimpleNamespace(), True, 0.1, far_cm, radar)
    assert self.helper.auto_overtake_in_progress

    # 3. Complete overtake -> arms auto_overtake_return_pending.
    self.helper.lane_change_state = log.LaneChangeState.laneChangeFinishing
    self.helper.lane_change_ll_prob = 0.995
    self.helper.update(self._car(92.0, 110.0), SimpleNamespace(), True, 0.0, far_cm, self._radar(False))
    assert self.helper.lane_change_state == log.LaneChangeState.off
    assert not self.helper.auto_overtake_in_progress
    assert self.helper.auto_overtake_return_pending

    # 4. Wait 5 s with right lane clear -> return lane change starts even with LaneChangeDelay=0.8 s.
    fast_car = self._car(105.0, 110.0)
    no_lead = self._radar(False)
    for _ in range(130):  # 6.5 s total (5 s wait + 0.8 s delay)
      self.helper.update(fast_car, SimpleNamespace(), True, 0.1, far_cm, no_lead)
      if self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting:
        break
    assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting
    assert self.helper.lane_change_direction == log.LaneChangeDirection.right
    assert self.helper.auto_overtake_return_in_progress

  def test_aborted_return_in_pre_lane_change_retries_automatically(self):
    far_cm = SimpleNamespace(atcType="fork right prepare", xDistToTurn=14000.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    car = self._car(105.0, 110.0)
    no_lead = self._radar(False)
    self.helper.laneChangeDelay = 0.0
    self.helper.auto_overtake_return_pending = True
    self.helper.auto_overtake_return_wait_timer = 5.0
    self.helper.auto_overtake_return_clear_timer = 3.0
    # Right side transiently blocks right as preLaneChange enters.
    self.helper.update(car, SimpleNamespace(), True, 0.1, far_cm, no_lead)
    assert self.helper.auto_overtake_return_in_progress
    self.helper.right.lane_change_available = False
    self.helper.right.lane_change_available_geom = False
    for _ in range(15):
      self.helper.update(car, SimpleNamespace(), True, 0.1, far_cm, no_lead)
    assert self.helper.lane_change_state == log.LaneChangeState.off
    assert not self.helper.auto_overtake_return_in_progress
    assert self.helper.auto_overtake_return_pending  # preserved for retry once clear
