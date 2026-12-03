"""GV80(robo80) corner241 -> 순정 P6 HUD ADRV_0x1ea 4모서리 표시 연동 테스트."""
from types import SimpleNamespace

import pytest

from opendbc.can import CANPacker
from opendbc.can.parser import get_raw_value
from opendbc.car.hyundai import hyundaicanfd
from opendbc.car.hyundai.hud_corner_objects import CornerObjectHold, corner_values, select_corner_objects, smoke_test_objects
from opendbc.car.hyundai.values import CAR, HyundaiFlags


@pytest.fixture(autouse=True)
def fresh_ccnc_state():
  for name in ('_lane_line_check', '_cluster_display', '_traffic_background', '_lane_unseen', '_was_enabled',
               '_engage_popup', '_chime_shown', '_chime_until', '_gap_bars', '_gap_popup_until', '_blink_hold'):
    hyundaicanfd.create_ccnc_messages.__dict__.pop(name, None)
  hyundaicanfd._gv80_hud_corner_test_mode.__dict__.clear()
  yield


def _params(smoke=0):
  return lambda: SimpleNamespace(get_int=lambda key: smoke if key == "Gv80HudCornerTest" else 0)


class TestSelectCornerObjects:
  def test_four_quadrants_nearest(self):
    points = [
      (10.0, 3.4, -1.0),   # LF
      (20.0, 3.0, -1.0),   # LF지만 더 멂
      (12.0, -3.4, -1.0),  # RF
      (-8.0, 3.2, 1.0),    # LR
      (-6.0, -3.8, 1.0),   # RR
      (5.0, 0.5, -1.0),    # 자기 차로(|y|<1.6) -> 제외
      (5.0, 7.0, -1.0),    # 두 차로 밖 -> 제외
    ]
    selected = select_corner_objects(points)
    # 전방은 범퍼 오프셋(-2.4 m) 보정, 모든 사분면 횡위치는 옆 차로 중앙(3.4 m)으로 스냅
    assert selected["LF"] == pytest.approx((7.6, 3.4))
    assert selected["RF"] == pytest.approx((9.6, 3.4))
    assert selected["LR"] == pytest.approx((8.0, 3.4))
    assert selected["RR"] == pytest.approx((6.0, 3.4))

  def test_invalid_and_lead_dedup(self):
    points = [
      (15.0, 3.4, -100.0),  # v_rel 무효 센티넬 -> 제외
      (30.0, 3.4, -1.0),    # leadOne과 동일 객체 -> 제외
      (32.4, 3.4, -1.0),    # 차량 중심(+2.4 m) 기준 동일 앞차 -> 제외
      (40.0, 3.4, -1.0),    # LF 차순위
    ]
    selected = select_corner_objects(points, lead_one=(30.0, 3.4))
    assert selected["LF"] == pytest.approx((37.6, 3.4))

  def test_stationary_filtered_only_at_highway_speed(self):
    # 시속 36 km/h(10 m/s) 주행 시 정지 구조물 제외
    assert select_corner_objects([(10.0, 3.4, -10.0)], v_ego=10.0)["LF"] is None
    # 시속 18 km/h(5 m/s) 정체 구간에서는 옆 차로 정차 차량도 표시 유지
    assert select_corner_objects([(10.0, 3.4, -5.0)], v_ego=5.0)["LF"] is not None
    assert select_corner_objects([(10.0, 3.4, 0.0)], v_ego=0.0)["LF"] is not None

  def test_hold_debounce_ema_and_clear(self):
    hold = CornerObjectHold(hold_updates=3, enter_updates=2, ema_alpha=0.5)
    selected = {"LF": (10.0, 3.4), "RF": None, "LR": None, "RR": None}
    moved = {"LF": (14.0, 3.4), "RF": None, "LR": None, "RR": None}
    empty = {side: None for side in selected}
    # 1프레임 유령 감지는 무시 (enter_updates=2)
    assert hold.update(selected)["LF"] is None
    # 2프레임 연속 감지 시 표시 시작
    assert hold.update(selected)["LF"] == pytest.approx((10.0, 3.4))
    # 거리 이동 시 EMA 스무딩(0.5 -> 12.0)
    assert hold.update(moved)["LF"] == pytest.approx((12.0, 3.4))
    # 소실 시 3회까지 유지 후 해제
    for _ in range(3):
      assert hold.update(empty)["LF"] is not None
    assert hold.update(empty)["LF"] is None


class TestCornerValuesPacking:
  def test_clipping(self):
    values = corner_values({"LF": (300.0, 20.0), "RF": (10.0, 3.0), "LR": (40.0, 9.0), "RR": None})
    assert values["LF_DETECT"] == 1
    assert values["LF_DETECT_DISTANCE"] == pytest.approx(204.7)
    assert values["LF_DETECT_LATERAL"] == pytest.approx(12.7)
    assert values["LR_DETECT_DISTANCE"] == pytest.approx(25.5)  # 후방 8-bit 상한
    assert values["LR_DETECT_LATERAL"] == pytest.approx(6.3)    # 후방 6-bit 상한
    assert values["RR_DETECT"] == 0
    assert values["RR_DETECT_DISTANCE"] == 0.0

  def test_pack_unpack_roundtrip_and_checksum(self):
    packer = CANPacker("hyundai_canfd_generated")
    definition = packer.dbc.name_to_msg["ADRV_0x1ea"]
    objects = {"LF": (8.0, 3.2), "RF": (12.3, 3.6), "LR": (6.1, 2.8), "RR": (25.5, 6.3)}
    values = {key: 0 for key in definition.sigs}
    values.update(corner_values(objects))
    values["HDA_MODE2"] = 1
    address, data, bus = packer.make_can_msg("ADRV_0x1ea", 0, values)
    assert address == 490
    decoded = {key: get_raw_value(data, sig) * sig.factor + sig.offset for key, sig in definition.sigs.items()}
    assert decoded["CHECKSUM"] == hyundaicanfd.hkg_can_fd_checksum(address, None, bytearray(data))
    for side, (distance, lateral) in objects.items():
      assert decoded[f"{side}_DETECT"] == 1
      assert decoded[f"{side}_DETECT_DISTANCE"] == pytest.approx(distance)
      assert decoded[f"{side}_DETECT_LATERAL"] == pytest.approx(lateral)

  def test_smoke_test_objects(self):
    values = corner_values(smoke_test_objects())
    for side in ("LF", "RF", "LR", "RR"):
      assert values[f"{side}_DETECT"] == 1
      assert values[f"{side}_DETECT_DISTANCE"] == pytest.approx(8.0)
      assert values[f"{side}_DETECT_LATERAL"] == pytest.approx(3.2)


class TestCarStateHudMatching:
  def test_update_hud_corner_objects_from_parser(self):
    from opendbc.car.hyundai.carstate import CarState
    from opendbc.car.hyundai.hud_corner_objects import CornerObjectHold

    state = object.__new__(CarState)
    state.hud_corner_objects = None
    state.hud_corner_hold = CornerObjectHold(hold_updates=50)
    state._hud_corner_seen = {}
    state._hud_corner_call = 0
    state.radarState = None

    vl, ts_nanos = {}, {}
    for start_addr in (0x241, 0x279):
      for addr in range(start_addr, start_addr + 15):
        name = f"CORNER_RADAR_241_OBJECTS_{addr:x}"
        vl[name] = {"OBJECT_ID": 0, "LONG_DIST": 0.0, "LAT_DIST": 0.0, "REL_SPEED": 0.0}
        ts_nanos[name] = {"LONG_DIST": 1_000_000_000}
    vl["CORNER_RADAR_241_OBJECTS_241"] = {"OBJECT_ID": 5, "LONG_DIST": 14.0, "LAT_DIST": 3.4, "REL_SPEED": -1.0}
    vl["CORNER_RADAR_241_OBJECTS_27a"] = {"OBJECT_ID": 7, "LONG_DIST": -11.0, "LAT_DIST": -3.0, "REL_SPEED": -2.0}
    parser = SimpleNamespace(vl=vl, ts_nanos=ts_nanos)
    ret = SimpleNamespace(vEgo=0.0)

    state._update_hud_corner_objects(parser, ret)
    assert state.hud_corner_objects["LF"] == pytest.approx((11.6, 3.4))
    assert state.hud_corner_objects["RR"] == pytest.approx((11.0, 3.4))
    assert state.hud_corner_objects["RF"] is None
    assert state.hud_corner_objects["LR"] is None


def _decode_1ea(packer, data):
  definition = packer.dbc.name_to_msg["ADRV_0x1ea"]
  return {key: get_raw_value(data, sig) * sig.factor + sig.offset for key, sig in definition.sigs.items()}


def _adrv_1ea(car, frame=0, flags=0):
  packer = CANPacker("hyundai_canfd_generated")
  cp = SimpleNamespace(flags=flags, carFingerprint=car)
  can = SimpleNamespace(ECAN=0, CAM=2)
  messages = hyundaicanfd.create_adrv_messages(cp, packer, can, frame)
  return packer, [m for m in messages if m[0] == 490], messages


class TestAdrvDoesNotFillGv80:
  def test_gv80_real_flags_adrv_sends_no_1ea(self, monkeypatch):
    # 실차 GV80 carParams는 CAMERA_SCC가 켜져 있어 adrv 경로는 0x1EA를
    # 아예 보내지 않는다. 송출은 ccnc 블록 단독 (TestCcncSendsGv80_1ea).
    monkeypatch.setattr(hyundaicanfd, "Params", _params(smoke=1))
    _, adrv, _ = _adrv_1ea(CAR.GENESIS_GV80, flags=HyundaiFlags.CAMERA_SCC.value)
    assert adrv == []

  def test_gv80_adrv_never_fills_corners(self, monkeypatch):
    monkeypatch.setattr(hyundaicanfd, "Params", _params(smoke=1))
    packer, adrv, _ = _adrv_1ea(CAR.GENESIS_GV80)
    assert len(adrv) == 1  # CAMERA_SCC 없는 설정에서는 종전 빈 프레임만 유지
    decoded = _decode_1ea(packer, adrv[0][1])
    assert decoded["LF_DETECT"] == 0


def _gv80_state(packer, hud_objects, gear_shifter="drive", standstill=False):
  definition = packer.dbc.name_to_msg["ADRV_0x1ea"]
  source = {key: 0 for key in definition.sigs}
  return SimpleNamespace(
    out=SimpleNamespace(brakeHoldActive=False, parkingBrake=False, steeringAngleDeg=0.0,
                        leftBlinker=False, rightBlinker=False, cruiseCancelState=False,
                        gearShifter=gear_shifter, standstill=standstill),
    modelV2=None, lfahda_cluster=None, cruise_buttons_msg=None, adrv_0x161=None, adrv_0x200=None,
    adrv_0x1ea=source, ccnc_0x162=None, radarState=None, hud_corner_objects=hud_objects,
  )


class TestCcncSendsGv80_1ea:
  def test_gv80_ccnc_sends_filled_1ea_once(self, monkeypatch):
    # 실차 확인(2026-12-02): GV80 carParams에는 CAMERA_SCC·RADAR_SCC가 둘 다
    # 켜져 있어 create_adrv_messages는 빈 리스트를 돌려준다. 0x1EA 송출은
    # ccnc 블록이 담당하며, GV80 모서리값이 채워져 1회만 나간다.
    monkeypatch.setattr(hyundaicanfd, "Params", _params(smoke=0))
    packer = CANPacker("hyundai_canfd_generated")
    state = _gv80_state(packer, {"LF": (8.0, 3.2), "RF": None, "LR": None, "RR": None})
    cp = SimpleNamespace(flags=HyundaiFlags.CAMERA_SCC.value, carFingerprint=CAR.GENESIS_GV80)
    can = SimpleNamespace(ECAN=0, CAM=2)
    control = SimpleNamespace(latActive=True, enabled=True)
    hud = SimpleNamespace(leadDistance=0.0, leadRadar=0, leadRelSpeed=0.0)

    messages = hyundaicanfd.create_ccnc_messages(cp, packer, can, 5, control, state, hud,
                                                 0, False, False, 0, False, 0, 0)
    one_ea = [m for m in messages if m[0] == 490]
    assert len(one_ea) == 1
    decoded = _decode_1ea(packer, one_ea[0][1])
    assert decoded["LF_DETECT"] == 1 and decoded["LF_DETECT_DISTANCE"] == pytest.approx(8.0)
    assert decoded["LF_DETECT_LATERAL"] == pytest.approx(3.2)
    assert decoded["RF_DETECT"] == 0  # 매칭 없는 모서리는 순정값(0) 유지

  def test_gv80_ccnc_smoke_test_requires_park_and_standstill(self, monkeypatch):
    monkeypatch.setattr(hyundaicanfd, "Params", _params(smoke=1))
    packer = CANPacker("hyundai_canfd_generated")
    cp = SimpleNamespace(flags=HyundaiFlags.CAMERA_SCC.value, carFingerprint=CAR.GENESIS_GV80)
    can = SimpleNamespace(ECAN=0, CAM=2)
    control = SimpleNamespace(latActive=True, enabled=True)
    hud = SimpleNamespace(leadDistance=0.0, leadRadar=0, leadRelSpeed=0.0)

    # 주행 중(D단)에는 스모크 테스트가 절대 동작하지 않는다
    driving_state = _gv80_state(packer, None, gear_shifter="drive", standstill=False)
    messages = hyundaicanfd.create_ccnc_messages(cp, packer, can, 5, control, driving_state, hud,
                                                 0, False, False, 0, False, 0, 0)
    decoded = _decode_1ea(packer, [m for m in messages if m[0] == 490][0][1])
    assert decoded["LF_DETECT"] == 0 and decoded["HDA_MODE2"] == 0

    # P단 + 정차 상태에서는 4모서리 고정 객체가 송출된다
    parked_state = _gv80_state(packer, None, gear_shifter="park", standstill=True)
    messages = hyundaicanfd.create_ccnc_messages(cp, packer, can, 10, control, parked_state, hud,
                                                 0, False, False, 0, False, 0, 0)
    decoded = _decode_1ea(packer, [m for m in messages if m[0] == 490][0][1])
    for side in ("LF", "RF", "LR", "RR"):
      assert decoded[f"{side}_DETECT"] == 1
      assert decoded[f"{side}_DETECT_DISTANCE"] == pytest.approx(8.0)
      assert decoded[f"{side}_DETECT_LATERAL"] == pytest.approx(3.2)
    assert decoded["HDA_MODE2"] == 0

  def test_gv80_ccnc_smoke_test_hda_mode2_variants_and_caching(self, monkeypatch):
    calls = {"n": 0}
    mode = {"v": 2}
    def fake_params():
      def get_int(key):
        if key == "Gv80HudCornerTest":
          calls["n"] += 1
          return mode["v"]
        return 0
      return SimpleNamespace(get_int=get_int)

    monkeypatch.setattr(hyundaicanfd, "Params", fake_params)
    packer = CANPacker("hyundai_canfd_generated")
    parked_state = _gv80_state(packer, None, gear_shifter="park", standstill=True)
    cp = SimpleNamespace(flags=HyundaiFlags.CAMERA_SCC.value, carFingerprint=CAR.GENESIS_GV80)
    can = SimpleNamespace(ECAN=0, CAM=2)
    control = SimpleNamespace(latActive=True, enabled=True)
    hud = SimpleNamespace(leadDistance=0.0, leadRadar=0, leadRelSpeed=0.0)

    # mode=2 -> HDA_MODE2=1, 100프레임 이내 재호출은 캐시 사용
    messages = hyundaicanfd.create_ccnc_messages(cp, packer, can, 5, control, parked_state, hud,
                                                 0, False, False, 0, False, 0, 0)
    decoded = _decode_1ea(packer, [m for m in messages if m[0] == 490][0][1])
    assert decoded["HDA_MODE2"] == 1
    hyundaicanfd.create_ccnc_messages(cp, packer, can, 50, control, parked_state, hud,
                                      0, False, False, 0, False, 0, 0)
    assert calls["n"] == 1

    # 100프레임 경과 후 mode=3 -> HDA_MODE2=2 반영
    mode["v"] = 3
    messages = hyundaicanfd.create_ccnc_messages(cp, packer, can, 105, control, parked_state, hud,
                                                 0, False, False, 0, False, 0, 0)
    decoded = _decode_1ea(packer, [m for m in messages if m[0] == 490][0][1])
    assert decoded["HDA_MODE2"] == 2
    assert calls["n"] == 2

  def test_non_gv80_ccnc_still_sends_1ea(self, monkeypatch):
    monkeypatch.setattr(hyundaicanfd, "Params", _params(smoke=0))
    packer = CANPacker("hyundai_canfd_generated")
    state = _gv80_state(packer, None)
    cp = SimpleNamespace(flags=HyundaiFlags.CAMERA_SCC.value, carFingerprint=CAR.HYUNDAI_SONATA)
    can = SimpleNamespace(ECAN=0, CAM=2)
    control = SimpleNamespace(latActive=True, enabled=True)
    hud = SimpleNamespace(leadDistance=0.0, leadRadar=0, leadRelSpeed=0.0)

    messages = hyundaicanfd.create_ccnc_messages(cp, packer, can, 5, control, state, hud,
                                                 0, False, False, 0, False, 0, 0)
    assert len([m for m in messages if m[0] == 490]) == 1
