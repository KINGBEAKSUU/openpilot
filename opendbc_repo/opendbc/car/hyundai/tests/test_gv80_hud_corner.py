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
    assert selected["LF"] == pytest.approx((10.0, 3.4))
    assert selected["RF"] == pytest.approx((12.0, 3.4))
    assert selected["LR"] == pytest.approx((8.0, 3.2))
    assert selected["RR"] == pytest.approx((6.0, 3.8))

  def test_invalid_and_lead_dedup(self):
    points = [
      (15.0, 3.4, -100.0),  # v_rel 무효 센티넬 -> 제외
      (30.0, 3.4, -1.0),    # leadOne과 동일 객체 -> 제외
      (40.0, 3.4, -1.0),    # LF 차순위
    ]
    selected = select_corner_objects(points, lead_one=(30.0, 3.4))
    assert selected["LF"] == pytest.approx((40.0, 3.4))

  def test_stationary_filtered_only_when_ego_moving(self):
    points = [(10.0, 3.4, -10.0)]  # 자차 10 m/s 주행 시 정지 물체
    assert select_corner_objects(points, v_ego=10.0)["LF"] is None
    assert select_corner_objects(points, v_ego=0.0)["LF"] is not None  # 정차 시에는 표시

  def test_hold_keeps_then_clears(self):
    hold = CornerObjectHold(hold_updates=3)
    selected = {"LF": (10.0, 3.4), "RF": None, "LR": None, "RR": None}
    empty = {side: None for side in selected}
    assert hold.update(selected)["LF"] is not None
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


def _encode_corner241_slot(object_id, long_dist_m, lat_dist_m, rel_speed_mps, obj_len_m=4.4):
  # TestCornerRadar241.encode_slot과 동일한 24바이트 슬롯 레이아웃
  word = 0
  word |= (object_id & 0x7f) << 24
  word |= (int(round(obj_len_m / 0.1)) & 0x7f) << 41
  word |= (int(round(long_dist_m / 0.1)) & 0x7ff) << 64
  word |= (int(round(lat_dist_m / 0.05)) & 0xfff) << 75
  word |= (int(round(rel_speed_mps / 0.1)) & 0x7ff) << 87
  return word.to_bytes(24, "little")


class TestRadarHudCandidates:
  def test_rear_objects_go_to_hud_candidates_not_control_points(self, monkeypatch):
    from opendbc.car import Bus, structs
    from opendbc.car.hyundai import radar_interface as radar_interface_module
    from opendbc.car.hyundai.radar_interface import RadarInterface
    from opendbc.car.hyundai.values import DBC, HyundaiExtFlags

    class FakeParams:
      def get_int(self, key):
        return 1 if key == "EnableCornerRadar" else 0

    monkeypatch.setattr(radar_interface_module, "Params", FakeParams)
    monkeypatch.setattr(hyundaicanfd, "Params", FakeParams)
    cp = structs.CarParams()
    cp.carFingerprint = next(car for car, dbc in DBC.items() if "hyundai_canfd" in dbc[Bus.pt])
    cp.flags = HyundaiFlags.CANFD.value
    cp.extFlags = HyundaiExtFlags.CORNER_RADAR_OBJECTS_241.value
    cp.radarUnavailable = True
    cp.safetyConfigs = [structs.CarParams.SafetyConfig()]
    ri = RadarInterface(cp)
    assert ri.rcp_corner_objects_241 is not None

    empty = _encode_corner241_slot(0, -0.1, 0.0, 0.0, 0.0)
    frames = []
    for addr in (*range(0x241, 0x250), *range(0x279, 0x288)):
      if addr == 0x242:
        dat = _encode_corner241_slot(9, -17.8, 3.4, -7.0)   # LR 후방 차량
      elif addr == 0x279:
        dat = _encode_corner241_slot(8, -9.0, -3.1, -5.0)   # RR 후방 차량
      elif addr == 0x243:
        dat = _encode_corner241_slot(15, 12.0, 3.3, 1.2)    # LF 전방 차량
      else:
        dat = empty
      frames.append((addr, dat, 1))

    ri.rcp_corner_objects_241.update([0, frames])
    ri._update_corner_objects_241({addr for addr, _, _ in frames})

    # 제어용 포인트에는 후방 객체가 없다 (전방 1대만)
    measured = [p for p in ri.pts.values() if p.measured]
    assert len(measured) == 1
    assert measured[0].dRel > 0
    # HUD 전용 후보에는 후방 2대 + 전방 1대가 중심 기준 좌표로 전달된다
    hud = sorted(ri.hud_corner241_candidates)
    assert len(hud) == 3
    assert any(x == pytest.approx(-17.8) and y == pytest.approx(3.4) for x, y, _ in hud)
    assert any(x == pytest.approx(-9.0) and y == pytest.approx(-3.1) for x, y, _ in hud)
    # 매칭까지 연결하면 4모서리 중 LF/LR/RR이 채워진다
    selected = select_corner_objects(ri.hud_corner241_candidates)
    assert selected["LF"] is not None and selected["LR"] is not None and selected["RR"] is not None
    assert selected["RF"] is None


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
    assert state.hud_corner_objects["LF"] == pytest.approx((14.0, 3.4))
    assert state.hud_corner_objects["RR"] == pytest.approx((11.0, 3.0))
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


def _gv80_state(packer, hud_objects):
  definition = packer.dbc.name_to_msg["ADRV_0x1ea"]
  source = {key: 0 for key in definition.sigs}
  return SimpleNamespace(
    out=SimpleNamespace(brakeHoldActive=False, parkingBrake=False, steeringAngleDeg=0.0,
                        leftBlinker=False, rightBlinker=False, cruiseCancelState=False),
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

  def test_gv80_ccnc_smoke_test_overrides(self, monkeypatch):
    monkeypatch.setattr(hyundaicanfd, "Params", _params(smoke=1))
    packer = CANPacker("hyundai_canfd_generated")
    state = _gv80_state(packer, None)
    cp = SimpleNamespace(flags=HyundaiFlags.CAMERA_SCC.value, carFingerprint=CAR.GENESIS_GV80)
    can = SimpleNamespace(ECAN=0, CAM=2)
    control = SimpleNamespace(latActive=True, enabled=True)
    hud = SimpleNamespace(leadDistance=0.0, leadRadar=0, leadRelSpeed=0.0)

    messages = hyundaicanfd.create_ccnc_messages(cp, packer, can, 5, control, state, hud,
                                                 0, False, False, 0, False, 0, 0)
    one_ea = [m for m in messages if m[0] == 490]
    assert len(one_ea) == 1
    decoded = _decode_1ea(packer, one_ea[0][1])
    for side in ("LF", "RF", "LR", "RR"):
      assert decoded[f"{side}_DETECT"] == 1
      assert decoded[f"{side}_DETECT_DISTANCE"] == pytest.approx(8.0)
      assert decoded[f"{side}_DETECT_LATERAL"] == pytest.approx(3.2)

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
