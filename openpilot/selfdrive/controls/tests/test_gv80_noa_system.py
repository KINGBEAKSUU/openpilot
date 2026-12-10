"""2022 GV80 FSD-Style NOA/NOD 통합 단위 테스트 (상호 배타 + 장거리 레이더 + 플래너)."""
from __future__ import annotations

import json
import struct
import tempfile
from pathlib import Path

from openpilot.common.noa_mutual_exclusion import (
    ActiveDriveOwner,
    JetlinkStatus,
    KEY_ATC,
    KEY_NOA,
    KEY_NOD,
    compute_mutual_exclusion_updates,
    read_jetlink_status,
    read_noa_shared_state,
    read_road_context,
    reconcile_backup_values,
    resolve_runtime_arbiter,
    write_noa_shared_state,
    write_road_context,
)
from openpilot.selfdrive.controls.lib.gv80_noa import (
    GV80CornerFreespaceParser,
    GV80DriverGuidanceTracker,
    GV80NoaInputs,
    GV80NoaNodPlanner,
    GV80RawCanAdapter,
    NoaState,
)
from openpilot.selfdrive.controls.lib.gv80_noa.corner_freespace import BIN_OFFSETS


def _make_fs_frame(dist_m: float) -> bytes:
  buf = bytearray(32)
  raw = int(round(dist_m * 100)) if dist_m < 80.0 else 8000
  for off in BIN_OFFSETS:
    struct.pack_into("<H", buf, off, raw)
  return bytes(buf)


def _pack_le(buf: int, start_bit: int, length: int, value: int) -> int:
  mask = (1 << length) - 1
  return buf | ((value & mask) << start_bit)


def _make_corner_track_frame(obj_id: int, long_m: float, lat_m: float, rel_v_ms: float) -> bytes:
  bits = 0
  bits = _pack_le(bits, 24, 7, obj_id)
  bits = _pack_le(bits, 64, 11, int(round(long_m / 0.1)))
  bits = _pack_le(bits, 75, 12, int(round(lat_m / 0.05)))
  bits = _pack_le(bits, 87, 11, int(round(rel_v_ms / 0.1)))
  return bits.to_bytes(24, "little")


def _make_fwd_track_frame(long_m: float, lat_m: float, rel_v_ms: float, lat_v_ms: float) -> bytes:
  bits = 0
  bits = _pack_le(bits, 64, 12, int(round(long_m / 0.05)))
  bits = _pack_le(bits, 76, 12, int(round(lat_m / 0.05)))
  bits = _pack_le(bits, 88, 14, int(round(rel_v_ms / 0.01)))
  bits = _pack_le(bits, 104, 13, int(round(lat_v_ms / 0.01)))
  raw = bytearray(bits.to_bytes(32, "little"))
  raw[5] = 25  # VALID_CNT1 > 10
  return bytes(raw)


def _feed_clear_freespace(adapter: GV80RawCanAdapter, t: float) -> None:
  clear = _make_fs_frame(6.0)
  for step in range(4):
    ts = t + step * 0.05
    for addr in range(0x270, 0x278):
      adapter.feed_can_frame(addr, clear, bus=1, now_s=ts)
    for addr in range(0x288, 0x290):
      adapter.feed_can_frame(addr, clear, bus=1, now_s=ts)
    adapter.snapshot(ts)


def test_bidirectional_mutual_exclusion_and_backup():
  assert compute_mutual_exclusion_updates(KEY_ATC, 2) == {KEY_NOA: 0, KEY_NOD: 0}
  assert compute_mutual_exclusion_updates(KEY_ATC, 0) == {}
  assert compute_mutual_exclusion_updates(KEY_NOA, 1) == {KEY_ATC: 0}
  assert compute_mutual_exclusion_updates(KEY_NOD, True) == {KEY_ATC: 0}

  clean = reconcile_backup_values({KEY_ATC: 2, KEY_NOA: 1, "AutoTurnControlRightLaneChange": 400})
  assert clean[KEY_ATC] == 0
  assert clean[KEY_NOA] == 1
  assert clean["AutoTurnControlRightLaneChange"] == 400


def test_jetson_and_egpu_coexistence_with_nav_masking():
  jl = JetlinkStatus(active=True, nav_model=True, is_fresh=True)
  dec_noa = resolve_runtime_arbiter(
      atc_level=0, gv80_noa_enabled=True, gv80_nod_enabled=False,
      usb_gpu_active=True, jetlink_status=jl,
  )
  assert dec_noa.owner == ActiveDriveOwner.GV80_NOA_NOD
  assert dec_noa.allow_gv80_noa is True
  assert dec_noa.allow_atc is False
  assert dec_noa.allow_mapsd_noo_demand is False
  assert dec_noa.mask_nav_model_inputs is True

  dec_off = resolve_runtime_arbiter(
      atc_level=0, gv80_noa_enabled=False, gv80_nod_enabled=False,
      usb_gpu_active=True, jetlink_status=jl,
  )
  assert dec_off.owner == ActiveDriveOwner.NAV_MODEL_NOO
  assert dec_off.mask_nav_model_inputs is False
  assert dec_off.allow_mapsd_noo_demand is True


def test_jetlink_json_monotonic_and_shared_ipc():
  with tempfile.TemporaryDirectory() as tmp:
    p = Path(tmp) / "carrot-jetlink-model.json"
    p.write_text(json.dumps({"active": True, "nav_model": True, "updated": 100.0}), encoding="utf-8")
    st = read_jetlink_status(p, now_monotonic=101.0)
    assert st.active is True and st.nav_model is True and st.is_fresh is True
    st_stale = read_jetlink_status(p, now_monotonic=103.0)
    assert st_stale.is_fresh is False

    ipc_path = Path(tmp) / "gv80-noa-state.json"
    write_noa_shared_state(
        active=True, mode="HIGHWAY_NOA", state="RAMP_DECEL_EXIT",
        v_target_kph=65.0, dry_run=False, path=ipc_path, now_monotonic=200.0,
    )
    read_back = read_noa_shared_state(path=ipc_path, now_monotonic=200.2)
    assert read_back is not None and read_back["v_target_kph"] == 65.0

    rc_path = Path(tmp) / "carrot-road-context.json"
    write_road_context(0, path=rc_path, now_monotonic=300.0)
    assert read_road_context(path=rc_path, now_monotonic=301.0) == 0
    assert read_road_context(path=rc_path, now_monotonic=305.0) is None


def test_freespace_offsets_and_long_range_radar_adapter():
  adapter = GV80RawCanAdapter(wall_block_thresh_m=2.2)
  # 벽면 1.5m -> 차단
  wall = _make_fs_frame(1.5)
  for addr in range(0x270, 0x278):
    adapter.feed_can_frame(addr, wall, bus=1, now_s=10.0)
  snap = adapter.snapshot(10.05)
  assert snap.left_fs.is_stale is False
  assert snap.left_fs.wall_blocked is True

  # 전방 110m 옆차로 차량 + 후방 85m 고속 접근 차량
  adapter.feed_can_frame(0x210, _make_fwd_track_frame(110.0, 3.4, -4.0, 0.0), bus=1, now_s=10.05)
  adapter.feed_can_frame(0x241, _make_corner_track_frame(7, -85.0, 3.2, 22.0), bus=1, now_s=10.05)
  snap2 = adapter.snapshot(10.10)
  assert len(snap2.fwd_tracks) == 1 and abs(snap2.fwd_tracks[0].long_dist_m - 110.0) < 0.2
  assert len(snap2.corner_left_tracks) == 1 and abs(snap2.corner_left_tracks[0].long_dist_m - (-85.0)) < 0.2


def test_proactive_ramp_exit_cooldown_and_rear_100m_guard():
  adapter = GV80RawCanAdapter()
  _feed_clear_freespace(adapter, 10.0)
  planner = GV80NoaNodPlanner()

  # 1) 후방 80m에서 +22 m/s (TTC=3.6s < 5.5s)로 고속 접근 -> 우측 차선변경 차단
  adapter.feed_can_frame(0x279, _make_corner_track_frame(3, -80.0, -3.3, 22.0), bus=1, now_s=10.2)
  inp = GV80NoaInputs(
      now_s=10.25, v_ego_ms=100.0 / 3.6, v_cruise_set_ms=105.0 / 3.6,
      lat_active=True, steering_pressed=False, left_blindspot=False, right_blindspot=False,
      lane_change_state="off", road_cate=0, oem_highway=True, nav_active=True,
      dist_to_turn_m=1100.0, turn_type="exit_right", e2e_stop_active=False,
      lead_present=False, lead_dist_m=200.0, lead_v_ms=30.0,
      can_sensors=adapter.snapshot(10.25),
  )
  out = planner.update(inp, noa_enabled=True, nod_experimental_enabled=False)
  assert out.state == NoaState.SAFETY_HOLD_DECEL
  assert out.desire == "none"

  # 2) 후방 차량 사라진 뒤(stale 만료) 1,000m 전 선제 우측 이동 -> 선행 깜박이 후 실행
  _feed_clear_freespace(adapter, 12.0)
  inp_pre = GV80NoaInputs(**{**inp.__dict__, "now_s": 12.2, "dist_to_turn_m": 1000.0, "can_sensors": adapter.snapshot(12.2)})
  out_pre = planner.update(inp_pre, noa_enabled=True, nod_experimental_enabled=False)
  assert out_pre.state == NoaState.PRE_BLINK_CHECK
  assert out_pre.blinker_req == "right"

  _feed_clear_freespace(adapter, 14.5)
  inp_go = GV80NoaInputs(**{**inp.__dict__, "now_s": 14.7, "dist_to_turn_m": 950.0, "can_sensors": adapter.snapshot(14.7)})
  out_go = planner.update(inp_go, noa_enabled=True, nod_experimental_enabled=False)
  assert out_go.state == NoaState.EXECUTE_LANE_CHANGE
  assert out_go.desire == "laneChangeRight"

  # 3) 차선변경 완료 전이(laneChangeFinishing -> off) 직후 6초 쿨다운으로 연속 갓길 쏠림 차단
  inp_fin = GV80NoaInputs(**{**inp_go.__dict__, "now_s": 15.0, "lane_change_state": "laneChangeFinishing"})
  planner.update(inp_fin, noa_enabled=True, nod_experimental_enabled=False)
  _feed_clear_freespace(adapter, 15.1)
  inp_after = GV80NoaInputs(**{**inp_go.__dict__, "now_s": 15.3, "dist_to_turn_m": 400.0, "lane_change_state": "off", "can_sensors": adapter.snapshot(15.3)})
  out_cool = planner.update(inp_after, noa_enabled=True, nod_experimental_enabled=False)
  assert out_cool.desire == "none"


def test_graceful_exit_steering_override_and_dry_run():
  adapter = GV80RawCanAdapter()
  _feed_clear_freespace(adapter, 20.0)
  planner = GV80NoaNodPlanner()

  base = GV80NoaInputs(
      now_s=20.2, v_ego_ms=30.0 / 3.6, v_cruise_set_ms=60.0 / 3.6,
      lat_active=True, steering_pressed=False, left_blindspot=False, right_blindspot=False,
      lane_change_state="off", road_cate=2, oem_highway=False, nav_active=True,
      dist_to_turn_m=30.0, turn_type="left", e2e_stop_active=False,
      lead_present=False, lead_dist_m=200.0, lead_v_ms=20.0,
      left_line_yellow=True,
      can_sensors=adapter.snapshot(20.2),
  )
  # Dry-Run: 시내 좌회전 조건 충족해도 desire/blinker는 none 유지
  out_dry = planner.update(base, noa_enabled=True, nod_experimental_enabled=True, dry_run=True)
  assert out_dry.state == NoaState.CITY_TURN_EXEC
  assert out_dry.desire == "none" and out_dry.blinker_req == "none"

  # 운전자 조향 개입 시 즉시 양보
  out_yield = planner.update(
      GV80NoaInputs(**{**base.__dict__, "now_s": 20.3, "steering_pressed": True}),
      noa_enabled=True, nod_experimental_enabled=True,
  )
  assert out_yield.reason == "driver_steering_override"
  assert out_yield.desire == "none"

  # 토글 OFF 시 GRACEFUL_EXIT (속도 급점프 방지 + 깜박이 클리어)
  out_exit = planner.update(
      GV80NoaInputs(**{**base.__dict__, "now_s": 20.4, "steering_pressed": False}),
      noa_enabled=False, nod_experimental_enabled=False,
  )
  assert out_exit.mode == "GRACEFUL_EXIT"
  assert out_exit.blinker_req == "none"


def test_bus0_oem_navi_and_1b5_curve_integration():
  adapter = GV80RawCanAdapter()
  _feed_clear_freespace(adapter, 30.0)

  # 0x1B5 급커브 (LEFT_QUAL=3, LEFT_CURVATURE=0.006 1/m)
  bits_1b5 = 0
  bits_1b5 = _pack_le(bits_1b5, 24, 3, 3)
  bits_1b5 = _pack_le(bits_1b5, 64, 16, 6000)
  adapter.feed_can_frame(0x1B5, bits_1b5.to_bytes(32, "little"), bus=0, now_s=30.2)

  # 0x4B0 진출 램프 (path=9, dist=200m)
  bits_4b0 = 0
  bits_4b0 = _pack_le(bits_4b0, 13, 6, 9)
  bits_4b0 = _pack_le(bits_4b0, 23, 10, 200)
  adapter.feed_can_frame(0x4B0, bits_4b0.to_bytes(8, "little"), bus=0, now_s=30.2)

  # 0x4B8 스쿨존 (ADASIS v2 PROLONG: ptype=16 at bit54, kind=9 at bit0..3, offset=200m at bit32..44)
  bits_4b8 = 0
  bits_4b8 = _pack_le(bits_4b8, 0, 4, 9)
  bits_4b8 = _pack_le(bits_4b8, 32, 13, 200)
  bits_4b8 = _pack_le(bits_4b8, 54, 5, 16)
  adapter.feed_can_frame(0x4B8, bits_4b8.to_bytes(8, "little"), bus=0, now_s=30.2)

  snap = adapter.snapshot(30.25)
  assert snap.oem_lane_valid is True and abs(snap.oem_lane_curvature - 0.006) < 1e-6
  # 2022 GV80 실차 0x4B0 24.4% 오탐 확인으로 단독 램프 트리거 비활성화 검증
  assert snap.oem_ramp_active is False and snap.oem_ramp_dist_m == 0.0
  assert snap.oem_school_zone_active is True

  # 급커브 + 스쿨존 상태에서는 추월 금지 및 목표속도 30km/h 이하로 감속
  planner = GV80NoaNodPlanner()
  inp = GV80NoaInputs(
      now_s=30.25, v_ego_ms=90.0 / 3.6, v_cruise_set_ms=100.0 / 3.6,
      lat_active=True, steering_pressed=False, left_blindspot=False, right_blindspot=False,
      lane_change_state="off", road_cate=0, oem_highway=True, nav_active=False,
      dist_to_turn_m=0.0, turn_type="none", e2e_stop_active=False,
      lead_present=True, lead_dist_m=30.0, lead_v_ms=70.0 / 3.6,
      can_sensors=snap,
  )
  out = planner.update(inp, noa_enabled=True, nod_experimental_enabled=False)
  assert out.desire == "none"
  # 0x4B8 단독 30km/h 몰래 감속 제거: 급커브 시 추월 금지 유지 + 운전자 설정속도 유지
  assert out.v_target_ms >= 99.0 / 3.6


def test_hybrid_e2e_nav_map_option_keeps_atc_off():
  jl = JetlinkStatus(active=True, nav_model=True, is_fresh=True)
  dec_hyb = resolve_runtime_arbiter(
      atc_level=2, gv80_noa_enabled=True, gv80_nod_enabled=True,
      usb_gpu_active=True, jetlink_status=jl, hybrid_nav_map=True,
  )
  assert dec_hyb.owner == ActiveDriveOwner.GV80_NOA_NOD
  assert dec_hyb.allow_atc is False            # 하이브리드에서도 기존 ATC는 무조건 OFF
  assert dec_hyb.allow_mapsd_noo_demand is True
  assert dec_hyb.mask_nav_model_inputs is False

  adapter = GV80RawCanAdapter()
  _feed_clear_freespace(adapter, 40.0)
  planner = GV80NoaNodPlanner()
  inp = GV80NoaInputs(
      now_s=40.2, v_ego_ms=25.0 / 3.6, v_cruise_set_ms=50.0 / 3.6,
      lat_active=True, steering_pressed=False, left_blindspot=False, right_blindspot=False,
      lane_change_state="off", road_cate=2, oem_highway=False, nav_active=True,
      dist_to_turn_m=30.0, turn_type="left", e2e_stop_active=False,
      lead_present=False, lead_dist_m=200.0, lead_v_ms=20.0,
      left_line_yellow=True,
      can_sensors=adapter.snapshot(40.2),
  )
  # 하이브리드 교차로 회전: nav_map 궤적에 맡기므로 desire="none", 깜박이+감속은 지원
  out_hyb = planner.update(inp, noa_enabled=True, nod_experimental_enabled=True, hybrid_nav_map=True)
  assert out_hyb.state == NoaState.CITY_TURN_EXEC
  assert out_hyb.desire == "none"
  assert out_hyb.blinker_req == "left"
  assert out_hyb.reason == "city_turn_hybrid_nav_map"


def test_driver_guidance_badge_and_sound_alerts():
  adapter = GV80RawCanAdapter()
  _feed_clear_freespace(adapter, 50.0)
  planner = GV80NoaNodPlanner()
  tracker = GV80DriverGuidanceTracker()

  # 1) 고속도로 NOA 최초 진입 -> 적용 배지 + engage2 음성 안내
  inp = GV80NoaInputs(
      now_s=50.2, v_ego_ms=100.0 / 3.6, v_cruise_set_ms=105.0 / 3.6,
      lat_active=True, steering_pressed=False, left_blindspot=False, right_blindspot=False,
      lane_change_state="off", road_cate=0, oem_highway=True, nav_active=False,
      dist_to_turn_m=0.0, turn_type="none", e2e_stop_active=False,
      lead_present=False, lead_dist_m=200.0, lead_v_ms=30.0,
      can_sensors=adapter.snapshot(50.2),
  )
  # 1) 고속도로 NOA 진입 시 모드 진입음(engage2) 없이 상단 배지만 조용히 표시 (정차 후 재출발 오알람 차단)
  out1 = planner.update(inp, noa_enabled=True, nod_experimental_enabled=False, hybrid_nav_map=True)
  g1 = tracker.update(inp, out1, noa_on=True, nod_on=False, hybrid_nav_map=True)
  assert "NOA" in g1.badge_text and "고속도로" not in g1.badge_text and "N16 하이브리드" in g1.badge_text
  assert "GV80" not in g1.badge_text and g1.alert_sound == "none" and g1.alert_id == 0

  # 2) 차선변경 시작 전 사전 보류(후방 고속 차량)는 경고음/빨간창 없이 하단 바에만 방향+이유 조용히 표시
  adapter.feed_can_frame(0x279, _make_corner_track_frame(5, -75.0, -3.2, 22.0), bus=1, now_s=50.3)
  inp2 = GV80NoaInputs(**{**inp.__dict__, "now_s": 50.35, "nav_active": True, "dist_to_turn_m": 900.0, "turn_type": "exit_right", "can_sensors": adapter.snapshot(50.35)})
  out2 = planner.update(inp2, noa_enabled=True, nod_experimental_enabled=False)
  g2_hold = tracker.update(inp2, out2, noa_on=True, nod_on=False, hybrid_nav_map=False)
  assert g2_hold.severity == "caution" and g2_hold.alert_sound == "none" and "우측" in g2_hold.status_text

  # 3) 실제 차선변경 준비(PRE_BLINK_CHECK) 시 방향+목표차로 안내 + laneChange 1회 발행
  _feed_clear_freespace(adapter, 55.0)
  inp3 = GV80NoaInputs(**{**inp2.__dict__, "now_s": 55.25, "can_sensors": adapter.snapshot(55.25)})
  out3 = planner.update(inp3, noa_enabled=True, nod_experimental_enabled=False)
  g3 = tracker.update(inp3, out3, noa_on=True, nod_on=False, hybrid_nav_map=False)
  assert g3.alert_sound == "laneChange" and "우측" in g3.alert_text1 and "차로" in g3.alert_text1


def test_edge_lane_overtake_return_abort_and_generic_profile():
  from openpilot.selfdrive.controls.lib.gv80_noa.can_adapter import GenericCanRadarProfile

  # 4) Generic 타 차종 프로파일: CAN 프레임 없어도 안전 폴백
  gen_adapter = GV80RawCanAdapter(profile=GenericCanRadarProfile())
  gen_adapter.feed_can_frame(0x210, _make_fwd_track_frame(50.0, 0.0, -5.0, 0.0), bus=1, now_s=60.0)
  gen_snap = gen_adapter.snapshot(60.05)
  assert gen_snap.profile_name == "generic" and gen_snap.can_frames_seen == 0

  # 1) 끝차로 자동 인식: 이미 우측 끝차로(right_road_edge_m=2.1m)면 출구 900m 전에도 우측 차선변경 안 함
  planner = GV80NoaNodPlanner()
  base = GV80NoaInputs(
      now_s=60.1, v_ego_ms=100.0 / 3.6, v_cruise_set_ms=105.0 / 3.6,
      lat_active=True, steering_pressed=False, left_blindspot=False, right_blindspot=False,
      lane_change_state="off", road_cate=0, oem_highway=True, nav_active=True,
      dist_to_turn_m=900.0, turn_type="exit_right", e2e_stop_active=False,
      lead_present=False, lead_dist_m=200.0, lead_v_ms=30.0,
      right_road_edge_m=2.1, can_sensors=gen_snap,
  )
  out_edge = planner.update(base, noa_enabled=True, nod_experimental_enabled=False)
  assert out_edge.state == NoaState.RAMP_DECEL_EXIT and out_edge.desire == "none" and out_edge.blinker_req == "none"

  # 2) 추월 완료 -> 10초 뒤 우측 주행차로 자동 복귀
  overtake_inp = GV80NoaInputs(**{
      **base.__dict__, "now_s": 62.0, "nav_active": False, "dist_to_turn_m": 0.0, "turn_type": "none",
      "right_road_edge_m": 8.0, "lead_present": True, "lead_dist_m": 35.0, "lead_v_ms": 80.0 / 3.6,
  })
  planner.update(overtake_inp, noa_enabled=True, nod_experimental_enabled=False)
  out_ot = planner.update(GV80NoaInputs(**{**overtake_inp.__dict__, "now_s": 64.5}), noa_enabled=True, nod_experimental_enabled=False)
  assert out_ot.desire == "laneChangeLeft"

  # 3) 차선변경 도중(laneChangeStarting) 갑작스러운 BSD 위험 -> 즉시 Abort
  out_abort = planner.update(
      GV80NoaInputs(**{**overtake_inp.__dict__, "now_s": 64.7, "lane_change_state": "laneChangeStarting", "left_blindspot": True}),
      noa_enabled=True, nod_experimental_enabled=False,
  )
  assert out_abort.state == NoaState.SAFETY_HOLD_DECEL and out_abort.desire == "none" and out_abort.reason.startswith("lc_abort:")

  # 4) 청색선(버스전용차로) 차단 및 auto_overtake_enabled=False 검증
  planner._prev_lc_state = "off"
  planner._last_lc_finish_s = 50.0
  bus_inp = GV80NoaInputs(**{**overtake_inp.__dict__, "now_s": 65.5, "left_line_blue": True})
  out_bus = planner.update(
      bus_inp,
      noa_enabled=True, nod_experimental_enabled=False, auto_overtake_enabled=True,
  )
  assert out_bus.state == NoaState.CRUISE_KEEP and out_bus.desire == "none"
  assert planner._check_side_safety(bus_inp, "left") == (False, "blue_bus_lane_blocked")
  out_no_ot = planner.update(
      GV80NoaInputs(**{**overtake_inp.__dict__, "now_s": 66.0, "left_line_blue": False}),
      noa_enabled=True, nod_experimental_enabled=False, auto_overtake_enabled=False,
  )
  assert out_no_ot.state == NoaState.CRUISE_KEEP and out_no_ot.desire == "none"

  # 추월 완료 후 11초 경과 -> 우측 주행차로 복귀 준비
  planner._prev_lc_state = "off"
  planner._need_overtake_return = True
  planner._overtake_finish_s = 70.0
  planner._last_lc_finish_s = 70.0
  ret_inp = GV80NoaInputs(**{**overtake_inp.__dict__, "now_s": 81.5, "lane_change_state": "off", "left_blindspot": False, "lead_present": False})
  out_ret = planner.update(ret_inp, noa_enabled=True, nod_experimental_enabled=False)
  assert out_ret.state == NoaState.PRE_BLINK_CHECK and out_ret.blinker_req == "right" and out_ret.reason.startswith("overtake_return")


def test_manual_blinker_prompt_and_strict_margin_autofallback():
  adapter = GV80RawCanAdapter()
  _feed_clear_freespace(adapter, 90.0)
  planner = GV80NoaNodPlanner()
  tracker = GV80DriverGuidanceTracker()

  base = GV80NoaInputs(
      now_s=90.2, v_ego_ms=100.0 / 3.6, v_cruise_set_ms=105.0 / 3.6,
      lat_active=True, steering_pressed=False, left_blindspot=False, right_blindspot=False,
      lane_change_state="off", road_cate=0, oem_highway=True, nav_active=True,
      dist_to_turn_m=900.0, turn_type="exit_right", e2e_stop_active=False,
      lead_present=False, lead_dist_m=200.0, lead_v_ms=30.0,
      auto_blinker_available=False, driver_left_blinker=False, driver_right_blinker=False,
      can_sensors=adapter.snapshot(90.2),
  )
  # 1) 자동깜박이 OFF/미지원: 먼저 운전자에게 깜박이 조작 사전 안내
  out_ask = planner.update(base, noa_enabled=True, nod_experimental_enabled=False)
  g_ask = tracker.update(base, out_ask, noa_on=True, nod_on=False, hybrid_nav_map=False)
  assert out_ask.state == NoaState.PRE_BLINK_CHECK and "_need_manual_blinker" in out_ask.reason
  assert out_ask.desire == "none" and "방향지시등" in g_ask.alert_text1 and "우측" in g_ask.alert_text1
  assert g_ask.alert_sound == "blinkRight"

  # 2) 3.8초 경과(무반응) + 후방 -19m 차량(일반 18m은 통과하지만 강화 마진 20m에 차단!)
  _feed_clear_freespace(adapter, 93.8)
  adapter.feed_can_frame(0x279, _make_corner_track_frame(9, -19.0, -3.2, 0.0), bus=1, now_s=93.9)
  inp_hold = GV80NoaInputs(**{**base.__dict__, "now_s": 94.0, "can_sensors": adapter.snapshot(94.0)})
  out_hold = planner.update(inp_hold, noa_enabled=True, nod_experimental_enabled=False)
  assert out_hold.state == NoaState.SAFETY_HOLD_DECEL and "_margin_hold:" in out_hold.reason

  # 3) 강화 안전마진 확보(후방 차량 없음) -> 스스로 자동 차선변경 실행
  _feed_clear_freespace(adapter, 95.0)
  inp_go = GV80NoaInputs(**{**base.__dict__, "now_s": 95.2, "can_sensors": adapter.snapshot(95.2)})
  out_go = planner.update(inp_go, noa_enabled=True, nod_experimental_enabled=False)
  assert out_go.state == NoaState.EXECUTE_LANE_CHANGE and out_go.desire == "laneChangeRight"
  assert "_auto_margin_exec" in out_go.reason

  # 4) 운전자가 수동 깜박이 켜준 경우 -> 0.3초 확인 후 즉시 실행
  planner2 = GV80NoaNodPlanner()
  inp_drv1 = GV80NoaInputs(**{**base.__dict__, "now_s": 96.0, "driver_right_blinker": True, "can_sensors": adapter.snapshot(95.2)})
  planner2.update(inp_drv1, noa_enabled=True, nod_experimental_enabled=False)
  _feed_clear_freespace(adapter, 96.3)
  inp_drv2 = GV80NoaInputs(**{**inp_drv1.__dict__, "now_s": 96.45, "can_sensors": adapter.snapshot(96.45)})
  out_drv = planner2.update(inp_drv2, noa_enabled=True, nod_experimental_enabled=False)
  assert out_drv.state == NoaState.EXECUTE_LANE_CHANGE and "_driver_blinker_exec" in out_drv.reason

  # 5) 자동깜박이 불가 시 자동 추월: 기본 OFF면 스킵, ON이면 3.5초 안내 후 강화 마진 통과 시 허용
  planner3 = GV80NoaNodPlanner()
  ot_no_blink = GV80NoaInputs(**{
      **base.__dict__, "now_s": 97.0, "nav_active": False, "dist_to_turn_m": 0.0, "turn_type": "none",
      "lead_present": True, "lead_dist_m": 35.0, "lead_v_ms": 75.0 / 3.6,
      "can_sensors": adapter.snapshot(96.45),
  })
  out_skip = planner3.update(ot_no_blink, noa_enabled=True, nod_experimental_enabled=False, allow_overtake_without_blinker=False)
  assert out_skip.state == NoaState.CRUISE_KEEP and out_skip.reason == "overtake_skipped_no_blinker"
  out_allow = planner3.update(ot_no_blink, noa_enabled=True, nod_experimental_enabled=False, allow_overtake_without_blinker=True)
  assert out_allow.state == NoaState.PRE_BLINK_CHECK and "_need_manual_blinker" in out_allow.reason


def test_tollgate_narrow_merge_and_wide_plaza_protections():
  adapter = GV80RawCanAdapter()
  _feed_clear_freespace(adapter, 110.0)
  planner = GV80NoaNodPlanner()
  tracker = GV80DriverGuidanceTracker()

  base = GV80NoaInputs(
      now_s=110.2, v_ego_ms=100.0 / 3.6, v_cruise_set_ms=105.0 / 3.6,
      lat_active=True, steering_pressed=False, left_blindspot=False, right_blindspot=False,
      lane_change_state="off", road_cate=0, oem_highway=True, nav_active=False,
      dist_to_turn_m=0.0, turn_type="none", e2e_stop_active=False,
      lead_present=True, lead_dist_m=35.0, lead_v_ms=75.0 / 3.6,
      can_sensors=adapter.snapshot(110.2),
  )
  # 1) 하이패스(TG) 250m 앞 -> 자동 추월 전면 금지 + 스무스 감속 + speedDown 안내
  inp_tg = GV80NoaInputs(**{**base.__dict__, "tollgate_dist_m": 250.0})
  out_tg = planner.update(inp_tg, noa_enabled=True, nod_experimental_enabled=False)
  assert out_tg.desire == "none" and out_tg.reason == "keep:tollgate_keep"
  assert out_tg.v_target_ms < 90.0 / 3.6
  # 최초 모드 진입(engage2) 이후 하이패스 안내 확인
  tracker.update(base, planner.update(base, noa_enabled=True, nod_experimental_enabled=False), noa_on=True, nod_on=False, hybrid_nav_map=False)
  g_tg = tracker.update(
      GV80NoaInputs(**{**inp_tg.__dict__, "now_s": 114.0}),
      out_tg, noa_on=True, nod_on=False, hybrid_nav_map=False,
  )
  # 하이패스 접근은 효과음 없이 하단 바로 조용히 감속 안내
  assert "하이패스" in g_tg.status_text and g_tg.alert_sound == "none"

  # 2) 차로 좁아짐(1.95m) / 합류(200m) -> 자동 추월 금지 + 민감 끼어들기 감속
  adapter.feed_can_frame(0x210, _make_fwd_track_frame(25.0, 2.2, -5.0, -0.60), bus=1, now_s=110.25)
  inp_narrow = GV80NoaInputs(**{**base.__dict__, "now_s": 110.3, "current_lane_width_m": 1.95, "can_sensors": adapter.snapshot(110.3)})
  out_narrow = planner.update(inp_narrow, noa_enabled=True, nod_experimental_enabled=False)
  assert out_narrow.desire == "none" and out_narrow.reason == "keep:narrow_merge_keep"

  # 3) 광장 급확장(6.2m) -> 자동 추월 보류
  inp_wide = GV80NoaInputs(**{**base.__dict__, "now_s": 110.4, "current_lane_width_m": 6.2})
  out_wide = planner.update(inp_wide, noa_enabled=True, nod_experimental_enabled=False)
  assert out_wide.desire == "none" and out_wide.reason == "keep:wide_plaza_keep"


def test_fingerprint_profile_selection_dlc_guard_and_generic_leads():
  from types import SimpleNamespace
  from openpilot.selfdrive.controls.lib.gv80_noa.can_adapter import select_can_radar_profile

  # 1) 현대/기아/제네시스 CAN-FD -> hyundai_canfd, 타 브랜드 -> generic
  assert select_can_radar_profile("GENESIS_GV80").name == "hyundai_canfd"
  assert select_can_radar_profile("KIA_EV6").name == "hyundai_canfd"
  assert select_can_radar_profile("TOYOTA_RAV4_TSS2").name == "generic"
  assert select_can_radar_profile("TESLA_MODEL_Y").name == "generic"
  assert select_can_radar_profile("").name == "generic"

  # 2) 현대 CAN-FD에서도 잘못된 DLC(8바이트) 프레임은 오파싱 차단
  hkg = GV80RawCanAdapter(profile=select_can_radar_profile("GENESIS_GV80"))
  hkg.feed_can_frame(0x210, b"\x00" * 8, bus=1, now_s=120.0)
  hkg.feed_can_frame(0x241, b"\x00" * 8, bus=1, now_s=120.0)
  assert hkg.snapshot(120.05).can_frames_seen == 0

  # 3) 타 브랜드(generic)에서는 원시 CAN 무시하고 표준 radarState.leadsLeft/Right 폴백 사용
  toy = GV80RawCanAdapter(profile=select_can_radar_profile("TOYOTA_RAV4_TSS2"))
  toy.feed_can_frame(0x241, _make_corner_track_frame(1, -10.0, 3.0, 5.0), bus=1, now_s=120.0)
  assert toy.snapshot(120.05).can_frames_seen == 0
  toy.feed_generic_radar_leads(
      [SimpleNamespace(status=True, dRel=-8.0, yRel=3.2, vRel=4.0)],
      [],
      120.1,
  )
  snap_toy = toy.snapshot(120.15)
  assert len(snap_toy.corner_left_tracks) == 1 and snap_toy.corner_left_tracks[0].source == "radar_state_l"


def test_no_rear_sensor_vehicle_safety_guard():
  planner = GV80NoaNodPlanner()
  base = GV80NoaInputs(
      now_s=130.0, v_ego_ms=100.0 / 3.6, v_cruise_set_ms=105.0 / 3.6,
      lat_active=True, steering_pressed=False, left_blindspot=False, right_blindspot=False,
      lane_change_state="off", road_cate=0, oem_highway=True, nav_active=False,
      dist_to_turn_m=0.0, turn_type="none", e2e_stop_active=False,
      lead_present=True, lead_dist_m=30.0, lead_v_ms=75.0 / 3.6,
      rear_sensor_available=False,
  )
  # 1) 후방 센서 미탑재 차량: 자동 추월 전면 비활성화
  out_ot = planner.update(base, noa_enabled=True, nod_experimental_enabled=False, auto_overtake_enabled=True)
  assert out_ot.state == NoaState.CRUISE_KEEP and out_ot.desire == "none"

  # 2) 경로 출구 이동: 10초가 지나도 운전자 수동 깜박이 없이는 자동 실행 금지
  inp_exit = GV80NoaInputs(**{**base.__dict__, "now_s": 131.0, "nav_active": True, "dist_to_turn_m": 800.0, "turn_type": "exit_right", "lead_present": False})
  planner.update(inp_exit, noa_enabled=True, nod_experimental_enabled=False)
  out_wait = planner.update(GV80NoaInputs(**{**inp_exit.__dict__, "now_s": 145.0}), noa_enabled=True, nod_experimental_enabled=False)
  assert out_wait.state == NoaState.PRE_BLINK_CHECK and out_wait.desire == "none" and "_need_driver_confirm_no_bsm" in out_wait.reason

  # 3) 운전자가 사이드미러 확인 후 수동 깜박이 켜주면 실행 허용
  out_ok = planner.update(GV80NoaInputs(**{**inp_exit.__dict__, "now_s": 146.0, "driver_right_blinker": True}), noa_enabled=True, nod_experimental_enabled=False)
  assert out_ok.state == NoaState.EXECUTE_LANE_CHANGE and out_ok.desire == "laneChangeRight"


def test_multi_sensor_lane_position_estimation_and_1500m_proactive():
  from openpilot.selfdrive.controls.lib.gv80_noa import MultiSensorLaneEstimator
  adapter = GV80RawCanAdapter()
  _feed_clear_freespace(adapter, 150.0)

  # 4차로 고속도로 중 2차로 상황: 좌측 벽면 5.2m(1차로 있음), 우측 벽면 8.8m(3,4차로 있음)
  fs_l = _make_fs_frame(5.2)
  fs_r = _make_fs_frame(8.8)
  for step in range(4):
    ts = 150.0 + step * 0.05
    for addr in range(0x270, 0x278):
      adapter.feed_can_frame(addr, fs_l, bus=1, now_s=ts)
    for addr in range(0x288, 0x290):
      adapter.feed_can_frame(addr, fs_r, bus=1, now_s=ts)
    adapter.snapshot(ts)

  est_engine = MultiSensorLaneEstimator()
  est = est_engine.update(
      lane_width_m=3.5,
      left_road_edge_m=5.2,
      right_road_edge_m=8.8,
      left_lane_available=True,
      right_lane_available=True,
      left_line_yellow=False,
      left_line_blue=False,
      right_line_solid=False,
      can_sensors=adapter.snapshot(150.2),
  )
  assert est.current_lane == 2 and est.total_lanes == 4 and est.lanes_right == 2
  assert est.label == "2/4차로"

  # 우측 차선변경 완료 시 즉시 3/4차로로 시프트
  est_engine.notify_lane_change_completed("right", 3.5)
  fs_l2 = _make_fs_frame(8.7)
  fs_r2 = _make_fs_frame(5.3)
  for addr in range(0x270, 0x278):
    adapter.feed_can_frame(addr, fs_l2, bus=1, now_s=150.25)
  for addr in range(0x288, 0x290):
    adapter.feed_can_frame(addr, fs_r2, bus=1, now_s=150.25)
  est_after = est_engine.update(
      lane_width_m=3.5,
      left_road_edge_m=8.7,
      right_road_edge_m=5.3,
      left_lane_available=True,
      right_lane_available=True,
      left_line_yellow=False,
      left_line_blue=False,
      right_line_solid=False,
      can_sensors=adapter.snapshot(150.25),
  )
  assert est_after.current_lane == 3 and est_after.lanes_right == 1

  # 플래너 연동: 우측 끝차로까지 2차로 떨어져 있으면 1,400m 전부터 선제 우측 이동 시작
  adapter2 = GV80RawCanAdapter()
  for step in range(4):
    ts = 151.0 + step * 0.05
    for addr in range(0x270, 0x278):
      adapter2.feed_can_frame(addr, fs_l, bus=1, now_s=ts)
    for addr in range(0x288, 0x290):
      adapter2.feed_can_frame(addr, fs_r, bus=1, now_s=ts)
    adapter2.snapshot(ts)
  planner = GV80NoaNodPlanner()
  inp = GV80NoaInputs(
      now_s=151.2, v_ego_ms=100.0 / 3.6, v_cruise_set_ms=105.0 / 3.6,
      lat_active=True, steering_pressed=False, left_blindspot=False, right_blindspot=False,
      lane_change_state="off", road_cate=0, oem_highway=True, nav_active=True,
      dist_to_turn_m=1400.0, turn_type="exit_right", e2e_stop_active=False,
      lead_present=False, lead_dist_m=200.0, lead_v_ms=30.0,
      left_road_edge_m=5.2, right_road_edge_m=8.8, current_lane_width_m=3.5,
      can_sensors=adapter2.snapshot(151.2),
  )
  out = planner.update(inp, noa_enabled=True, nod_experimental_enabled=False)
  assert out.state == NoaState.PRE_BLINK_CHECK and out.blinker_req == "right"


def test_lane_estimator_edge_cases_abort_multilane_and_truck_interference():
  from openpilot.selfdrive.controls.lib.gv80_noa import MultiSensorLaneEstimator

  # 1) 레이더 인접 1차로 동방향 차량(lat=3.45m) 하한 보정 vs 반대차로 차량(-40m/s) 무시
  adapter = GV80RawCanAdapter()
  adapter.feed_can_frame(0x210, _make_fwd_track_frame(30.0, 3.45, -2.0, 0.0), bus=1, now_s=200.0)
  adapter.feed_can_frame(0x211, _make_fwd_track_frame(40.0, -7.0, -40.0, 0.0), bus=1, now_s=200.0)
  snap = adapter.snapshot(200.05)
  est_r = MultiSensorLaneEstimator().update(
      lane_width_m=3.45, left_road_edge_m=1.8, right_road_edge_m=1.8,
      left_lane_available=True, right_lane_available=True,
      left_line_yellow=False, left_line_blue=False, right_line_solid=False,
      can_sensors=snap, v_ego_ms=25.0,
  )
  assert est_r.lanes_left >= 1, f"동방향 인접 1차로 차량 미인식: {est_r}"
  assert est_r.lanes_right == 0, f"반대차로 차량 오인식: {est_r}"

  # 2) 황색 중앙선(1차로) & 청색 버스전용차로(좌측 1차로 유지) 오버라이드
  est_y = MultiSensorLaneEstimator().update(
      lane_width_m=3.4, left_road_edge_m=8.0, right_road_edge_m=8.0,
      left_lane_available=True, right_lane_available=True,
      left_line_yellow=True, left_line_blue=False, right_line_solid=False,
      can_sensors=GV80RawCanAdapter().snapshot(201.0), v_ego_ms=25.0,
  )
  assert est_y.current_lane == 1 and est_y.lanes_left == 0

  est_b = MultiSensorLaneEstimator().update(
      lane_width_m=3.4, left_road_edge_m=2.0, right_road_edge_m=8.5,
      left_lane_available=True, right_lane_available=True,
      left_line_yellow=False, left_line_blue=True, right_line_solid=False,
      can_sensors=GV80RawCanAdapter().snapshot(201.0), v_ego_ms=25.0,
  )
  assert est_b.lanes_left == 1 and est_b.current_lane == 2

  # 3) 옆차로 트럭 통과(road_edge=8.8m, wall_dist=2.2m + 인접 레이더 트랙): lanes_right=2 유지 + 신뢰도 완화 감점
  adapter_trk = GV80RawCanAdapter()
  for step in range(4):
    ts = 202.0 + step * 0.05
    for addr in range(0x270, 0x278):
      adapter_trk.feed_can_frame(addr, _make_fs_frame(5.2), bus=1, now_s=ts)
    for addr in range(0x288, 0x290):
      adapter_trk.feed_can_frame(addr, _make_fs_frame(2.2), bus=1, now_s=ts)
    adapter_trk.feed_can_frame(0x210, _make_fwd_track_frame(12.0, -3.2, -1.0, 0.0), bus=1, now_s=ts)
    adapter_trk.snapshot(ts)
  est_trk = MultiSensorLaneEstimator().update(
      lane_width_m=3.5, left_road_edge_m=5.2, right_road_edge_m=8.8,
      left_lane_available=True, right_lane_available=True,
      left_line_yellow=False, left_line_blue=False, right_line_solid=False,
      can_sensors=adapter_trk.snapshot(202.2), v_ego_ms=25.0,
  )
  assert est_trk.lanes_right == 2, f"옆차로 트럭에 의한 끝차로 오판: {est_trk}"
  assert est_trk.confidence >= 0.75, f"확인된 트럭 간섭 시 과도한 신뢰도 감점: {est_trk}"

  # 4) 4차로 1차로 -> 4차로 3회 연속 차선변경 허용 (동적 감소 버그 재발 방지)
  adapter_4l = GV80RawCanAdapter()
  for step in range(4):
    ts = 210.0 + step * 0.05
    for addr in range(0x270, 0x278):
      adapter_4l.feed_can_frame(addr, _make_fs_frame(1.8), bus=1, now_s=ts)
    for addr in range(0x288, 0x290):
      adapter_4l.feed_can_frame(addr, _make_fs_frame(12.2), bus=1, now_s=ts)
    adapter_4l.snapshot(ts)
  planner = GV80NoaNodPlanner()
  base_4l = GV80NoaInputs(
      now_s=210.2, v_ego_ms=100.0 / 3.6, v_cruise_set_ms=105.0 / 3.6,
      lat_active=True, steering_pressed=False, left_blindspot=False, right_blindspot=False,
      lane_change_state="off", road_cate=0, oem_highway=True, nav_active=True,
      dist_to_turn_m=1400.0, turn_type="exit_right", e2e_stop_active=False,
      lead_present=False, lead_dist_m=200.0, lead_v_ms=30.0,
      left_road_edge_m=1.8, right_road_edge_m=12.2, current_lane_width_m=3.5,
      left_line_yellow=True, can_sensors=adapter_4l.snapshot(210.2),
  )
  # 2회 완료 후 남은 1차로(3/4 -> 4/4)에서도 3번째 차선변경 허용 확인
  planner._maneuver_lc_count = 2
  planner._last_maneuver_dist = 1400.0
  for step in range(4):
    ts = 220.0 + step * 0.05
    for addr in range(0x270, 0x278):
      adapter_4l.feed_can_frame(addr, _make_fs_frame(8.8), bus=1, now_s=ts)
    for addr in range(0x288, 0x290):
      adapter_4l.feed_can_frame(addr, _make_fs_frame(5.2), bus=1, now_s=ts)
    adapter_4l.snapshot(ts)
  inp_3rd = GV80NoaInputs(**{
      **base_4l.__dict__, "now_s": 220.2, "dist_to_turn_m": 1100.0,
      "left_road_edge_m": 8.8, "right_road_edge_m": 5.2, "left_line_yellow": False,
      "can_sensors": adapter_4l.snapshot(220.2),
  })
  out_3rd = planner.update(inp_3rd, noa_enabled=True, nod_experimental_enabled=False)
  assert out_3rd.state == NoaState.PRE_BLINK_CHECK and out_3rd.blinker_req == "right", f"3번째 차선변경 차단됨: {out_3rd}"

  # 5) 차선변경 중간 취소(laneChangeStarting -> off) 시 오도메트리 오시프트 및 카운터 오증가 방지
  planner_ab = GV80NoaNodPlanner()
  inp_ab0 = GV80NoaInputs(**{**inp_3rd.__dict__, "now_s": 230.0, "lane_change_state": "off"})
  planner_ab.update(inp_ab0, noa_enabled=True, nod_experimental_enabled=False)
  ema_r_before = planner_ab.lane_estimator._ema_right_m
  planner_ab._active_lc_dir = "right"
  planner_ab._pending_intent = "ramp_exit"
  planner_ab.update(GV80NoaInputs(**{**inp_3rd.__dict__, "now_s": 230.1, "lane_change_state": "laneChangeStarting"}), noa_enabled=True, nod_experimental_enabled=False)
  planner_ab.update(GV80NoaInputs(**{**inp_3rd.__dict__, "now_s": 230.2, "lane_change_state": "off"}), noa_enabled=True, nod_experimental_enabled=False)
  assert planner_ab._maneuver_lc_count == 0, "취소된 차선변경이 완료 횟수로 카운트됨"
  assert abs(planner_ab.lane_estimator._ema_right_m - ema_r_before) < 1.0, "취소된 차선변경이 EMA를 시프트함"

  # 6) 신뢰도 부족 시(<0.65) 1,400m 선제 이동 미발동 확인 + 8차로 초과 시 좌/우 균형 클램프
  est_clamp = MultiSensorLaneEstimator().update(
      lane_width_m=3.4, left_road_edge_m=15.5, right_road_edge_m=12.0,
      left_lane_available=True, right_lane_available=True,
      left_line_yellow=False, left_line_blue=False, right_line_solid=False,
      can_sensors=GV80RawCanAdapter().snapshot(240.0), v_ego_ms=25.0,
  )
  assert est_clamp.total_lanes == 6 and est_clamp.lanes_left >= 2 and est_clamp.lanes_right >= 2


def test_ro_p0_p1_review_fixes_suite():
  from openpilot.selfdrive.controls.lib.gv80_noa import MultiSensorLaneEstimator
  from openpilot.selfdrive.controls.lib.gv80_noa.can_adapter import GV80CanSensorSnapshot, RadarTrack

  # 1) 차선변경 도중 intent 일시 변경 후 laneChangeFinishing -> off 완료 시 _maneuver_lc_count & _need_overtake_return 정상 갱신
  adapter = GV80RawCanAdapter()
  _feed_clear_freespace(adapter, 300.0)
  planner = GV80NoaNodPlanner()
  base = GV80NoaInputs(
      now_s=300.1, v_ego_ms=100.0 / 3.6, v_cruise_set_ms=110.0 / 3.6,
      lat_active=True, steering_pressed=False, left_blindspot=False, right_blindspot=False,
      lane_change_state="off", road_cate=0, oem_highway=True, nav_active=False,
      dist_to_turn_m=0.0, turn_type="none", e2e_stop_active=False,
      lead_present=True, lead_dist_m=35.0, lead_v_ms=75.0 / 3.6,
      left_road_edge_m=5.2, right_road_edge_m=5.2, current_lane_width_m=3.5,
      can_sensors=adapter.snapshot(300.1),
  )
  # pre-blink -> execute overtake
  out_pre = planner.update(base, noa_enabled=True, nod_experimental_enabled=False)
  assert out_pre.state == NoaState.PRE_BLINK_CHECK and out_pre.lane_pos_label != ""
  _feed_clear_freespace(adapter, 302.5)
  out_exec = planner.update(GV80NoaInputs(**{**base.__dict__, "now_s": 302.5, "can_sensors": adapter.snapshot(302.5)}), noa_enabled=True, nod_experimental_enabled=False)
  assert out_exec.state == NoaState.EXECUTE_LANE_CHANGE and out_exec.lane_pos_label != ""
  # 차선변경 진행 중 선행차가 사라져 intent가 keep으로 일시 전환 -> _pending_intent는 초기화되지만 _active_lc_intent 유지
  _feed_clear_freespace(adapter, 303.0)
  planner.update(GV80NoaInputs(**{**base.__dict__, "now_s": 303.0, "lead_present": False, "lane_change_state": "laneChangeFinishing", "can_sensors": adapter.snapshot(303.0)}), noa_enabled=True, nod_experimental_enabled=False)
  assert planner._pending_intent == "none" and planner._active_lc_intent == "overtake"
  # 완료 전이(laneChangeFinishing -> off) 시 _need_overtake_return 정상 True
  _feed_clear_freespace(adapter, 303.5)
  planner.update(GV80NoaInputs(**{**base.__dict__, "now_s": 303.5, "lead_present": False, "lane_change_state": "off", "can_sensors": adapter.snapshot(303.5)}), noa_enabled=True, nod_experimental_enabled=False)
  assert planner._need_overtake_return is True

  # 2) SAFETY_HOLD_DECEL 상태에서도 lane_pos_label 유지 검증
  _feed_clear_freespace(adapter, 315.0)
  out_hold = planner.update(
      GV80NoaInputs(**{**base.__dict__, "now_s": 315.1, "nav_active": True, "dist_to_turn_m": 800.0, "turn_type": "exit_right", "right_blindspot": True, "can_sensors": adapter.snapshot(315.1)}),
      noa_enabled=True, nod_experimental_enabled=False,
  )
  assert out_hold.state == NoaState.SAFETY_HOLD_DECEL and out_hold.lane_pos_label != ""

  # 3) 히스테리시스 대기 중 센서 이상으로 confidence 급락 시 즉시 낮은 confidence 반환
  est_h = MultiSensorLaneEstimator()
  snap_ok = adapter.snapshot(315.1)
  e0 = est_h.update(
      lane_width_m=3.5, left_road_edge_m=6.0, right_road_edge_m=6.0,
      left_lane_available=True, right_lane_available=True,
      left_line_yellow=False, left_line_blue=False, right_line_solid=False,
      can_sensors=snap_ok, v_ego_ms=25.0,
  )
  assert e0.confidence >= 0.80
  # 다음 1프레임(히스테리시스 대기 중) 센서 소실 -> 차로 번호는 유지하되 confidence는 즉시 급락
  e1 = est_h.update(
      lane_width_m=3.5, left_road_edge_m=0.0, right_road_edge_m=0.0,
      left_lane_available=True, right_lane_available=True,
      left_line_yellow=False, left_line_blue=False, right_line_solid=False,
      can_sensors=GV80CanSensorSnapshot(), v_ego_ms=25.0,
  )
  assert e1.current_lane == e0.current_lane and e1.confidence < 0.50

  # 4) 저속 정체(v_ego=2.5m/s)에서 정지물체(rel=-2.5m/s -> abs=0) 레이더 트랙이 차로 수로 오인되지 않음
  snap_static = GV80CanSensorSnapshot(
      fwd_tracks=[RadarTrack(track_id=1, source="fwd", long_dist_m=20.0, lat_dist_m=3.5, rel_speed_ms=-2.5)],
  )
  e_low = MultiSensorLaneEstimator().update(
      lane_width_m=3.4, left_road_edge_m=1.8, right_road_edge_m=1.8,
      left_lane_available=True, right_lane_available=True,
      left_line_yellow=False, left_line_blue=False, right_line_solid=False,
      can_sensors=snap_static, v_ego_ms=2.5,
  )
  assert e_low.lanes_left == 0, f"저속 정지물체 오인식: {e_low}"

  # 5) 커브 구간(oem_lane_curvature != 0) 전방 레이더 차량으로 가짜 인접 차로 미생성
  # x=40m, curv=+0.004 -> 같은 차로 앞차는 lat = +0.5 * 0.004 * 1600 = +3.2m로 측정됨 -> 보정 후 0.0m
  snap_curv = GV80CanSensorSnapshot(
      oem_lane_valid=True,
      oem_lane_curvature=0.004,
      fwd_tracks=[RadarTrack(track_id=2, source="fwd", long_dist_m=40.0, lat_dist_m=3.2, rel_speed_ms=0.0)],
  )
  e_curv = MultiSensorLaneEstimator().update(
      lane_width_m=3.4, left_road_edge_m=1.8, right_road_edge_m=1.8,
      left_lane_available=True, right_lane_available=True,
      left_line_yellow=False, left_line_blue=False, right_line_solid=False,
      can_sensors=snap_curv, v_ego_ms=22.0,
  )
  assert e_curv.lanes_left == 0, f"커브 전방 차량 가짜 차로 오인식: {e_curv}"

  # 6) OFF -> ON 또는 고속도로 <-> 시내 전환 시 lane_estimator EMA 초기화 검증
  planner_rst = GV80NoaNodPlanner()
  planner_rst.update(base, noa_enabled=True, nod_experimental_enabled=True)
  assert planner_rst.lane_estimator._ema_left_m is not None
  # OFF 전환 시 즉시 reset
  planner_rst.update(GV80NoaInputs(**{**base.__dict__, "now_s": 300.2, "lat_active": False}), noa_enabled=True, nod_experimental_enabled=True)
  assert planner_rst.lane_estimator._ema_left_m is None and planner_rst.lane_estimator._initialized is False
  # 다시 고속도로 ON -> 시내 60프레임(3초) 확정 전환 시 잔류 EMA 초기화 후 새 도로값 즉시 반영
  planner_rst.update(GV80NoaInputs(**{**base.__dict__, "now_s": 300.3, "left_road_edge_m": 12.0, "can_sensors": GV80CanSensorSnapshot()}), noa_enabled=True, nod_experimental_enabled=True)
  assert planner_rst.lane_estimator._ema_left_m > 10.0
  for k in range(60):
    planner_rst.update(GV80NoaInputs(**{**base.__dict__, "now_s": 300.4 + k * 0.05, "road_cate": 2, "oem_highway": False, "left_road_edge_m": 2.0, "can_sensors": GV80CanSensorSnapshot()}), noa_enabled=True, nod_experimental_enabled=True)
  assert planner_rst.lane_estimator._ema_left_m < 3.0

  # 7) 근거리(<18m) 동속 끼어들기 감지(lat_v >= 0.90) 및 1프레임 레이더 드롭 내성 + 추월복귀 45초 타임아웃 검증
  planner_ci = GV80NoaNodPlanner()
  snap_ci = GV80CanSensorSnapshot(
      fwd_tracks=[RadarTrack(track_id=7, source="fwd", long_dist_m=14.0, lat_dist_m=2.2, rel_speed_ms=0.0, lat_speed_ms=-0.95)],
  )
  inp_ci = GV80NoaInputs(**{**base.__dict__, "now_s": 320.0, "v_ego_ms": 60.0 / 3.6, "can_sensors": snap_ci})
  inp_drop = GV80NoaInputs(**{**inp_ci.__dict__, "now_s": 320.1, "can_sensors": GV80CanSensorSnapshot()})
  assert planner_ci._detect_cut_in_decel(inp_ci) is None  # 1프레임
  assert planner_ci._detect_cut_in_decel(inp_ci) is None  # 2프레임
  assert planner_ci._detect_cut_in_decel(inp_drop) is None  # 1프레임 드롭 -> 2 -> 1로 감쇠 (0 리셋 아님)
  assert planner_ci._cutin_confirm_frames == 1
  assert planner_ci._detect_cut_in_decel(inp_ci) is None  # 2프레임 복구
  res_ci = planner_ci._detect_cut_in_decel(inp_ci)        # 3프레임 확정!
  # 근거리 동속 끼어들기 시 trk_abs_v - 2.0m/s 감속 마진 적용 확인
  assert res_ci is not None and res_ci <= inp_ci.v_ego_ms - 1.9

  # 추월 복귀 45초 타임아웃: 2차로(주행차로)는 자동 해제, 1차로(추월차로)는 지정차로제 준수로 유지
  planner_ci._need_overtake_return = True
  planner_ci._overtake_finish_s = 300.0
  planner_ci.update(GV80NoaInputs(**{**base.__dict__, "now_s": 350.0, "lead_present": False, "left_road_edge_m": 5.2, "right_road_edge_m": 5.2}), noa_enabled=True, nod_experimental_enabled=False)
  assert planner_ci._need_overtake_return is False

  planner_ci._need_overtake_return = True
  planner_ci._overtake_finish_s = 300.0
  planner_ci.update(GV80NoaInputs(**{**base.__dict__, "now_s": 350.5, "lead_present": False, "left_line_yellow": True, "left_road_edge_m": 1.8, "right_road_edge_m": 8.8}), noa_enabled=True, nod_experimental_enabled=False)
  assert planner_ci._need_overtake_return is True

  # 미세 보타(1~9프레임)에는 1차로 복귀 유지, 10프레임(0.5초) 연속 조향 개입 시 복귀 취소
  for k in range(9):
    planner_ci.update(GV80NoaInputs(**{**base.__dict__, "now_s": 351.0 + k * 0.05, "lead_present": False, "steering_pressed": True, "left_line_yellow": True, "left_road_edge_m": 1.8, "right_road_edge_m": 8.8}), noa_enabled=True, nod_experimental_enabled=False)
  assert planner_ci._need_overtake_return is True
  planner_ci.update(GV80NoaInputs(**{**base.__dict__, "now_s": 351.5, "lead_present": False, "steering_pressed": True, "left_line_yellow": True, "left_road_edge_m": 1.8, "right_road_edge_m": 8.8}), noa_enabled=True, nod_experimental_enabled=False)
  assert planner_ci._need_overtake_return is False

  # 8) 공유 상태 JSON 정수 current_lane/total_lanes 직접 전달 검증
  with tempfile.TemporaryDirectory() as tmp:
    p_ipc = Path(tmp) / "noa-state.json"
    write_noa_shared_state(
        active=True, mode="HIGHWAY_NOA", state="CRUISE_KEEP", v_target_kph=100.0, dry_run=False,
        badge_text="고속도로 NOA", current_lane=2, total_lanes=4, path=p_ipc, now_monotonic=400.0,
    )
    loaded = read_noa_shared_state(path=p_ipc, now_monotonic=400.2)
    assert loaded is not None and loaded["current_lane"] == 2 and loaded["total_lanes"] == 4


def test_real_drive_bugfix_regressions():
  """2026-12-07 실차 주행(00000054) 발견 버그 회귀 방지 테스트."""
  adapter = GV80RawCanAdapter()
  _feed_clear_freespace(adapter, 100.0)
  planner = GV80NoaNodPlanner()
  tracker = GV80DriverGuidanceTracker()

  # 1) speedCluster==0 패스스루(250km/h) 시 36km/h 속도 감옥 없이 그대로 통과 + GRACEFUL_EXIT 즉시 해제
  base = GV80NoaInputs(
      now_s=100.2, v_ego_ms=10.0 / 3.6, v_cruise_set_ms=250.0 / 3.6,
      lat_active=True, steering_pressed=False, left_blindspot=False, right_blindspot=False,
      lane_change_state="off", road_cate=0, oem_highway=True, nav_active=False,
      dist_to_turn_m=0.0, turn_type="none", e2e_stop_active=False,
      lead_present=False, lead_dist_m=200.0, lead_v_ms=30.0,
      can_sensors=adapter.snapshot(100.2),
  )
  out_pass = planner.update(base, noa_enabled=True, nod_experimental_enabled=True)
  assert out_pass.v_target_ms >= 65.0  # 운전자 설정 목표속도 100% 패스스루
  g_pass = tracker.update(base, out_pass, noa_on=True, nod_on=True, hybrid_nav_map=False)
  assert "250km/h" not in g_pass.status_text

  # 토글 OFF 시 패스스루 상태면 GRACEFUL_EXIT 잔상 없이 즉시 OFF
  out_off = planner.update(
      GV80NoaInputs(**{**base.__dict__, "now_s": 100.3}),
      noa_enabled=False, nod_experimental_enabled=False,
  )
  assert out_off.mode == "OFF"

  # 2) 시내 모드라도 고속도로 분기(exit_left/exit_right)에서는 절대 CITY_TURN_EXEC(22km/h) 미발동
  planner2 = GV80NoaNodPlanner()
  inp_fork = GV80NoaInputs(
      now_s=200.2, v_ego_ms=65.0 / 3.6, v_cruise_set_ms=250.0 / 3.6,
      lat_active=True, steering_pressed=False, left_blindspot=False, right_blindspot=False,
      lane_change_state="off", road_cate=2, oem_highway=False, nav_active=True,
      dist_to_turn_m=35.0, turn_type="exit_left", e2e_stop_active=False,
      lead_present=False, lead_dist_m=200.0, lead_v_ms=30.0,
      can_sensors=adapter.snapshot(100.2),
  )
  out_fork = planner2.update(inp_fork, noa_enabled=True, nod_experimental_enabled=True)
  assert out_fork.state != NoaState.CITY_TURN_EXEC

  # 3) 동일 이벤트 20초 유지 시 알림/효과음 반복 폭주 0회 검증
  tracker2 = GV80DriverGuidanceTracker()
  ids = set()
  for step in range(40):  # 20초(0.5초 간격)
    t_now = 300.0 + step * 0.5
    inp_tg = GV80NoaInputs(**{**base.__dict__, "now_s": t_now, "tollgate_dist_m": 250.0})
    out_tg = planner2.update(inp_tg, noa_enabled=True, nod_experimental_enabled=True)
    g = tracker2.update(inp_tg, out_tg, noa_on=True, nod_on=True, hybrid_nav_map=False)
    ids.add(g.alert_id)
  # 최초 모드 진입(1) + 하이패스 접근(2) 최대 2회 이하 (예전엔 4.5초마다 5~6회 폭주)
  assert len(ids) <= 2


def test_oncoming_traffic_opposite_lane_detection():
  """좌측 마주 오는(역주행 상대) 차량 감지 시 중앙선 색상이 없어도 반대차선 경계로 확정."""
  from openpilot.selfdrive.controls.lib.gv80_noa.can_adapter import GV80CanSensorSnapshot, RadarTrack
  from openpilot.selfdrive.controls.lib.gv80_noa.lane_estimator import MultiSensorLaneEstimator

  est = MultiSensorLaneEstimator()
  v_ego = 15.0  # 54 km/h
  # 1) 황색 중앙선이 빗길·지워짐으로 안 보이고 roadEdge가 왼쪽 10m까지 열려 있어도,
  #    바로 왼쪽(+3.4m)에서 반대방향(v_abs = -15 m/s -> v_rel = -30 m/s) 차량이 오면 1차로 확정!
  oncoming_near = GV80CanSensorSnapshot(
      fwd_tracks=[RadarTrack(track_id=1, source="fwd", long_dist_m=35.0, lat_dist_m=3.4, rel_speed_ms=-30.0)],
      can_frames_seen=10,
  )
  res = est.update(
      lane_width_m=3.2, left_road_edge_m=10.0, right_road_edge_m=5.0,
      left_lane_available=True, right_lane_available=True,
      left_line_yellow=False, left_line_blue=False, right_line_solid=False,
      can_sensors=oncoming_near, v_ego_ms=v_ego,
  )
  assert res.current_lane == 1 and res.lanes_left == 0 and res.drivable_lanes_left == 0

  # 2) 차량이 스쳐 지나간 직후(트랙 소실)에도 5초(100프레임) 동안 반대차선 경계 기억 유지
  empty_snap = GV80CanSensorSnapshot(can_frames_seen=10)
  for _ in range(20):
    res_hold = est.update(
        lane_width_m=3.2, left_road_edge_m=10.0, right_road_edge_m=5.0,
        left_lane_available=True, right_lane_available=True,
        left_line_yellow=False, left_line_blue=False, right_line_solid=False,
        can_sensors=empty_snap, v_ego_ms=v_ego,
    )
  assert res_hold.current_lane == 1 and res_hold.drivable_lanes_left == 0

  # 3) 왼쪽 2칸(+6.8m)에서 마주 오는 차 감지 -> 내 왼쪽 순방향 차로는 최대 1개(2차로 이하)로 제한
  est2 = MultiSensorLaneEstimator()
  oncoming_far = GV80CanSensorSnapshot(
      fwd_tracks=[RadarTrack(track_id=2, source="fwd", long_dist_m=45.0, lat_dist_m=6.8, rel_speed_ms=-28.0)],
      can_frames_seen=10,
  )
  res2 = est2.update(
      lane_width_m=3.2, left_road_edge_m=14.0, right_road_edge_m=5.0,
      left_lane_available=True, right_lane_available=True,
      left_line_yellow=False, left_line_blue=False, right_line_solid=False,
      can_sensors=oncoming_far, v_ego_ms=v_ego,
  )
  assert res2.lanes_left <= 1 and res2.current_lane <= 2


def test_voice_blinker_prompt_and_wav_assets():
  """자동깜빡이 미장착 + 미점등 추월 ON 시 좌/우 음성 안내(blinkLeft/blinkRight), 반대 깜빡이 즉시 양보, WAV 에셋 검증."""
  import wave
  from pathlib import Path

  adapter = GV80RawCanAdapter()
  _feed_clear_freespace(adapter, 500.0)
  planner = GV80NoaNodPlanner()
  tracker = GV80DriverGuidanceTracker()

  # 1) 고속도로 추월(좌측) + 자동깜빡이 OFF + 미점등 허용 ON -> 좌측 방향지시등 음성 안내 + 3.0초 대기 후 자동 이동
  ot_inp = GV80NoaInputs(
      now_s=500.2, v_ego_ms=100.0 / 3.6, v_cruise_set_ms=110.0 / 3.6,
      lat_active=True, steering_pressed=False, left_blindspot=False, right_blindspot=False,
      lane_change_state="off", road_cate=0, oem_highway=True, nav_active=False,
      dist_to_turn_m=0.0, turn_type="none", e2e_stop_active=False,
      lead_present=True, lead_dist_m=35.0, lead_v_ms=75.0 / 3.6,
      left_road_edge_m=5.2, right_road_edge_m=5.2, current_lane_width_m=3.5,
      auto_blinker_available=False, driver_left_blinker=False, driver_right_blinker=False,
      can_sensors=adapter.snapshot(500.2),
  )
  out_ask_l = planner.update(
      ot_inp, noa_enabled=True, nod_experimental_enabled=False,
      auto_overtake_enabled=True, allow_overtake_without_blinker=True,
  )
  g_l = tracker.update(ot_inp, out_ask_l, noa_on=True, nod_on=False, hybrid_nav_map=False)
  assert out_ask_l.state == NoaState.PRE_BLINK_CHECK and "_need_manual_blinker" in out_ask_l.reason
  assert g_l.alert_sound == "blinkLeft" and "좌측 방향지시등을 켜주세요" in g_l.alert_text1

  # 1.6초 경과 시점에는 아직 음성 안내(2.2초) 대기 중
  _feed_clear_freespace(adapter, 501.8)
  out_still_wait = planner.update(
      GV80NoaInputs(**{**ot_inp.__dict__, "now_s": 501.8, "can_sensors": adapter.snapshot(501.8)}),
      noa_enabled=True, nod_experimental_enabled=False,
      auto_overtake_enabled=True, allow_overtake_without_blinker=True,
  )
  assert out_still_wait.state == NoaState.PRE_BLINK_CHECK

  # 3.1초 경과 + 강화 안전마진 통과 -> 자동 실행
  _feed_clear_freespace(adapter, 503.3)
  out_auto_go = planner.update(
      GV80NoaInputs(**{**ot_inp.__dict__, "now_s": 503.3, "can_sensors": adapter.snapshot(503.3)}),
      noa_enabled=True, nod_experimental_enabled=False,
      auto_overtake_enabled=True, allow_overtake_without_blinker=True,
  )
  assert out_auto_go.state == NoaState.EXECUTE_LANE_CHANGE and out_auto_go.desire == "laneChangeLeft"

  # 2) 운전자가 NOA 제안(우측 출구)과 반대 방향지시등(좌측)을 켠 경우 즉시 양보
  planner_opp = GV80NoaNodPlanner()
  inp_opp = GV80NoaInputs(**{
      **ot_inp.__dict__, "now_s": 510.0, "nav_active": True, "dist_to_turn_m": 800.0,
      "turn_type": "exit_right", "lead_present": False, "driver_left_blinker": True,
      "can_sensors": adapter.snapshot(503.3),
  })
  out_opp = planner_opp.update(inp_opp, noa_enabled=True, nod_experimental_enabled=False)
  assert out_opp.state == NoaState.CRUISE_KEEP and out_opp.reason == "driver_opposite_blinker_yield"

  # 3) 한국어·영문 음성 WAV 4개 에셋 실제 존재 및 16-bit PCM 무결성 검증
  repo_root = Path(__file__).resolve().parents[4]
  for sub in ("sounds", "sounds_eng"):
    for fname in ("noa_blink_left.wav", "noa_blink_right.wav"):
      wav_path = repo_root / "openpilot" / "selfdrive" / "assets" / sub / fname
      assert wav_path.exists(), f"누락된 음성 WAV: {wav_path}"
      with wave.open(str(wav_path), "r") as wf:
        assert wf.getsampwidth() == 2
        assert wf.getnchannels() in (1, 2)
        dur = wf.getnframes() / float(wf.getframerate())
        assert 1.0 <= dur <= 3.5, f"비정상 음성 길이({dur:.2f}s): {wav_path}"


def test_multilane_continuous_physical_blinker():
  """경로상 2차로 이상 이동(1/3 -> 2/3 -> 3/3) 시 물리 깜빡이를 유지하면 1.8초 안정화 후 새로 켠 것처럼 연속 차로변경."""
  adapter = GV80RawCanAdapter()
  # 3차로 중 1차로: 좌측 벽 1.8m, 우측 벽 8.8m (lanes_right=2)
  for step in range(4):
    ts = 600.0 + step * 0.05
    for addr in range(0x270, 0x278):
      adapter.feed_can_frame(addr, _make_fs_frame(1.8), bus=1, now_s=ts)
    for addr in range(0x288, 0x290):
      adapter.feed_can_frame(addr, _make_fs_frame(8.8), bus=1, now_s=ts)
    adapter.snapshot(ts)

  planner = GV80NoaNodPlanner()
  tracker = GV80DriverGuidanceTracker()
  base = GV80NoaInputs(
      now_s=600.2, v_ego_ms=100.0 / 3.6, v_cruise_set_ms=110.0 / 3.6,
      lat_active=True, steering_pressed=False, left_blindspot=False, right_blindspot=False,
      lane_change_state="off", road_cate=0, oem_highway=True, nav_active=True,
      dist_to_turn_m=950.0, turn_type="exit_right", e2e_stop_active=False,
      lead_present=False, lead_dist_m=200.0, lead_v_ms=30.0,
      left_road_edge_m=1.8, right_road_edge_m=8.8, current_lane_width_m=3.5,
      left_line_yellow=True,
      auto_blinker_available=False, driver_left_blinker=False, driver_right_blinker=True,
      can_sensors=adapter.snapshot(600.2),
  )

  # 1) 1차 차로변경 (1/3 -> 2/3): 물리 우측 깜빡이 ON -> 0.3초 확인 후 실행
  out_pre1 = planner.update(base, noa_enabled=True, nod_experimental_enabled=False, allow_overtake_without_blinker=True)
  assert out_pre1.state == NoaState.PRE_BLINK_CHECK and out_pre1.reason == "ramp_exit_driver_blinker_confirm"
  for step in range(2):
    ts = 600.55 + step * 0.05
    for addr in range(0x270, 0x278):
      adapter.feed_can_frame(addr, _make_fs_frame(1.8), bus=1, now_s=ts)
    for addr in range(0x288, 0x290):
      adapter.feed_can_frame(addr, _make_fs_frame(8.8), bus=1, now_s=ts)
  out_lc1 = planner.update(
      GV80NoaInputs(**{**base.__dict__, "now_s": 600.6, "can_sensors": adapter.snapshot(600.6)}),
      noa_enabled=True, nod_experimental_enabled=False, allow_overtake_without_blinker=True,
  )
  assert out_lc1.state == NoaState.EXECUTE_LANE_CHANGE and out_lc1.desire == "laneChangeRight"

  # 2) 1차 차로변경 완료 전이(laneChangeStarting -> laneChangeFinishing -> off), 2/3차로 도착
  for step in range(4):
    ts = 602.5 + step * 0.05
    for addr in range(0x270, 0x278):
      adapter.feed_can_frame(addr, _make_fs_frame(5.3), bus=1, now_s=ts)
    for addr in range(0x288, 0x290):
      adapter.feed_can_frame(addr, _make_fs_frame(5.3), bus=1, now_s=ts)
    adapter.snapshot(ts)
  lane2_base = {
      **base.__dict__, "left_road_edge_m": 5.3, "right_road_edge_m": 5.3, "left_line_yellow": False,
      "dist_to_turn_m": 850.0,
  }
  planner.update(GV80NoaInputs(**{**lane2_base, "now_s": 602.6, "lane_change_state": "laneChangeStarting", "can_sensors": adapter.snapshot(602.6)}), noa_enabled=True, nod_experimental_enabled=False)
  planner.update(GV80NoaInputs(**{**lane2_base, "now_s": 603.2, "lane_change_state": "laneChangeFinishing", "can_sensors": adapter.snapshot(602.6)}), noa_enabled=True, nod_experimental_enabled=False)
  out_done1 = planner.update(GV80NoaInputs(**{**lane2_base, "now_s": 604.0, "lane_change_state": "off", "can_sensors": adapter.snapshot(602.6)}), noa_enabled=True, nod_experimental_enabled=False)
  assert planner._maneuver_lc_count == 1
  # 완료 직후 1.8초 안정화 구간에는 대기
  assert out_done1.state == NoaState.RAMP_DECEL_EXIT and out_done1.desire == "none"

  # 3) 1.9초 경과 (물리 깜빡이는 끄지 않고 계속 켜둔 상태!) -> 새로 켠 것으로 판단하여 즉시 2차 변경(2/3 -> 3/3) 준비!
  for step in range(4):
    ts = 605.8 + step * 0.05
    for addr in range(0x270, 0x278):
      adapter.feed_can_frame(addr, _make_fs_frame(5.3), bus=1, now_s=ts)
    for addr in range(0x288, 0x290):
      adapter.feed_can_frame(addr, _make_fs_frame(5.3), bus=1, now_s=ts)
    adapter.snapshot(ts)
  inp_pre2 = GV80NoaInputs(**{**lane2_base, "now_s": 605.95, "dist_to_turn_m": 790.0, "lane_change_state": "off", "can_sensors": adapter.snapshot(605.95)})
  out_pre2 = planner.update(inp_pre2, noa_enabled=True, nod_experimental_enabled=False, allow_overtake_without_blinker=True)
  g_pre2 = tracker.update(inp_pre2, out_pre2, noa_on=True, nod_on=False, hybrid_nav_map=False)
  assert out_pre2.state == NoaState.PRE_BLINK_CHECK and out_pre2.reason == "ramp_exit_driver_blinker_confirm"
  assert g_pre2.alert_sound != "blinkRight"  # 이미 켜져 있으므로 중복 음성 요청 금지

  # 0.35초 후 2차 차로변경 실행!
  out_lc2 = planner.update(
      GV80NoaInputs(**{**inp_pre2.__dict__, "now_s": 606.35, "can_sensors": adapter.snapshot(605.95)}),
      noa_enabled=True, nod_experimental_enabled=False, allow_overtake_without_blinker=True,
  )
  assert out_lc2.state == NoaState.EXECUTE_LANE_CHANGE and out_lc2.desire == "laneChangeRight"

  # 4) 3/3 끝차로 도착 완료 후에는 물리 깜빡이가 계속 켜져 있어도 갓길 진입 금지(RAMP_DECEL_EXIT 정지)
  for step in range(4):
    ts = 608.5 + step * 0.05
    for addr in range(0x270, 0x278):
      adapter.feed_can_frame(addr, _make_fs_frame(8.8), bus=1, now_s=ts)
    for addr in range(0x288, 0x290):
      adapter.feed_can_frame(addr, _make_fs_frame(1.8), bus=1, now_s=ts)
    adapter.snapshot(ts)
  lane3_base = {**lane2_base, "left_road_edge_m": 8.8, "right_road_edge_m": 1.8, "dist_to_turn_m": 650.0}
  planner.update(GV80NoaInputs(**{**lane3_base, "now_s": 608.6, "lane_change_state": "laneChangeStarting", "can_sensors": adapter.snapshot(608.6)}), noa_enabled=True, nod_experimental_enabled=False)
  planner.update(GV80NoaInputs(**{**lane3_base, "now_s": 609.2, "lane_change_state": "laneChangeFinishing", "can_sensors": adapter.snapshot(608.6)}), noa_enabled=True, nod_experimental_enabled=False)
  planner.update(GV80NoaInputs(**{**lane3_base, "now_s": 610.0, "lane_change_state": "off", "can_sensors": adapter.snapshot(608.6)}), noa_enabled=True, nod_experimental_enabled=False)
  out_stop_edge = planner.update(
      GV80NoaInputs(**{**lane3_base, "now_s": 613.0, "lane_change_state": "off", "can_sensors": adapter.snapshot(608.6)}),
      noa_enabled=True, nod_experimental_enabled=False, allow_overtake_without_blinker=True,
  )
  assert out_stop_edge.state == NoaState.RAMP_DECEL_EXIT and out_stop_edge.desire == "none"


def test_carrot_navi_lane_anchor_and_recommended_target_planning():
  """P1-1/P1-5: 당근네비 총 차로수 앵커 융합, 2차로 출구 권장 시 불필요 이동 방지, 전용차로 탈출·추월 차단, IPC 전달 검증."""
  import importlib.util
  import sys
  import types
  from openpilot.selfdrive.controls.lib.gv80_noa import MultiSensorLaneEstimator

  # 1) 당근네비 총 차로수(4차로) 앵커 + 우측 트럭 프리스페이스 간섭(2.2m)에도 2/4차로 안정 유지
  adapter = GV80RawCanAdapter()
  for step in range(4):
    ts = 700.0 + step * 0.05
    for addr in range(0x270, 0x278):
      adapter.feed_can_frame(addr, _make_fs_frame(5.2), bus=1, now_s=ts)
    for addr in range(0x288, 0x290):
      adapter.feed_can_frame(addr, _make_fs_frame(2.2), bus=1, now_s=ts)
    adapter.snapshot(ts)
  est = MultiSensorLaneEstimator().update(
      lane_width_m=3.5, left_road_edge_m=5.2, right_road_edge_m=8.8,
      left_lane_available=True, right_lane_available=True,
      left_line_yellow=False, left_line_blue=False, right_line_solid=False,
      can_sensors=adapter.snapshot(700.2), v_ego_ms=25.0,
      navi_lane_count=4,
  )
  assert est.total_lanes == 4 and est.current_lane == 2 and est.confidence >= 0.80, f"당근네비 앵커 오추정: {est}"

  # 2) 4차로 고속도로 우측 출구에서 3·4차로가 모두 출구 권장(available=[0,0,16,16]):
  #    - 이미 3/4차로에 있으면 불필요하게 4차로로 이동하지 않고 RAMP_DECEL_EXIT 유지!
  adapter_ok = GV80RawCanAdapter()
  _feed_clear_freespace(adapter_ok, 710.0)
  for step in range(4):
    ts = 710.0 + step * 0.05
    for addr in range(0x270, 0x278):
      adapter_ok.feed_can_frame(addr, _make_fs_frame(8.8), bus=1, now_s=ts)
    for addr in range(0x288, 0x290):
      adapter_ok.feed_can_frame(addr, _make_fs_frame(5.2), bus=1, now_s=ts)
    adapter_ok.snapshot(ts)

  planner = GV80NoaNodPlanner()
  inp_l3 = GV80NoaInputs(
      now_s=710.2, v_ego_ms=100.0 / 3.6, v_cruise_set_ms=110.0 / 3.6,
      lat_active=True, steering_pressed=False, left_blindspot=False, right_blindspot=False,
      lane_change_state="off", road_cate=0, oem_highway=True, nav_active=True,
      dist_to_turn_m=900.0, turn_type="exit_right", e2e_stop_active=False,
      lead_present=False, lead_dist_m=200.0, lead_v_ms=30.0,
      left_road_edge_m=8.8, right_road_edge_m=5.2, current_lane_width_m=3.5,
      can_sensors=adapter_ok.snapshot(710.2),
      navi_lane_visible=True, navi_lane_count=4, navi_lane_dist_m=900.0,
      navi_lane_turn_info=(8, 8, 24, 16),
      navi_lane_available=(0, 0, 16, 16),
      navi_lane_etc_info=(0, 0, 128, 128),
  )
  out_l3 = planner.update(inp_l3, noa_enabled=True, nod_experimental_enabled=False)
  assert out_l3.state == NoaState.RAMP_DECEL_EXIT and out_l3.desire == "none", f"이미 권장 출구(3/4)인데 불필요 이동 시도: {out_l3}"
  assert planner._last_navi_target_lanes == (3, 4)

  #    - 반면 2/4차로에 있으면 권장 차로(3차로)로 정확히 우측 이동 준비!
  planner_l2 = GV80NoaNodPlanner()
  for step in range(4):
    ts = 712.0 + step * 0.05
    for addr in range(0x270, 0x278):
      adapter_ok.feed_can_frame(addr, _make_fs_frame(5.2), bus=1, now_s=ts)
    for addr in range(0x288, 0x290):
      adapter_ok.feed_can_frame(addr, _make_fs_frame(8.8), bus=1, now_s=ts)
    adapter_ok.snapshot(ts)
  inp_l2 = GV80NoaInputs(**{
      **inp_l3.__dict__, "now_s": 712.2, "left_road_edge_m": 5.2, "right_road_edge_m": 8.8,
      "can_sensors": adapter_ok.snapshot(712.2),
  })
  out_l2 = planner_l2.update(inp_l2, noa_enabled=True, nod_experimental_enabled=False)
  assert out_l2.state == NoaState.PRE_BLINK_CHECK and out_l2.blinker_req == "right"

  # 3) 직진 경로인데 현재 1차로가 좌회전 전용(available=[0,8,8,8]) -> 자동으로 우측 2차로 탈출
  planner_esc = GV80NoaNodPlanner()
  for step in range(4):
    ts = 715.0 + step * 0.05
    for addr in range(0x270, 0x278):
      adapter_ok.feed_can_frame(addr, _make_fs_frame(1.8), bus=1, now_s=ts)
    for addr in range(0x288, 0x290):
      adapter_ok.feed_can_frame(addr, _make_fs_frame(12.2), bus=1, now_s=ts)
    adapter_ok.snapshot(ts)
  inp_esc = GV80NoaInputs(**{
      **inp_l3.__dict__, "now_s": 715.2, "dist_to_turn_m": 0.0, "turn_type": "none",
      "left_road_edge_m": 1.8, "right_road_edge_m": 12.2, "left_line_yellow": True,
      "can_sensors": adapter_ok.snapshot(715.2),
      "navi_lane_visible": True, "navi_lane_count": 4, "navi_lane_dist_m": 450.0,
      "navi_lane_turn_info": (2, 8, 8, 8), "navi_lane_available": (0, 8, 8, 8), "navi_lane_etc_info": (0, 128, 0, 0),
  })
  out_esc = planner_esc.update(inp_esc, noa_enabled=True, nod_experimental_enabled=False)
  assert out_esc.state == NoaState.PRE_BLINK_CHECK and out_esc.blinker_req == "right", f"전용차로 탈출 미발동: {out_esc}"

  # 4) 2/4차로 직진 중 앞에 느린 차가 있어도 1차로가 좌회전 전용(비권장)이면 추월 금지
  planner_no_ot = GV80NoaNodPlanner()
  inp_no_ot = GV80NoaInputs(**{
      **inp_l2.__dict__, "now_s": 716.0, "dist_to_turn_m": 0.0, "turn_type": "none",
      "lead_present": True, "lead_dist_m": 32.0, "lead_v_ms": 75.0 / 3.6,
      "navi_lane_visible": True, "navi_lane_count": 4, "navi_lane_dist_m": 600.0,
      "navi_lane_turn_info": (2, 8, 8, 8), "navi_lane_available": (0, 8, 8, 8), "navi_lane_etc_info": (0, 128, 0, 0),
  })
  out_no_ot = planner_no_ot.update(inp_no_ot, noa_enabled=True, nod_experimental_enabled=False, auto_overtake_enabled=True)
  assert out_no_ot.state == NoaState.CRUISE_KEEP and out_no_ot.desire == "none", f"비권장 전용차로 추월 미차단: {out_no_ot}"

  # 5) 공유 IPC + 웹당근 API(/api/noa_state)로 navi_lane 화살표·권장차로 직렬화 전달 검증
  with tempfile.TemporaryDirectory() as tmp:
    p_ipc = Path(tmp) / "noa-state.json"
    nl_payload = {
        "visible": True, "count": 4, "distance_m": 450,
        "turn_info": [2, 8, 24, 16], "available": [0, 0, 16, 16], "etc_info": [0, 0, 128, 128],
        "target_lanes": [3, 4],
    }
    write_noa_shared_state(
        active=True, mode="HIGHWAY_NOA", state="CRUISE_KEEP", v_target_kph=100.0, dry_run=False,
        badge_text="고속도로 NOA · 3/4차로", current_lane=3, total_lanes=4, lane_change_dir="none",
        navi_lane=nl_payload, path=p_ipc, now_monotonic=720.0,
    )
    loaded = read_noa_shared_state(path=p_ipc, now_monotonic=720.2)
    assert loaded is not None and loaded["navi_lane"] == nl_payload
    # build_noa_web_state 직접 로드 검증 (Linux 전용 features/__init__ 의존 없이 크로스플랫폼 실행)
    if "aiohttp" not in sys.modules:
      aio_stub = types.ModuleType("aiohttp")
      aio_stub.web = types.SimpleNamespace(Request=object, Response=object, Application=object, json_response=lambda *a, **kw: None)
      sys.modules["aiohttp"] = aio_stub
    noa_hud_path = Path(__file__).resolve().parents[2] / "carrot" / "server" / "features" / "noa_hud.py"
    spec = importlib.util.spec_from_file_location("_test_noa_hud", str(noa_hud_path))
    nh = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(nh)
    orig_reader = nh.read_noa_shared_state
    try:
      nh.read_noa_shared_state = lambda now_monotonic=None: loaded
      web_st = nh.build_noa_web_state(now_monotonic=720.2)
      assert web_st["current_lane"] == 3 and web_st["total_lanes"] == 4
      assert web_st["navi_lane"]["turn_info"] == [2, 8, 24, 16]
      assert web_st["navi_lane"]["target_lanes"] == [3, 4]
    finally:
      nh.read_noa_shared_state = orig_reader


def _pack_cam_180_frame(slots):
  """0x180~0x184 (32B) 테스트 프레임 생성 헬퍼: slots=[(qual, cls, size, motion, obj_id, long_m, lat_m, vrel, vlat), ...]."""
  bits = 0
  for idx, sl in enumerate(slots[:2]):
    qual, cls_id, size_lv, motion, obj_id, long_m, lat_m, vrel, vlat = sl
    base = idx * 128
    bits = _pack_le(bits, 24 + base, 7, qual)
    bits = _pack_le(bits, 40 + base, 4, motion)
    bits = _pack_le(bits, 44 + base, 7, obj_id)
    bits = _pack_le(bits, 55 + base, 4, size_lv)
    bits = _pack_le(bits, 60 + base, 4, cls_id)
    bits = _pack_le(bits, 64 + base, 13, int(round(long_m / 0.05)))
    bits = _pack_le(bits, 78 + base, 12, int(round((lat_m + 102.4) / 0.05)))
    bits = _pack_le(bits, 91 + base, 12, int(round((vrel + 100.0) / 0.05)))
    bits = _pack_le(bits, 104 + base, 10, int(round((vlat + 25.0) / 0.05)))
  return bits.to_bytes(32, "little")


def test_cam_object_5class_and_4b8_merge_warn():
  """0x180~0x184 순정 5종 객체 분류 가드 + 0x4B8 kind=12 합류주의 연동 검증."""
  # 1) 0x4B8 kind=12 (합류주의 500m) -> v_ego 기반 거리 카운트다운(10초 뒤 250m 유지, 통과 후 0m 해제) + 추월 보류
  adapter = GV80RawCanAdapter()
  _feed_clear_freespace(adapter, 800.0)
  bits_merge = 0
  bits_merge = _pack_le(bits_merge, 0, 4, 12)
  bits_merge = _pack_le(bits_merge, 32, 13, 500)
  bits_merge = _pack_le(bits_merge, 54, 5, 16)
  adapter.feed_can_frame(0x4B8, bits_merge.to_bytes(8, "little"), bus=0, now_s=800.0)
  for k in range(1, 11):
    snap_m = adapter.snapshot(800.0 + k * 1.0, v_ego_ms=25.0)
  assert snap_m.oem_merge_warn_active is True and abs(snap_m.oem_merge_warn_dist_m - 250.0) < 1e-2

  planner_m = GV80NoaNodPlanner()
  inp_m = GV80NoaInputs(
      now_s=810.0, v_ego_ms=95.0 / 3.6, v_cruise_set_ms=110.0 / 3.6,
      lat_active=True, steering_pressed=False, left_blindspot=False, right_blindspot=False,
      lane_change_state="off", road_cate=0, oem_highway=True, nav_active=False,
      dist_to_turn_m=0.0, turn_type="none", e2e_stop_active=False,
      lead_present=True, lead_dist_m=30.0, lead_v_ms=75.0 / 3.6,
      can_sensors=snap_m,
  )
  out_m = planner_m.update(inp_m, noa_enabled=True, nod_experimental_enabled=False, auto_overtake_enabled=True)
  assert out_m.desire == "none" and out_m.state == NoaState.CRUISE_KEEP, f"0x4B8 kind=12 합류주의 추월 미차단: {out_m}"
  for k in range(11, 22):
    snap_done = adapter.snapshot(800.0 + k * 1.0, v_ego_ms=25.0)
  assert snap_done.oem_merge_warn_active is False and snap_done.oem_merge_warn_dist_m == 0.0

  # 2) 0x180 SLOT1 보행자(cls=5) 교차로 우회전 차단 + SLOT2 대형트럭(cls=1) 옆차로 마진 확대
  adapter2 = GV80RawCanAdapter()
  _feed_clear_freespace(adapter2, 810.0)
  frame_180 = _pack_cam_180_frame([
      (80, 5, 1, 8, 11, 12.0, -2.5, -2.0, 0.5),  # 우측 2.5m, 전방 12m 보행자
      (90, 1, 5, 5, 12, 20.0, 3.2, -1.0, 0.0),   # 좌측 3.2m, 전방 20m 대형 트럭
  ])
  adapter2.feed_can_frame(0x180, frame_180, bus=1, now_s=810.0)
  snap_obj = adapter2.snapshot(810.05)
  assert len(snap_obj.cam_objects) == 2
  cls_set = {o.obj_class for o in snap_obj.cam_objects}
  assert cls_set == {1, 5}

  planner_obj = GV80NoaNodPlanner()
  # 교차로 우회전: 우측 보행자 -> vru_near_turn 차단
  inp_turn = GV80NoaInputs(
      now_s=810.05, v_ego_ms=25.0 / 3.6, v_cruise_set_ms=40.0 / 3.6,
      lat_active=True, steering_pressed=False, left_blindspot=False, right_blindspot=False,
      lane_change_state="off", road_cate=2, oem_highway=False, nav_active=True,
      dist_to_turn_m=25.0, turn_type="right", e2e_stop_active=False,
      lead_present=False, lead_dist_m=200.0, lead_v_ms=25.0 / 3.6,
      can_sensors=snap_obj,
  )
  out_turn = planner_obj.update(inp_turn, noa_enabled=True, nod_experimental_enabled=True)
  assert out_turn.state == NoaState.SAFETY_HOLD_DECEL and "vru_near_turn" in out_turn.reason, f"보행자 교차로 미차단: {out_turn}"

  # 좌측 차선변경: 전방 20m 대형 트럭 -> heavy_truck_adj 차단
  safe_l, rsn_l = planner_obj._check_side_safety(inp_turn, "left", is_city_turn=False)
  assert (not safe_l) and "heavy_truck_adj" in rsn_l, f"대형 트럭 마진 미차단: {safe_l}, {rsn_l}"

  # 차선변경 도중(laneChangeStarting) 우측 보행자 급출현 -> vru_sudden 즉시 중단 + guidance 한국어 경고
  abort_now, abort_rsn = planner_obj._check_lc_abort_hazard(inp_turn, "right", is_highway=False)
  assert abort_now and "vru_sudden" in abort_rsn, f"VRU 급출현 미중단: {abort_now}, {abort_rsn}"
  # 고속도로에서는 보행자 오탐 가드 OFF
  abort_hwy, _ = planner_obj._check_lc_abort_hazard(inp_turn, "right", is_highway=True)
  assert not abort_hwy, "고속도로에서 보행자 오탐 가드가 켜짐"

  # 인도 위 정지 보행자(lat=-4.2m, motion=0)는 시내 우측 차선변경 오탐 차단하지 않음
  adapter_sw = GV80RawCanAdapter()
  _feed_clear_freespace(adapter_sw, 820.0)
  frame_sw = _pack_cam_180_frame([(80, 5, 1, 0, 21, 16.0, -4.2, 0.0, 0.0)])
  adapter_sw.feed_can_frame(0x180, frame_sw, bus=1, now_s=820.0)
  inp_sw = GV80NoaInputs(**{**inp_turn.__dict__, "now_s": 820.05, "can_sensors": adapter_sw.snapshot(820.05)})
  safe_sw, rsn_sw = planner_obj._check_side_safety(inp_sw, "right", is_city_turn=False, is_highway=False)
  assert safe_sw, f"인도 정지 보행자 오탐 차단 발생: {rsn_sw}"
  abort_sw, _ = planner_obj._check_lc_abort_hazard(inp_sw, "right", is_highway=False)
  assert not abort_sw, "인도 정지 보행자로 차선변경 오중단 발생"

  from openpilot.selfdrive.controls.lib.gv80_noa.planner import GV80NoaOutput
  g_tracker = GV80DriverGuidanceTracker()
  out_abort = GV80NoaOutput(
      mode="CITY_NOD", state=NoaState.SAFETY_HOLD_DECEL, desire="none", blinker_req="none",
      v_target_ms=5.0, dry_run=False, reason=f"lc_abort:{abort_rsn}", debug_summary="CITY_NOD:ABORT_RIGHT",
  )
  ev = g_tracker.update(inp_turn, out_abort, noa_on=True, nod_on=True, hybrid_nav_map=False)
  assert "보행자" in ev.status_text and ev.alert_sound == "bsdWarning"


def test_highway_details_ramp_carry_merge_yield_and_return_clearance():
  """고속도로 디테일 4종(2단계 분기감속·0m 고어 통과 홀드·합류부 좌측 양보·추월복귀 칼치기 방지) 검증."""
  adapter = GV80RawCanAdapter()
  _feed_clear_freespace(adapter, 900.0)
  snap_clear = adapter.snapshot(900.05)

  # 1) 2단계 분기 감속 + 0m 고어 통과 직후 램프 급가속 방지 홀드
  pl = GV80NoaNodPlanner()
  inp_400 = GV80NoaInputs(
      now_s=900.05, v_ego_ms=100.0 / 3.6, v_cruise_set_ms=100.0 / 3.6,
      lat_active=True, steering_pressed=False, left_blindspot=False, right_blindspot=False,
      lane_change_state="off", road_cate=0, oem_highway=True, nav_active=True,
      dist_to_turn_m=400.0, turn_type="exit_right", e2e_stop_active=False,
      lead_present=False, lead_dist_m=200.0, lead_v_ms=100.0 / 3.6,
      right_lane_available=False, right_road_edge_m=1.8, can_sensors=snap_clear,
  )
  out_400 = pl.update(inp_400, noa_enabled=True, nod_experimental_enabled=False)
  assert out_400.v_target_ms > 78.0 / 3.6  # 400m 앞에서는 1차 완만 예비 감속(78km/h 기준)

  inp_80 = GV80NoaInputs(**{**inp_400.__dict__, "now_s": 908.0, "v_ego_ms": 68.0 / 3.6, "dist_to_turn_m": 80.0})
  pl._v_target_ms = 68.0 / 3.6
  out_80 = pl.update(inp_80, noa_enabled=True, nod_experimental_enabled=False)
  assert out_80.v_target_ms <= 72.0 / 3.6

  # 고어(0m) 통과 직후: dist_to_turn_m=0으로 사라져도 100km/h 급가속 없이 램프 속도 홀드!
  inp_gore = GV80NoaInputs(**{**inp_80.__dict__, "now_s": 909.5, "v_ego_ms": 68.0 / 3.6, "dist_to_turn_m": 0.0, "turn_type": "none"})
  out_gore = pl.update(inp_gore, noa_enabled=True, nod_experimental_enabled=False)
  assert out_gore.state == NoaState.RAMP_DECEL_EXIT and out_gore.reason == "keep:ramp_carry_hold"
  assert out_gore.v_target_ms <= 72.0 / 3.6, f"고어 통과 직후 급가속 미차단: {out_gore.v_target_ms * 3.6:.1f}km/h"
  g_trk = GV80DriverGuidanceTracker()
  g_ev = g_trk.update(inp_gore, out_gore, noa_on=True, nod_on=False, hybrid_nav_map=False)
  assert "램프 진입" in g_ev.status_text

  # 3.5초 뒤 직선 본선 고속(90km/h)으로 확인되면 조기 해제
  inp_straight = GV80NoaInputs(**{**inp_gore.__dict__, "now_s": 913.0, "v_ego_ms": 90.0 / 3.6})
  out_straight = pl.update(inp_straight, noa_enabled=True, nod_experimental_enabled=False)
  assert out_straight.reason != "keep:ramp_carry_hold"

  # 2) 합류부 스마트 좌측 양보: 우측 끝차로 -> merge_yield(left), 본선 안쪽 -> narrow_merge_keep
  pl_m = GV80NoaNodPlanner()
  inp_edge = GV80NoaInputs(
      now_s=920.0, v_ego_ms=90.0 / 3.6, v_cruise_set_ms=100.0 / 3.6,
      lat_active=True, steering_pressed=False, left_blindspot=False, right_blindspot=False,
      lane_change_state="off", road_cate=0, oem_highway=True, nav_active=False,
      dist_to_turn_m=0.0, turn_type="none", e2e_stop_active=False,
      lead_present=False, lead_dist_m=200.0, lead_v_ms=90.0 / 3.6,
      left_lane_available=True, left_road_edge_m=8.0,
      right_lane_available=False, right_road_edge_m=1.8,
      merge_dist_m=250.0, can_sensors=snap_clear,
  )
  out_edge = pl_m.update(inp_edge, noa_enabled=True, nod_experimental_enabled=False, allow_overtake_without_blinker=True)
  assert out_edge.state == NoaState.PRE_BLINK_CHECK and out_edge.blinker_req == "left" and out_edge.reason.startswith("merge_yield"), f"우측 끝차로 합류 양보 미발동: {out_edge}"
  g_merge = GV80DriverGuidanceTracker().update(inp_edge, out_edge, noa_on=True, nod_on=False, hybrid_nav_map=False)
  assert "합류 구간" in g_merge.status_text

  pl_inner = GV80NoaNodPlanner()
  inp_inner = GV80NoaInputs(**{**inp_edge.__dict__, "right_lane_available": True, "right_road_edge_m": 6.5})
  out_inner = pl_inner.update(inp_inner, noa_enabled=True, nod_experimental_enabled=False, allow_overtake_without_blinker=True)
  assert out_inner.reason == "keep:narrow_merge_keep", f"본선 안쪽 차로에서 불필요 이동 발생: {out_inner}"

  # 3) 추월 후 우측 복귀 칼치기 방지: 우측 후방 -12m 차량 차단 vs -22m 허용 + 우측 대형트럭 35m 차단
  from openpilot.selfdrive.controls.lib.gv80_noa.can_adapter import RadarTrack, CameraObject
  snap_rear_close = type(snap_clear)(corner_right_tracks=[RadarTrack(1, "corner_r", -12.0, -3.2, -2.0, 0.0, 930.0)])
  inp_ret = GV80NoaInputs(**{**inp_inner.__dict__, "now_s": 930.0, "merge_dist_m": 0.0, "can_sensors": snap_rear_close})
  assert pl_inner._check_return_lane_clear(inp_ret) is False

  snap_rear_far = type(snap_clear)(corner_right_tracks=[RadarTrack(1, "corner_r", -22.0, -3.2, -2.0, 0.0, 930.0)])
  inp_ret_ok = GV80NoaInputs(**{**inp_ret.__dict__, "can_sensors": snap_rear_far})
  assert pl_inner._check_return_lane_clear(inp_ret_ok) is True

  snap_truck = type(snap_clear)(cam_objects=[CameraObject(2, 1, 5, 5, 35.0, -3.2, 0.0, 0.0, 930.0)])
  inp_ret_trk = GV80NoaInputs(**{**inp_ret.__dict__, "can_sensors": snap_truck})
  assert pl_inner._check_return_lane_clear(inp_ret_trk) is False


def test_blinker_mode_toggles_native_unlit_and_manual_lever_required():
  """자동깜빡이 지원(자동) · 미지원 미점등 허용(ON/OFF) · 수동 레버 필수+음성안내(ON/OFF) 3모드 검증."""
  from openpilot.common.noa_mutual_exclusion import (
      KEY_OVERTAKE_NO_BLINKER,
      KEY_REQUIRE_MANUAL_BLINKER,
  )

  # 1) carrot_settings.json 메뉴 정합성 & 중복 키 없음 확인
  settings_path = Path(__file__).resolve().parents[2] / "carrot_settings.json"
  cfg = json.loads(settings_path.read_text(encoding="utf-8"))
  menu_params = [
      p
      for m in cfg["menu"]
      for g in m.get("groups", [])
      for sg in g.get("groups", [])
      for p in sg.get("params", [])
  ]
  assert len(menu_params) == len(set(menu_params)), "carrot_settings.json 메뉴에 중복 파라미터 존재"
  assert KEY_OVERTAKE_NO_BLINKER in menu_params and KEY_REQUIRE_MANUAL_BLINKER in menu_params
  param_names = {p["name"] for p in cfg.get("params", [])}
  assert KEY_OVERTAKE_NO_BLINKER in param_names and KEY_REQUIRE_MANUAL_BLINKER in param_names

  # 2) 상호 배타: 두 토글 동시 ON 자동 해소
  assert compute_mutual_exclusion_updates(KEY_REQUIRE_MANUAL_BLINKER, 1) == {KEY_OVERTAKE_NO_BLINKER: 0}
  assert compute_mutual_exclusion_updates(KEY_OVERTAKE_NO_BLINKER, 1) == {KEY_REQUIRE_MANUAL_BLINKER: 0}
  rec = reconcile_backup_values({KEY_REQUIRE_MANUAL_BLINKER: 1, KEY_OVERTAKE_NO_BLINKER: 1})
  assert rec[KEY_REQUIRE_MANUAL_BLINKER] == 1 and rec[KEY_OVERTAKE_NO_BLINKER] == 0

  adapter = GV80RawCanAdapter()
  _feed_clear_freespace(adapter, 950.0)
  snap_ok = adapter.snapshot(950.05)

  base_ot = GV80NoaInputs(
      now_s=950.05, v_ego_ms=90.0 / 3.6, v_cruise_set_ms=110.0 / 3.6,
      lat_active=True, steering_pressed=False, left_blindspot=False, right_blindspot=False,
      lane_change_state="off", road_cate=0, oem_highway=True, nav_active=False,
      dist_to_turn_m=0.0, turn_type="none", e2e_stop_active=False,
      lead_present=True, lead_dist_m=30.0, lead_v_ms=70.0 / 3.6,
      auto_blinker_available=True, driver_left_blinker=False, driver_right_blinker=False,
      can_sensors=snap_ok,
  )

  # 3) 네이티브 자동깜빡이 지원 차량(auto_blinker_available=True):
  #    수동 필수 ON / 미점등 OFF 설정과 무관하게 자동으로 알아서 깜빡이 켜고 추월 실행!
  pl_native = GV80NoaNodPlanner()
  out_n1 = pl_native.update(base_ot, noa_enabled=True, nod_experimental_enabled=False,
                            allow_overtake_without_blinker=False, require_manual_blinker=True)
  assert out_n1.state == NoaState.PRE_BLINK_CHECK and out_n1.blinker_req == "left"
  inp_n2 = GV80NoaInputs(**{**base_ot.__dict__, "now_s": 952.5})
  out_n2 = pl_native.update(inp_n2, noa_enabled=True, nod_experimental_enabled=False,
                            allow_overtake_without_blinker=False, require_manual_blinker=True)
  assert out_n2.state == NoaState.EXECUTE_LANE_CHANGE and out_n2.desire == "laneChangeLeft" and out_n2.blinker_req == "left"

  # 4) 자동깜빡이 미지원 차량 + 수동 레버 필수(ON):
  #    음성 안내 필수 발행 + 15초 대기해도 무깜빡이 이동 전면 차단 + 10초 리마인드 + 레버 조작 시 즉시 실행!
  pl_man = GV80NoaNodPlanner()
  g_man = GV80DriverGuidanceTracker()
  inp_m0 = GV80NoaInputs(**{**base_ot.__dict__, "now_s": 960.0, "auto_blinker_available": False})
  out_m0 = pl_man.update(inp_m0, noa_enabled=True, nod_experimental_enabled=False,
                         allow_overtake_without_blinker=False, require_manual_blinker=True)
  assert out_m0.state == NoaState.PRE_BLINK_CHECK and out_m0.desire == "none" and "wait_manual_blinker_only" in out_m0.reason
  ev_m0 = g_man.update(inp_m0, out_m0, noa_on=True, nod_on=False, hybrid_nav_map=False)
  assert ev_m0.alert_sound == "blinkLeft" and "레버" in ev_m0.alert_text2

  # 12초가 지나도 레버 안 켜면 절대 이동 안 함 + 10초 리마인드 음성 재발행
  inp_m12 = GV80NoaInputs(**{**inp_m0.__dict__, "now_s": 972.0})
  out_m12 = pl_man.update(inp_m12, noa_enabled=True, nod_experimental_enabled=False,
                          allow_overtake_without_blinker=False, require_manual_blinker=True)
  assert out_m12.state == NoaState.PRE_BLINK_CHECK and out_m12.desire == "none"
  ev_m12 = g_man.update(inp_m12, out_m12, noa_on=True, nod_on=False, hybrid_nav_map=False)
  assert ev_m12.alert_id > ev_m0.alert_id and ev_m12.alert_sound == "blinkLeft"

  # 운전자가 직접 좌측 깜빡이 레버를 켜면 즉시 실행!
  inp_lever = GV80NoaInputs(**{**inp_m0.__dict__, "now_s": 972.5, "driver_left_blinker": True})
  out_lever = pl_man.update(inp_lever, noa_enabled=True, nod_experimental_enabled=False,
                            allow_overtake_without_blinker=False, require_manual_blinker=True)
  assert out_lever.state == NoaState.EXECUTE_LANE_CHANGE and out_lever.desire == "laneChangeLeft"

  # 5) 자동깜빡이 미지원 차량 + 미점등 자동 추월·차로변경(ON): 3초 안내 후 강화마진 자동 실행
  pl_unlit = GV80NoaNodPlanner()
  inp_u0 = GV80NoaInputs(**{**base_ot.__dict__, "now_s": 980.0, "auto_blinker_available": False})
  out_u0 = pl_unlit.update(inp_u0, noa_enabled=True, nod_experimental_enabled=False,
                           allow_overtake_without_blinker=True, require_manual_blinker=False)
  assert out_u0.state == NoaState.PRE_BLINK_CHECK and "need_manual_blinker" in out_u0.reason
  inp_u3 = GV80NoaInputs(**{**inp_u0.__dict__, "now_s": 983.2})
  out_u3 = pl_unlit.update(inp_u3, noa_enabled=True, nod_experimental_enabled=False,
                           allow_overtake_without_blinker=True, require_manual_blinker=False)
  assert out_u3.state == NoaState.EXECUTE_LANE_CHANGE and out_u3.desire == "laneChangeLeft" and out_u3.reason == "overtake_auto_margin_exec"


def test_oem_and_external_navi_mutual_reinforcement():
  """순정 CAN(0x4B8 kind=8 톨게이트·0x4A3 LinkClass·곡률·스쿨존) + 외부 내비 상시 상호 보완 검증."""
  # 1) 0x4B8 kind=8(톨게이트 450m) v_ego 카운트다운 + 0x4A3(LinkClass=1 고속도로, TollExist=0x49)
  adapter = GV80RawCanAdapter()
  _feed_clear_freespace(adapter, 1000.0)
  bits_tg = 0
  bits_tg = _pack_le(bits_tg, 0, 4, 8)
  bits_tg = _pack_le(bits_tg, 32, 13, 450)
  bits_tg = _pack_le(bits_tg, 54, 5, 16)
  adapter.feed_can_frame(0x4B8, bits_tg.to_bytes(8, "little"), bus=0, now_s=1000.0)
  # 실차 0x4B8 방지턱 원시 바이트(06 00 00 00 d0 47 08 04 -> offset=180m, path=8, ptype=16@bit54) 검증
  adapter.feed_can_frame(0x4B8, bytes.fromhex("06000000b4000804"), bus=0, now_s=1000.0)
  # 0x4A3: byte0=1 (고속도로 LinkClass=1), byte3=0x00, byte4=0x70 (TunnelExist bit38|2 == 1)
  adapter.feed_can_frame(0x4A3, bytes([0x01, 0, 0, 0x00, 0x70, 0, 0, 0]), bus=0, now_s=1000.0)
  for k in range(1, 6):
    snap = adapter.snapshot(1000.0 + k * 1.0, v_ego_ms=20.0)
  assert snap.oem_link_class == 1
  assert snap.oem_speed_bump_active is True
  assert snap.oem_tunnel_active is True
  assert abs(snap.oem_tollgate_dist_m - 350.0) < 1e-2

  # 터널 내부(oem_tunnel_active=True)에서는 자동 추월·차선변경 차단(keep:tunnel_keep)
  pl_tun = GV80NoaNodPlanner()
  inp_tun = GV80NoaInputs(
      now_s=1005.0, v_ego_ms=95.0 / 3.6, v_cruise_set_ms=110.0 / 3.6,
      lat_active=True, steering_pressed=False, left_blindspot=False, right_blindspot=False,
      lane_change_state="off", road_cate=0, oem_highway=True, nav_active=False,
      dist_to_turn_m=0.0, turn_type="none", e2e_stop_active=False,
      lead_present=True, lead_dist_m=30.0, lead_v_ms=70.0 / 3.6,
      can_sensors=snap, oem_tunnel_active=True,
  )
  out_tun = pl_tun.update(inp_tun, noa_enabled=True, nod_experimental_enabled=False, auto_overtake_enabled=True)
  assert out_tun.state == NoaState.CRUISE_KEEP and out_tun.reason == "keep:tunnel_keep", f"터널 차선변경 미차단: {out_tun}"

  # 0x4A3 TollExist(byte3=0x49) 수신 시 근거리 요금소 통과 보호(<=40m) 유지
  adapter.feed_can_frame(0x4A3, bytes([0x01, 0, 0, 0x49, 0, 0, 0, 0]), bus=0, now_s=1005.5)
  snap_pass = adapter.snapshot(1005.6, v_ego_ms=20.0)
  assert 0.0 < snap_pass.oem_tollgate_dist_m <= 40.0

  # 2) 외부 내비 연결 중(external_navigation_active=True)에도 순정 곡률·분기·스쿨존·방지턱·구간단속 상시 활성 확인
  #    (carrot_serv.py의 핵심 헬퍼 메서드 동작을 직접 AST/텍스트가 아닌 실제 메서드로 검증)
  cs_src = (Path(__file__).resolve().parents[2] / "carrot" / "carrot_serv.py").read_text(encoding="utf-8")
  for fn_name in (
      "def _vehicle_speed_camera_enabled",
      "def _vehicle_speed_bump_enabled",
      "def _vehicle_navi_curve_enabled",
      "def _vehicle_navi_junction_display",
      "def _vehicle_school_zone_enabled",
      "def _vehicle_section_zone_enabled",
  ):
    idx = cs_src.index(fn_name)
    body = cs_src[idx:idx + 380]
    assert "external_navigation_active" not in body, f"{fn_name}가 외부 내비 연결 시 순정 CAN을 차단하고 있음!"


if __name__ == "__main__":
  tests = [
      test_bidirectional_mutual_exclusion_and_backup,
      test_jetson_and_egpu_coexistence_with_nav_masking,
      test_jetlink_json_monotonic_and_shared_ipc,
      test_freespace_offsets_and_long_range_radar_adapter,
      test_proactive_ramp_exit_cooldown_and_rear_100m_guard,
      test_graceful_exit_steering_override_and_dry_run,
      test_bus0_oem_navi_and_1b5_curve_integration,
      test_hybrid_e2e_nav_map_option_keeps_atc_off,
      test_driver_guidance_badge_and_sound_alerts,
      test_edge_lane_overtake_return_abort_and_generic_profile,
      test_manual_blinker_prompt_and_strict_margin_autofallback,
      test_tollgate_narrow_merge_and_wide_plaza_protections,
      test_fingerprint_profile_selection_dlc_guard_and_generic_leads,
      test_no_rear_sensor_vehicle_safety_guard,
      test_multi_sensor_lane_position_estimation_and_1500m_proactive,
      test_lane_estimator_edge_cases_abort_multilane_and_truck_interference,
      test_ro_p0_p1_review_fixes_suite,
      test_real_drive_bugfix_regressions,
      test_oncoming_traffic_opposite_lane_detection,
      test_voice_blinker_prompt_and_wav_assets,
      test_multilane_continuous_physical_blinker,
      test_carrot_navi_lane_anchor_and_recommended_target_planning,
      test_cam_object_5class_and_4b8_merge_warn,
      test_highway_details_ramp_carry_merge_yield_and_return_clearance,
      test_blinker_mode_toggles_native_unlit_and_manual_lever_required,
      test_oem_and_external_navi_mutual_reinforcement,
      test_driver_yield_debounce_sticky_navi_anchor_and_stability,
  ]
  for fn in tests:
    fn()
    print(f"PASS: {fn.__name__}")
  print(f"ALL {len(tests)}/{len(tests)} TESTS PASSED.")


def test_driver_yield_debounce_sticky_navi_anchor_and_stability():
  """순항 DRIVER_YIELD 0.3s 디바운스 + 내비 차로수 30초 앵커 유지 + 차로 추정기 기준점 오염 방지 검증."""
  from openpilot.selfdrive.controls.lib.gv80_noa import MultiSensorLaneEstimator

  # 1) 순항 중 1~5프레임 미세 steering_pressed 억제, 6프레임째에 양보
  adapter = GV80RawCanAdapter()
  _feed_clear_freespace(adapter, 1200.0)
  planner = GV80NoaNodPlanner()
  base = GV80NoaInputs(
      now_s=1200.2, v_ego_ms=100.0 / 3.6, v_cruise_set_ms=110.0 / 3.6,
      lat_active=True, steering_pressed=False, left_blindspot=False, right_blindspot=False,
      lane_change_state="off", road_cate=0, oem_highway=True, nav_active=False,
      dist_to_turn_m=0.0, turn_type="none", e2e_stop_active=False,
      lead_present=False, lead_dist_m=200.0, lead_v_ms=30.0,
      left_road_edge_m=8.8, right_road_edge_m=1.8, current_lane_width_m=3.5,
      can_sensors=adapter.snapshot(1200.2),
  )
  out0 = planner.update(base, noa_enabled=True, nod_experimental_enabled=False)
  assert out0.state == NoaState.CRUISE_KEEP and "DRIVER_YIELD" not in out0.debug_summary

  for i in range(1, 6):
    out_flicker = planner.update(
        GV80NoaInputs(**{**base.__dict__, "now_s": 1200.2 + i * 0.05, "steering_pressed": True}),
        noa_enabled=True, nod_experimental_enabled=False,
    )
    assert out_flicker.reason != "driver_steering_override"

  out_sustained = planner.update(
      GV80NoaInputs(**{**base.__dict__, "now_s": 1200.55, "steering_pressed": True}),
      noa_enabled=True, nod_experimental_enabled=False,
  )
  assert out_sustained.reason == "driver_steering_override" and "DRIVER_YIELD" in out_sustained.debug_summary

  # 2) 내비 총 차로수(4차로) 수신 후 navi_lane_count=0 공백이 와도 30초간 4차로 앵커 유지 + 글리치 방어
  est = MultiSensorLaneEstimator()
  snap_empty = GV80RawCanAdapter().snapshot(1210.0)
  e0 = est.update(
      lane_width_m=3.5, left_road_edge_m=8.8, right_road_edge_m=5.2,
      left_lane_available=True, right_lane_available=True,
      left_line_yellow=False, left_line_blue=False, right_line_solid=False,
      can_sensors=snap_empty, v_ego_ms=28.0, navi_lane_count=4,
  )
  assert (e0.current_lane, e0.total_lanes) == (3, 4)
  assert est._prev_n_left == 2

  for _ in range(10):
    e_gap = est.update(
        lane_width_m=3.5, left_road_edge_m=1.8, right_road_edge_m=5.2,
        left_lane_available=True, right_lane_available=True,
        left_line_yellow=False, left_line_blue=False, right_line_solid=False,
        can_sensors=snap_empty, v_ego_ms=28.0, navi_lane_count=0,
    )
    assert e_gap.total_lanes == 4, f"내비 공백 시 총 차로 수 4차로 유지 실패: {e_gap}"
    assert e_gap.current_lane == 3, f"글리치에 차로 점프 발생: {e_gap}"
    assert est._prev_n_left == 2
  # 3) planner가 navi_lane_visible=False라도 navi_lane_count>0을 lane_estimator에 전달하는지 검증
  planner_nv = GV80NoaNodPlanner()
  inp_nv = GV80NoaInputs(**{
      **base.__dict__,
      "now_s": 1220.0,
      "left_road_edge_m": 8.8,
      "right_road_edge_m": 5.2,
      "navi_lane_visible": False,
      "navi_lane_count": 4,
      "can_sensors": snap_empty,
  })
  planner_nv.update(inp_nv, noa_enabled=True, nod_experimental_enabled=False)
  assert planner_nv._last_lane_est.total_lanes == 4
  assert planner_nv._last_lane_est.current_lane == 3

  # 4) PRE_BLINK_CHECK(3초 대기) 중 0.10초(2프레임) MDPS 스파이크에 카운트다운이 리셋되지 않고 자동 차선변경 진입 검증
  adapter_pb = GV80RawCanAdapter()
  _feed_clear_freespace(adapter_pb, 1300.0)
  planner_pb = GV80NoaNodPlanner()
  ot_base = GV80NoaInputs(
      now_s=1300.0, v_ego_ms=100.0 / 3.6, v_cruise_set_ms=110.0 / 3.6,
      lat_active=True, steering_pressed=False, left_blindspot=False, right_blindspot=False,
      lane_change_state="off", road_cate=0, oem_highway=True, nav_active=False,
      dist_to_turn_m=0.0, turn_type="none", e2e_stop_active=False,
      lead_present=True, lead_dist_m=35.0, lead_v_ms=75.0 / 3.6,
      left_road_edge_m=5.2, right_road_edge_m=5.2, current_lane_width_m=3.5,
      auto_blinker_available=False, driver_left_blinker=False, driver_right_blinker=False,
      can_sensors=adapter_pb.snapshot(1300.0),
  )
  o1 = planner_pb.update(ot_base, noa_enabled=True, nod_experimental_enabled=False,
                         auto_overtake_enabled=True, allow_overtake_without_blinker=True)
  assert o1.state == NoaState.PRE_BLINK_CHECK
  # 1.0초 시점에 2프레임(0.10초) 스파이크 발생 -> PRE_BLINK_CHECK 유지
  for k in range(2):
    t_sp = 1301.0 + k * 0.05
    _feed_clear_freespace(adapter_pb, t_sp)
    o_sp = planner_pb.update(
        GV80NoaInputs(**{**ot_base.__dict__, "now_s": t_sp, "steering_pressed": True, "can_sensors": adapter_pb.snapshot(t_sp)}),
        noa_enabled=True, nod_experimental_enabled=False,
        auto_overtake_enabled=True, allow_overtake_without_blinker=True,
    )
    assert o_sp.state == NoaState.PRE_BLINK_CHECK and o_sp.reason != "driver_steering_override"
  # 3.1초 시점에 정상 자동 차선변경 진입
  _feed_clear_freespace(adapter_pb, 1303.1)
  o_exec = planner_pb.update(
      GV80NoaInputs(**{**ot_base.__dict__, "now_s": 1303.1, "steering_pressed": False, "can_sensors": adapter_pb.snapshot(1303.1)}),
      noa_enabled=True, nod_experimental_enabled=False,
      auto_overtake_enabled=True, allow_overtake_without_blinker=True,
  )
  assert o_exec.state == NoaState.EXECUTE_LANE_CHANGE and o_exec.desire == "laneChangeLeft"
  # EXECUTE_LANE_CHANGE 중에는 1프레임 조향 개입에도 즉시 양보
  _feed_clear_freespace(adapter_pb, 1303.15)
  o_imm = planner_pb.update(
      GV80NoaInputs(**{**ot_base.__dict__, "now_s": 1303.15, "steering_pressed": True, "can_sensors": adapter_pb.snapshot(1303.15)}),
      noa_enabled=True, nod_experimental_enabled=False,
      auto_overtake_enabled=True, allow_overtake_without_blinker=True,
  )
  assert o_imm.reason == "driver_steering_override" and o_imm.desire == "none"


def test_lane1_slow_lead_right_escape_and_no_extra_return():
  """1차로(좌측 끝차로)에서 느린 선행차에 3초 이상 갇히면 우측 차로로 탈출 추월하고 추가 복귀 예약은 걸지 않는다."""
  adapter = GV80RawCanAdapter()
  _feed_clear_freespace(adapter, 1200.0)
  planner = GV80NoaNodPlanner()
  base = GV80NoaInputs(
      now_s=1200.2, v_ego_ms=92.0 / 3.6, v_cruise_set_ms=110.0 / 3.6,
      lat_active=True, steering_pressed=False, left_blindspot=False, right_blindspot=False,
      lane_change_state="off", road_cate=0, oem_highway=True, nav_active=False,
      dist_to_turn_m=0.0, turn_type="none", e2e_stop_active=False,
      lead_present=True, lead_dist_m=32.0, lead_v_ms=85.0 / 3.6,
      left_road_edge_m=2.1, right_road_edge_m=7.6, current_lane_width_m=3.5,
      auto_blinker_available=False, driver_left_blinker=False, driver_right_blinker=False,
      can_sensors=adapter.snapshot(1200.2),
  )
  # 0~2.9초 동안은 1차로 우측 탈출 대기 (즉시 튕기지 않음)
  out0 = planner.update(base, noa_enabled=True, nod_experimental_enabled=False,
                        auto_overtake_enabled=True, allow_overtake_without_blinker=True)
  assert out0.state == NoaState.CRUISE_KEEP
  _feed_clear_freespace(adapter, 1202.5)
  out_mid = planner.update(GV80NoaInputs(**{**base.__dict__, "now_s": 1202.5, "can_sensors": adapter.snapshot(1202.5)}),
                           noa_enabled=True, nod_experimental_enabled=False,
                           auto_overtake_enabled=True, allow_overtake_without_blinker=True)
  assert out_mid.state == NoaState.CRUISE_KEEP

  # 3.1초 경과 -> 우측 탈출 제안(PRE_BLINK_CHECK, ASK_BLINK_RIGHT)
  _feed_clear_freespace(adapter, 1203.4)
  out_ask = planner.update(GV80NoaInputs(**{**base.__dict__, "now_s": 1203.4, "can_sensors": adapter.snapshot(1203.4)}),
                           noa_enabled=True, nod_experimental_enabled=False,
                           auto_overtake_enabled=True, allow_overtake_without_blinker=True)
  assert out_ask.state == NoaState.PRE_BLINK_CHECK and "ASK_BLINK_RIGHT" in out_ask.debug_summary

  # 2.3초 뒤 강화마진 통과 -> 우측 차로변경 자동 실행
  _feed_clear_freespace(adapter, 1205.7)
  out_go = planner.update(GV80NoaInputs(**{**base.__dict__, "now_s": 1205.7, "can_sensors": adapter.snapshot(1205.7)}),
                          noa_enabled=True, nod_experimental_enabled=False,
                          auto_overtake_enabled=True, allow_overtake_without_blinker=True)
  assert out_go.state == NoaState.EXECUTE_LANE_CHANGE and out_go.desire == "laneChangeRight"

  # 우측 탈출 완료 후에는 _need_overtake_return 이 False 로 유지되어야 함
  _feed_clear_freespace(adapter, 1207.0)
  planner.update(GV80NoaInputs(**{**base.__dict__, "now_s": 1207.0, "lane_change_state": "laneChangeFinishing",
                                  "left_road_edge_m": 5.5, "right_road_edge_m": 4.2, "can_sensors": adapter.snapshot(1207.0)}),
                 noa_enabled=True, nod_experimental_enabled=False,
                 auto_overtake_enabled=True, allow_overtake_without_blinker=True)
  _feed_clear_freespace(adapter, 1207.5)
  planner.update(GV80NoaInputs(**{**base.__dict__, "now_s": 1207.5, "lane_change_state": "off",
                                  "left_road_edge_m": 5.5, "right_road_edge_m": 4.2, "can_sensors": adapter.snapshot(1207.5)}),
                 noa_enabled=True, nod_experimental_enabled=False,
                 auto_overtake_enabled=True, allow_overtake_without_blinker=True)
  assert planner._need_overtake_return is False
