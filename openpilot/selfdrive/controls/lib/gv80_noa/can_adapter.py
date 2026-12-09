"""2022 Genesis GV80 원시 CAN 어댑터 (Bus 1 장거리 전방·코너 레이더 + Bus 0/2 차선·순정내비).

실차 검증(GV80_2022_CAN_MAP.md) 비트 레이아웃 기반:
- Bus 1 전방 레이더 32트랙 (0x210~0x21F, 32B, 0~204.75m, ±102.4m)
- Bus 1 좌/우 코너 레이더 객체 30트랙 (0x241~0x24F 좌 15 + 0x279~0x287 우 15, 24B, -102.4~+102.3m)
- Bus 1 좌/우 코너 프리스페이스 56슬롯 (0x270~0x277 좌 + 0x288~0x28F 우, 32B)
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Tuple

from openpilot.selfdrive.controls.lib.gv80_noa.corner_freespace import (
    FreespaceSideState,
    GV80CornerFreespaceParser,
)

# 2022 GV80 Bus 0 (ECAN: 순정내비/차선) & Bus 1 (ACAN: 레이더·전방카메라 융합객체)
ECAN_BUS = 0
ACAN_BUS = 1
TRACK_STALE_S = 0.50
OEM_NAVI_HOLD_S = 8.0
LANE_POLY_STALE_S = 0.50

# Bus 1 0x180~0x184 순정 5종 객체 분류 코드 (gv80_all_can_spec.md 실차 검증)
CAM_CLASS_HEAVY = 1       # 대형차(트럭·버스)
CAM_CLASS_CAR = 2         # 승용차
CAM_CLASS_BIKE = 3        # 자전거·전동킥보드
CAM_CLASS_MOTO = 4        # 오토바이
CAM_CLASS_PEDESTRIAN = 5  # 보행자(사람)
CAM_TWO_WHEELER_CLASSES = (CAM_CLASS_BIKE, CAM_CLASS_MOTO)
CAM_VRU_CLASSES = (CAM_CLASS_BIKE, CAM_CLASS_MOTO, CAM_CLASS_PEDESTRIAN)
MERGE_WARN_MAX_HOLD_S = 45.0

# 좌측이 +가 되도록 부호 규약 통일 (실차 로그에서 필요 시 -1.0으로 1줄 조정)
CORNER_LAT_SIGN = 1.0
FWD_LAT_SIGN = 1.0


def _extract_le(data: bytes, start_bit: int, length: int, signed: bool) -> int:
  val = int.from_bytes(data, "little")
  mask = (1 << length) - 1
  raw = (val >> start_bit) & mask
  if signed and (raw & (1 << (length - 1))):
    raw -= (1 << length)
  return raw


@dataclass(frozen=True)
class RadarTrack:
  track_id: int
  source: str           # "fwd" | "corner_l" | "corner_r"
  long_dist_m: float    # +전방, -후방
  lat_dist_m: float     # +좌측, -우측
  rel_speed_ms: float   # 상대 종속도 (m/s, 양수=자차보다 빠름/후방 접근, 음수=자차보다 느림/전방 접근)
  lat_speed_ms: float = 0.0
  updated_s: float = 0.0


@dataclass(frozen=True)
class CameraObject:
  """Bus 1 0x180~0x184 전방카메라+레이더 융합 객체 (5종 분류 + 크기·이동상태)."""
  obj_id: int
  obj_class: int        # 1=대형차, 2=승용차, 3=자전거/킥보드, 4=오토바이, 5=보행자
  size_level: int       # 1=소형/사람 ~ 6=특대형 버스·트레일러
  motion_state: int     # 2=정지/서행, 5=주행중, 8/9=교차·횡단
  long_dist_m: float    # +전방 (m)
  lat_dist_m: float     # +좌측, -우측 (m)
  rel_speed_ms: float   # 상대 종속도 (m/s)
  lat_speed_ms: float = 0.0
  updated_s: float = 0.0


@dataclass
class GV80CanSensorSnapshot:
  left_fs: FreespaceSideState = field(default_factory=FreespaceSideState)
  right_fs: FreespaceSideState = field(default_factory=FreespaceSideState)
  fwd_tracks: List[RadarTrack] = field(default_factory=list)
  corner_left_tracks: List[RadarTrack] = field(default_factory=list)
  corner_right_tracks: List[RadarTrack] = field(default_factory=list)
  cam_objects: List[CameraObject] = field(default_factory=list)
  # Bus 0 순정 차선(0x1B5) & 순정 내비(0x4B0/0x4B8)
  oem_lane_curvature: float = 0.0
  oem_lane_valid: bool = False
  oem_ramp_active: bool = False
  oem_ramp_dist_m: float = 0.0
  oem_school_zone_active: bool = False
  oem_speed_bump_active: bool = False
  oem_merge_warn_active: bool = False
  oem_merge_warn_dist_m: float = 0.0
  oem_tollgate_dist_m: float = 0.0
  oem_link_class: int = -1  # 0x4A3 LinkClass (-1=미수신, 0=시내, 1=고속도로, 2=IC/JC, 3=JC, 5=국도)
  oem_tunnel_active: bool = False  # 0x4A3 TunnelExist(38|2@1+) > 0 (경로 ON/OFF 무관 상시)
  can_frames_seen: int = 0
  profile_name: str = "generic"


class CanRadarProfile:
  """타 차종 공용화 확장을 위한 CAN 레이더·순정신호 프로파일 인터페이스."""
  name: str = "generic"

  def handles_frame(self, addr: int, bus: int) -> bool:
    return False


class HyundaiCanFdRadarProfile(CanRadarProfile):
  """현대·기아·제네시스 CAN-FD 전방위 레이더(0x210~0x21F, 0x241~0x28F) + Bus 0(0x1B5/0x4B0/0x4B8) 프로파일."""
  name: str = "hyundai_canfd"

  def handles_frame(self, addr: int, bus: int) -> bool:
    if bus == ECAN_BUS:
      return addr in (0x1B5, 0x4A3, 0x4B0, 0x4B8)
    if bus == ACAN_BUS:
      return (
          (0x180 <= addr <= 0x184)
          or (0x210 <= addr <= 0x21F)
          or (0x241 <= addr <= 0x24F)
          or (0x270 <= addr <= 0x28F)
      )
    return False


class GenericCanRadarProfile(CanRadarProfile):
  """코너 레이더 원시 CAN이 없는 타 차종용 공용 폴백 프로파일 (radarState + carState + modelV2 기반)."""
  name: str = "generic"


_HYUNDAI_CANFD_BRANDS = ("HYUNDAI", "KIA", "GENESIS")
_HYUNDAI_CANFD_HINTS = (
    "CANFD", "GV80", "GV70", "GV60", "G80", "G90", "IONIQ", "EV6", "EV9",
    "SORENTO", "CARNIVAL", "SANTA_FE", "TUCSON", "SPORTAGE", "K5", "K8",
    "PALISADE", "STARIA", "NIRO", "KONA", "SONATA", "GRANDEUR",
)


def select_can_radar_profile(fingerprint: str = "") -> CanRadarProfile:
  """차량 fingerprint 기반으로 가장 안전한 CAN 레이더 프로파일을 자동 선택.

  - 현대·기아·제네시스 CAN-FD 계열: HyundaiCanFdRadarProfile (엄격한 DLC 길이 검증 포함)
  - 그 외 모든 브랜드(토요타·테슬라·혼다 등) 및 구형 CAN: GenericCanRadarProfile (오파싱 0%)
  """
  fp = str(fingerprint or "").upper()
  if not fp:
    return GenericCanRadarProfile()
  is_hkg = any(b in fp for b in _HYUNDAI_CANFD_BRANDS)
  is_canfd = any(h in fp for h in _HYUNDAI_CANFD_HINTS)
  if is_hkg and is_canfd:
    return HyundaiCanFdRadarProfile()
  return GenericCanRadarProfile()


class GV80RawCanAdapter:
  """sm['can'] 패킷 스트림에서 차종 프로파일에 따라 장거리 전방/코너 레이더, 프리스페이스, 순정 차선/내비를 추출."""

  def __init__(self, wall_block_thresh_m: float = 2.2, profile: CanRadarProfile | None = None) -> None:
    self.profile: CanRadarProfile = profile or HyundaiCanFdRadarProfile()
    self.freespace = GV80CornerFreespaceParser(wall_block_thresh_m=wall_block_thresh_m)
    self._fwd_slots: Dict[Tuple[int, int], RadarTrack] = {}
    self._corner_left_slots: Dict[int, RadarTrack] = {}
    self._corner_right_slots: Dict[int, RadarTrack] = {}
    self._cam_obj_slots: Dict[Tuple[int, int], CameraObject] = {}
    self._frames_seen: int = 0
    self._oem_lane_curv: float = 0.0
    self._oem_lane_ts: float = 0.0
    self._oem_ramp_dist_m: float = 0.0
    self._oem_ramp_ts: float = 0.0
    self._oem_school_ts: float = 0.0
    self._oem_bump_ts: float = 0.0
    self._oem_merge_warn_ts: float = 0.0
    self._oem_merge_warn_last_t: float = 0.0
    self._oem_merge_warn_dist_m: float = 0.0
    self._oem_tollgate_ts: float = 0.0
    self._oem_tollgate_last_t: float = 0.0
    self._oem_tollgate_dist_m: float = 0.0
    self._oem_link_class: int = -1
    self._oem_link_ts: float = 0.0
    self._oem_tunnel_active: bool = False
    self._oem_tunnel_ts: float = 0.0

  def _parse_cam_object_frame(self, addr: int, data: bytes, now_s: float) -> None:
    """Bus 1 0x180~0x184 (32B, 33Hz): 메시지당 2슬롯(+0, +128bit) 순정 5종 객체 분류 파싱."""
    if len(data) != 32:
      return
    for slot_idx, base in ((0, 0), (1, 128)):
      key = (addr, slot_idx)
      qual = _extract_le(data, 24 + base, 7, signed=False)
      if qual == 0:
        self._cam_obj_slots.pop(key, None)
        continue
      obj_class = _extract_le(data, 60 + base, 4, signed=False)
      long_dist = _extract_le(data, 64 + base, 13, signed=False) * 0.05
      if not (1 <= obj_class <= 5) or long_dist <= 0.1 or long_dist >= 250.0:
        self._cam_obj_slots.pop(key, None)
        continue
      motion_state = _extract_le(data, 40 + base, 4, signed=False)
      obj_id = _extract_le(data, 44 + base, 7, signed=False)
      size_level = _extract_le(data, 55 + base, 4, signed=False)
      lat_dist = (_extract_le(data, 78 + base, 12, signed=False) * 0.05 - 102.4) * FWD_LAT_SIGN
      rel_speed = _extract_le(data, 91 + base, 12, signed=False) * 0.05 - 100.0
      lat_speed = _extract_le(data, 104 + base, 10, signed=False) * 0.05 - 25.0
      self._cam_obj_slots[key] = CameraObject(
          obj_id=obj_id,
          obj_class=obj_class,
          size_level=size_level,
          motion_state=motion_state,
          long_dist_m=long_dist,
          lat_dist_m=lat_dist,
          rel_speed_ms=rel_speed,
          lat_speed_ms=lat_speed,
          updated_s=now_s,
      )

  def _parse_fwd_track_frame(self, addr: int, data: bytes, now_s: float) -> None:
    if len(data) != 32:
      return
    slot_specs = (
        (0, 5, 64, 76, 88, 104),
        (1, 21, 192, 204, 216, 232),
    )
    for slot_idx, valid_byte, b_long, b_lat, b_vrel, b_vlat in slot_specs:
      key = (addr, slot_idx)
      valid_cnt = data[valid_byte]
      long_dist = _extract_le(data, b_long, 12, signed=False) * 0.05
      if valid_cnt <= 10 or long_dist <= 0.1 or long_dist >= 204.5:
        self._fwd_slots.pop(key, None)
        continue
      lat_dist = _extract_le(data, b_lat, 12, signed=True) * 0.05 * FWD_LAT_SIGN
      rel_speed = _extract_le(data, b_vrel, 14, signed=True) * 0.01
      lat_speed = _extract_le(data, b_vlat, 13, signed=True) * 0.01
      self._fwd_slots[key] = RadarTrack(
          track_id=(addr - 0x210) * 2 + slot_idx,
          source="fwd",
          long_dist_m=long_dist,
          lat_dist_m=lat_dist,
          rel_speed_ms=rel_speed,
          lat_speed_ms=lat_speed,
          updated_s=now_s,
      )

  def _parse_corner_track_frame(self, addr: int, data: bytes, now_s: float, is_left: bool) -> None:
    if len(data) != 24:
      return
    target = self._corner_left_slots if is_left else self._corner_right_slots
    obj_id = _extract_le(data, 24, 7, signed=False)
    long_dist = _extract_le(data, 64, 11, signed=True) * 0.1
    lat_dist = _extract_le(data, 75, 12, signed=True) * 0.05 * CORNER_LAT_SIGN
    # 빈 슬롯(OBJECT_ID==0 또는 실측 빈 패턴 LONG=-0.10m, LAT=0.00m / 경계값) 즉시 제거
    if obj_id == 0 or (abs(long_dist) <= 0.15 and abs(lat_dist) <= 0.10):
      target.pop(addr, None)
      return
    if long_dist <= -102.3 or long_dist >= 102.2:
      target.pop(addr, None)
      return
    rel_speed = _extract_le(data, 87, 11, signed=True) * 0.1
    target[addr] = RadarTrack(
        track_id=obj_id if obj_id > 0 else addr,
        source="corner_l" if is_left else "corner_r",
        long_dist_m=long_dist,
        lat_dist_m=lat_dist,
        rel_speed_ms=rel_speed,
        lat_speed_ms=0.0,
        updated_s=now_s,
    )

  def _parse_bus0_frame(self, addr: int, data: bytes, now_s: float) -> None:
    # 0x1B5 CCNC_0x1B5 (32B, 20Hz): 전방 차선 다항식 곡률
    if addr == 0x1B5 and len(data) == 32:
      left_qual = _extract_le(data, 24, 3, signed=False)
      right_qual = _extract_le(data, 96, 3, signed=False)
      curvs = []
      if left_qual >= 2:
        curvs.append(_extract_le(data, 64, 16, signed=True) * 1e-6)
      if right_qual >= 2:
        curvs.append(_extract_le(data, 128, 16, signed=True) * 1e-6)
      if curvs:
        self._oem_lane_curv = sum(curvs) / len(curvs)
        self._oem_lane_ts = now_s
    # 0x4A3 HDA_INFO_4A3 (8B, 1~5Hz): LinkClass(0|3) + TollExist(30|2) + TunnelExist(38|2)
    elif addr == 0x4A3 and len(data) == 8:
      self._oem_link_class = int(data[0] & 0x07)
      self._oem_link_ts = now_s
      if ((data[3] >> 6) & 0x03) > 0:
        self._oem_tollgate_ts = now_s
        self._oem_tollgate_last_t = now_s
        self._oem_tollgate_dist_m = min(self._oem_tollgate_dist_m, 40.0) if self._oem_tollgate_dist_m > 0.0 else 40.0
      self._oem_tunnel_active = ((data[4] >> 6) & 0x03) > 0
      self._oem_tunnel_ts = now_s
    # 0x4B0 NEW_MSG_4B0: 2022 GV80 실차 고속도로 직진 본선에서 24.4% 오탐 확인됨 -> 단독 램프 감속 트리거 비활성화
    # (램프/출구 감속은 신뢰도 높은 당근내비 xTurnInfo·순정내비 vehicleNaviJunction만 사용)
    elif addr == 0x4B0 and len(data) == 8:
      pass
    # 0x4B8 NEW_MSG_4B8 (8B, ADASIS v2 PROLONG):
    # PROFILE_TYPE(54|5@1+) == 16, kind = data[0] & 0xF, offset = 32|13@1+ (m)
    # kind=6(방지턱), kind=8(톨게이트·하이패스), kind=9(스쿨존), kind=12(고속도로·대교 합류주의)
    elif addr == 0x4B8 and len(data) == 8:
      ptype = _extract_le(data, 54, 5, signed=False)
      if ptype == 16:
        kind = data[0] & 0x0F
        offset_m = _extract_le(data, 32, 13, signed=False)
        if kind == 6 and 0 < offset_m <= 300:
          self._oem_bump_ts = now_s
        elif kind == 8 and 0 < offset_m <= 600:
          self._oem_tollgate_ts = now_s
          self._oem_tollgate_last_t = now_s
          self._oem_tollgate_dist_m = float(offset_m)
        elif kind == 9 and 0 < offset_m <= 400:
          self._oem_school_ts = now_s
        elif kind == 12 and 0 < offset_m <= 600:
          self._oem_merge_warn_ts = now_s
          self._oem_merge_warn_last_t = now_s
          self._oem_merge_warn_dist_m = float(offset_m)

  def feed_generic_radar_leads(self, leads_left: Iterable, leads_right: Iterable, now_s: float) -> None:
    """타 브랜드·구형 CAN 차량용: 표준 radarState.leadsLeft/leadsRight를 공용 옆 차로 트랙으로 매핑."""
    if self._frames_seen > 0:
      return
    self._corner_left_slots.clear()
    self._corner_right_slots.clear()
    for idx, lead in enumerate(leads_left or ()):
      if not getattr(lead, "status", False):
        continue
      d_rel = float(getattr(lead, "dRel", 0.0))
      y_rel = float(getattr(lead, "yRel", 3.2)) or 3.2
      v_rel = float(getattr(lead, "vRel", 0.0))
      self._corner_left_slots[idx] = RadarTrack(
          track_id=idx + 1, source="radar_state_l",
          long_dist_m=d_rel, lat_dist_m=abs(y_rel), rel_speed_ms=v_rel, updated_s=now_s,
      )
    for idx, lead in enumerate(leads_right or ()):
      if not getattr(lead, "status", False):
        continue
      d_rel = float(getattr(lead, "dRel", 0.0))
      y_rel = float(getattr(lead, "yRel", -3.2)) or -3.2
      v_rel = float(getattr(lead, "vRel", 0.0))
      self._corner_right_slots[idx] = RadarTrack(
          track_id=idx + 1, source="radar_state_r",
          long_dist_m=d_rel, lat_dist_m=-abs(y_rel), rel_speed_ms=v_rel, updated_s=now_s,
      )

  def feed_can_frame(self, addr: int, data: bytes, bus: int, now_s: float) -> None:
    if not self.profile.handles_frame(addr, bus):
      return
    if bus == ECAN_BUS:
      if addr in (0x1B5, 0x4A3, 0x4B0, 0x4B8):
        self._parse_bus0_frame(addr, data, now_s)
      return
    if bus != ACAN_BUS:
      return
    if 0x180 <= addr <= 0x184 and len(data) == 32:
      self._frames_seen += 1
      self._parse_cam_object_frame(addr, data, now_s)
    elif (0x270 <= addr <= 0x277 or 0x288 <= addr <= 0x28F) and len(data) == 32:
      self._frames_seen += 1
      self.freespace.update_can_frame(addr, data, now_s)
    elif 0x210 <= addr <= 0x21F and len(data) == 32:
      self._frames_seen += 1
      self._parse_fwd_track_frame(addr, data, now_s)
    elif 0x241 <= addr <= 0x24F and len(data) == 24:
      self._frames_seen += 1
      self._parse_corner_track_frame(addr, data, now_s, is_left=True)
    elif 0x279 <= addr <= 0x287 and len(data) == 24:
      self._frames_seen += 1
      self._parse_corner_track_frame(addr, data, now_s, is_left=False)

  def feed_can_messages(self, can_msgs: Iterable, now_s: float) -> None:
    """SubMaster['can'] 메시지 리스트(capnp CanData 배열) 일괄 처리."""
    for msg in can_msgs:
      dat = getattr(msg, "dat", None)
      if dat is None:
        continue
      self.feed_can_frame(int(msg.address), bytes(dat), int(msg.src), now_s)

  def _prune_stale(self, now_s: float) -> None:
    for store in (self._fwd_slots, self._corner_left_slots, self._corner_right_slots, self._cam_obj_slots):
      stale_keys = [k for k, v in store.items() if (now_s - v.updated_s) > TRACK_STALE_S]
      for k in stale_keys:
        del store[k]

  def snapshot(self, now_s: float, v_ego_ms: float = 0.0) -> GV80CanSensorSnapshot:
    self._prune_stale(now_s)
    left_fs, right_fs = self.freespace.get_states(now_s)
    lane_valid = self._oem_lane_ts > 0.0 and (now_s - self._oem_lane_ts) <= LANE_POLY_STALE_S
    ramp_active = self._oem_ramp_ts > 0.0 and (now_s - self._oem_ramp_ts) <= OEM_NAVI_HOLD_S
    school_active = self._oem_school_ts > 0.0 and (now_s - self._oem_school_ts) <= OEM_NAVI_HOLD_S
    bump_active = self._oem_bump_ts > 0.0 and (now_s - self._oem_bump_ts) <= OEM_NAVI_HOLD_S
    # 0x4B8 kind=12 합류주의는 500~600m 전 1회성 버스트이므로 v_ego 기반 거리 카운트다운으로 합류 통과까지 유지
    if self._oem_merge_warn_ts > 0.0 and self._oem_merge_warn_dist_m > 0.0:
      if v_ego_ms > 0.5 and self._oem_merge_warn_last_t > 0.0:
        dt_m = max(0.0, min(1.0, now_s - self._oem_merge_warn_last_t))
        self._oem_merge_warn_dist_m = max(0.0, self._oem_merge_warn_dist_m - v_ego_ms * dt_m)
      self._oem_merge_warn_last_t = now_s
    merge_warn_active = (
        self._oem_merge_warn_ts > 0.0
        and self._oem_merge_warn_dist_m > 0.0
        and (now_s - self._oem_merge_warn_ts) <= MERGE_WARN_MAX_HOLD_S
    )
    if not merge_warn_active:
      self._oem_merge_warn_dist_m = 0.0
    # 0x4B8 kind=8(톨게이트 600m) + 0x4A3 TollExist 역시 v_ego 기반 카운트다운으로 외부 내비 톨게이트 누락 상시 보강
    if self._oem_tollgate_ts > 0.0 and self._oem_tollgate_dist_m > 0.0:
      if v_ego_ms > 0.5 and self._oem_tollgate_last_t > 0.0:
        dt_t = max(0.0, min(1.0, now_s - self._oem_tollgate_last_t))
        self._oem_tollgate_dist_m = max(0.0, self._oem_tollgate_dist_m - v_ego_ms * dt_t)
      self._oem_tollgate_last_t = now_s
    tollgate_active = (
        self._oem_tollgate_ts > 0.0
        and self._oem_tollgate_dist_m > 0.0
        and (now_s - self._oem_tollgate_ts) <= MERGE_WARN_MAX_HOLD_S
    )
    if not tollgate_active:
      self._oem_tollgate_dist_m = 0.0
    link_valid = self._oem_link_ts > 0.0 and (now_s - self._oem_link_ts) <= OEM_NAVI_HOLD_S
    tunnel_active = (
        self._oem_tunnel_active
        and self._oem_tunnel_ts > 0.0
        and (now_s - self._oem_tunnel_ts) <= OEM_NAVI_HOLD_S
    )
    return GV80CanSensorSnapshot(
        left_fs=left_fs,
        right_fs=right_fs,
        fwd_tracks=list(self._fwd_slots.values()),
        corner_left_tracks=list(self._corner_left_slots.values()),
        corner_right_tracks=list(self._corner_right_slots.values()),
        cam_objects=list(self._cam_obj_slots.values()),
        oem_lane_curvature=self._oem_lane_curv if lane_valid else 0.0,
        oem_lane_valid=lane_valid,
        oem_ramp_active=ramp_active,
        oem_ramp_dist_m=self._oem_ramp_dist_m if ramp_active else 0.0,
        oem_school_zone_active=school_active,
        oem_speed_bump_active=bump_active,
        oem_merge_warn_active=merge_warn_active,
        oem_merge_warn_dist_m=self._oem_merge_warn_dist_m if merge_warn_active else 0.0,
        oem_tollgate_dist_m=self._oem_tollgate_dist_m if tollgate_active else 0.0,
        oem_link_class=self._oem_link_class if link_valid else -1,
        oem_tunnel_active=tunnel_active,
        can_frames_seen=self._frames_seen,
        profile_name=self.profile.name if self._frames_seen > 0 else "generic",
    )
