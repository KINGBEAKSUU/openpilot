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

# 2022 GV80 Bus 1 (ACAN)
ACAN_BUS = 1
TRACK_STALE_S = 0.50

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


@dataclass
class GV80CanSensorSnapshot:
  left_fs: FreespaceSideState = field(default_factory=FreespaceSideState)
  right_fs: FreespaceSideState = field(default_factory=FreespaceSideState)
  fwd_tracks: List[RadarTrack] = field(default_factory=list)
  corner_left_tracks: List[RadarTrack] = field(default_factory=list)
  corner_right_tracks: List[RadarTrack] = field(default_factory=list)
  can_frames_seen: int = 0


class GV80RawCanAdapter:
  """sm['can'] 패킷 스트림에서 GV80 장거리 전방/코너 레이더와 프리스페이스를 추출."""

  def __init__(self, wall_block_thresh_m: float = 2.2) -> None:
    self.freespace = GV80CornerFreespaceParser(wall_block_thresh_m=wall_block_thresh_m)
    self._fwd_slots: Dict[Tuple[int, int], RadarTrack] = {}
    self._corner_left_slots: Dict[int, RadarTrack] = {}
    self._corner_right_slots: Dict[int, RadarTrack] = {}
    self._frames_seen: int = 0

  def _parse_fwd_track_frame(self, addr: int, data: bytes, now_s: float) -> None:
    if len(data) < 32:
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
    if len(data) < 16:
      return
    target = self._corner_left_slots if is_left else self._corner_right_slots
    obj_id = _extract_le(data, 24, 7, signed=False)
    long_dist = _extract_le(data, 64, 11, signed=True) * 0.1
    if obj_id == 0 and abs(long_dist) < 0.05:
      target.pop(addr, None)
      return
    # 빈 슬롯 센티넬(LONG_DIST 최대/최소 경계) 제외
    if long_dist <= -102.3 or long_dist >= 102.2:
      target.pop(addr, None)
      return
    lat_dist = _extract_le(data, 75, 12, signed=True) * 0.05 * CORNER_LAT_SIGN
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

  def feed_can_frame(self, addr: int, data: bytes, bus: int, now_s: float) -> None:
    if bus != ACAN_BUS:
      return
    self._frames_seen += 1
    if 0x270 <= addr <= 0x277 or 0x288 <= addr <= 0x28F:
      self.freespace.update_can_frame(addr, data, now_s)
    elif 0x210 <= addr <= 0x21F:
      self._parse_fwd_track_frame(addr, data, now_s)
    elif 0x241 <= addr <= 0x24F:
      self._parse_corner_track_frame(addr, data, now_s, is_left=True)
    elif 0x279 <= addr <= 0x287:
      self._parse_corner_track_frame(addr, data, now_s, is_left=False)

  def feed_can_messages(self, can_msgs: Iterable, now_s: float) -> None:
    """SubMaster['can'] 메시지 리스트(capnp CanData 배열) 일괄 처리."""
    for msg in can_msgs:
      dat = getattr(msg, "dat", None)
      if dat is None:
        continue
      self.feed_can_frame(int(msg.address), bytes(dat), int(msg.src), now_s)

  def _prune_stale(self, now_s: float) -> None:
    for store in (self._fwd_slots, self._corner_left_slots, self._corner_right_slots):
      stale_keys = [k for k, v in store.items() if (now_s - v.updated_s) > TRACK_STALE_S]
      for k in stale_keys:
        del store[k]

  def snapshot(self, now_s: float) -> GV80CanSensorSnapshot:
    self._prune_stale(now_s)
    left_fs, right_fs = self.freespace.get_states(now_s)
    return GV80CanSensorSnapshot(
        left_fs=left_fs,
        right_fs=right_fs,
        fwd_tracks=list(self._fwd_slots.values()),
        corner_left_tracks=list(self._corner_left_slots.values()),
        corner_right_tracks=list(self._corner_right_slots.values()),
        can_frames_seen=self._frames_seen,
    )
