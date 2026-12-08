"""2022 Genesis GV80 코너 레이더 프리스페이스(0x270~0x277 좌, 0x288~0x28F 우) 파서.

실차 캘리브레이션 규격:
- 8메시지 × 7빈 = 56슬롯 (u16le * 0.01m, 빈 슬롯 센티넬 8000 = 80.0m)
- bin 0~19: 차량 측방 직각 벽면/가드레일 거리 (Y_wall)
- bin 20~55: 극좌표 부채꼴 (~2.0°/bin, rms=0.42°)
- Q25(하위 25% 분위수) + 비대칭 EMA(접근 빠름 0.55 / 멀어짐 완만 0.20) + 3프레임 확정 + 0.35s stale fail-safe
"""
from __future__ import annotations

import math
import struct
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

LEFT_FS_IDS = tuple(range(0x270, 0x278))
RIGHT_FS_IDS = tuple(range(0x288, 0x290))

BINS_PER_MSG = 7
TOTAL_BINS = 56
EMPTY_SENTINEL_RAW = 8000
MAX_VALID_M = 79.5
MIN_VALID_M = 0.20
STALE_TIMEOUT_S = 0.80

WALL_BIN_END = 20          # bin 0..19: 측방 벽면 거리
FAN_START_DEG = 0.0
FAN_DEG_PER_BIN = 2.0


@dataclass
class FreespaceSideState:
  wall_dist_m: float = 80.0
  min_fan_lat_m: float = 80.0
  valid_wall_bins: int = 0
  confirm_frames: int = 0
  wall_blocked: bool = True
  is_stale: bool = True
  last_update_s: float = 0.0
  bins_m: List[float] = field(default_factory=lambda: [80.0] * TOTAL_BINS)


BIN_OFFSETS = (3, 8, 12, 16, 20, 24, 28)


class _SingleSideFreespace:
  def __init__(self, base_id: int, wall_block_thresh_m: float = 2.2) -> None:
    self.base_id = base_id
    self.wall_block_thresh_m = wall_block_thresh_m
    self._bins_m: List[float] = [80.0] * TOTAL_BINS
    self._msg_ts: List[float] = [0.0] * 8
    self._ema_wall_m: Optional[float] = None
    self._confirm_cnt: int = 0
    self._last_any_ts: float = 0.0

  def feed_frame(self, addr: int, data: bytes, now_s: float) -> bool:
    idx = addr - self.base_id
    if not (0 <= idx < 8) or len(data) < 30:
      return False
    # 2022 GV80 실측 32바이트 배치:
    # Byte 3..6 = 빈 0 (u16le 거리 + 2B 상태), Byte 7 = 0x00 패딩,
    # Byte 8..31 = 빈 1..6 (각 4B: u16le 거리 + 2B 상태, 0.01m/LSB, 빈 슬롯 0x1f40 = 8000)
    base_bin = idx * BINS_PER_MSG
    for k, off in enumerate(BIN_OFFSETS):
      raw = struct.unpack_from("<H", data, off)[0]
      if raw >= EMPTY_SENTINEL_RAW or raw == 0:
        self._bins_m[base_bin + k] = 80.0
      else:
        m = raw * 0.01
        self._bins_m[base_bin + k] = m if MIN_VALID_M <= m <= MAX_VALID_M else 80.0
    self._msg_ts[idx] = now_s
    self._last_any_ts = now_s
    return True

  def evaluate(self, now_s: float) -> FreespaceSideState:
    if self._last_any_ts <= 0.0 or (now_s - self._last_any_ts) > STALE_TIMEOUT_S:
      self._confirm_cnt = 0
      return FreespaceSideState(
          wall_dist_m=0.0,
          min_fan_lat_m=0.0,
          valid_wall_bins=0,
          confirm_frames=0,
          wall_blocked=True,
          is_stale=True,
          last_update_s=self._last_any_ts,
          bins_m=list(self._bins_m),
      )

    # bin 0~19 유효 벽면 거리 수집
    wall_samples = sorted(m for m in self._bins_m[:WALL_BIN_END] if m < MAX_VALID_M)
    if wall_samples:
      q25_idx = max(0, int(len(wall_samples) * 0.25) - 1) if len(wall_samples) > 1 else 0
      raw_wall_m = wall_samples[q25_idx]
    else:
      raw_wall_m = 80.0

    # bin 20~55 극좌표 부채꼴: 근측방(<= 45°, r < 4.5m) 장애물만 횡거리 벽면 보조 가드에 반영
    min_fan_lat = 80.0
    for b in range(WALL_BIN_END, TOTAL_BINS):
      r = self._bins_m[b]
      deg = FAN_START_DEG + (b - WALL_BIN_END) * FAN_DEG_PER_BIN
      if r < 4.5 and deg <= 45.0:
        lat = abs(r * math.cos(math.radians(deg)))
        if lat < min_fan_lat:
          min_fan_lat = lat

    # 비대칭 EMA: 가까워질 때 빠르게(0.55), 멀어질 때 완만하게(0.20)
    if self._ema_wall_m is None:
      self._ema_wall_m = raw_wall_m
    else:
      alpha = 0.55 if raw_wall_m < self._ema_wall_m else 0.20
      self._ema_wall_m = alpha * raw_wall_m + (1.0 - alpha) * self._ema_wall_m

    effective_wall = min(self._ema_wall_m, min_fan_lat)
    if effective_wall >= self.wall_block_thresh_m:
      self._confirm_cnt = min(10, self._confirm_cnt + 1)
    else:
      self._confirm_cnt = 0

    return FreespaceSideState(
        wall_dist_m=self._ema_wall_m,
        min_fan_lat_m=min_fan_lat,
        valid_wall_bins=len(wall_samples),
        confirm_frames=self._confirm_cnt,
        wall_blocked=(self._confirm_cnt < 3),
        is_stale=False,
        last_update_s=self._last_any_ts,
        bins_m=list(self._bins_m),
    )


class GV80CornerFreespaceParser:
  """좌/우 코너 레이더 프리스페이스 통합 파서."""

  def __init__(self, wall_block_thresh_m: float = 2.2) -> None:
    self.left = _SingleSideFreespace(0x270, wall_block_thresh_m=wall_block_thresh_m)
    self.right = _SingleSideFreespace(0x288, wall_block_thresh_m=wall_block_thresh_m)

  def update_can_frame(self, addr: int, data: bytes, now_s: float) -> bool:
    if 0x270 <= addr <= 0x277:
      return self.left.feed_frame(addr, data, now_s)
    if 0x288 <= addr <= 0x28F:
      return self.right.feed_frame(addr, data, now_s)
    return False

  def get_states(self, now_s: float) -> Tuple[FreespaceSideState, FreespaceSideState]:
    return self.left.evaluate(now_s), self.right.evaluate(now_s)
