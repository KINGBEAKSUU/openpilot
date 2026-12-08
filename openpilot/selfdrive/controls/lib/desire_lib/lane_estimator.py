"""Hybrid lane-position estimator: stock camera lane position first, multi-sensor fallback when unavailable.

Priority:
1. Stock navigation lane position (e.g. EV4 vNAVI vehicleNaviCurrentLane / vehicleNaviLaneCount)
   when in range and consistent with the available mainline map count. Also anchors the background EMA
   so temporary stock-navi dropouts (tunnels, new roads, junctions) transition smoothly.
2. Multi-sensor fallback fusing:
   - Comma vision modelV2 roadEdges & adjacent lane availability
   - OEM camera lane-line colors (yellow centerline -> lane 1, blue bus lane -> adjacent to lane 1)
   - Radar adjacent-lane vehicle lateral distribution (leadsLeft/leadsLeft2/leadsRight/leadsRight2)
   - Lane-change completion odometry shift
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable, Optional


@dataclass(frozen=True)
class LanePositionEstimate:
  current_lane: int = 0       # 1 = leftmost lane .. total_lanes = rightmost lane (0 = unknown)
  total_lanes: int = 0        # estimated one-way lane count (0 = unknown)
  lanes_left: int = 0
  lanes_right: int = 0
  confidence: float = 0.0     # 0.0 .. 1.0
  source: str = "none"        # "navi" | "camera/map" | "sensor" | "none"
  label: str = ""             # e.g. "2/4"


class HybridLaneEstimator:
  DEFAULT_LANE_W = 3.45
  MAX_TOTAL_LANES = 6

  def __init__(self) -> None:
    self._ema_left_m: Optional[float] = None
    self._ema_right_m: Optional[float] = None
    self._last_est = LanePositionEstimate()

  @property
  def estimate(self) -> LanePositionEstimate:
    return self._last_est

  def notify_lane_change_completed(self, direction: str, lane_w: float = DEFAULT_LANE_W) -> None:
    """Shift background EMA immediately by one lane width upon completing a lane change."""
    w = max(2.8, min(4.2, float(lane_w)))
    if direction == "left":
      if self._ema_left_m is not None:
        self._ema_left_m = max(0.5 * w, self._ema_left_m - w)
      if self._ema_right_m is not None:
        self._ema_right_m += w
    elif direction == "right":
      if self._ema_right_m is not None:
        self._ema_right_m = max(0.5 * w, self._ema_right_m - w)
      if self._ema_left_m is not None:
        self._ema_left_m += w

  @staticmethod
  def _radar_min_lanes_on_side(leads: Iterable, is_left: bool, lane_w: float) -> int:
    sign = 1.0 if is_left else -1.0
    max_lat = 0.0
    for obj in (leads or ()):
      if obj is None or not bool(getattr(obj, "status", False)):
        continue
      try:
        d_rel = float(getattr(obj, "dRel", 0.0))
        y_rel = float(getattr(obj, "yRel", 0.0))
      except (TypeError, ValueError):
        continue
      if not (math.isfinite(d_rel) and math.isfinite(y_rel)):
        continue
      lat = y_rel * sign
      if -60.0 <= d_rel <= 120.0 and 1.8 <= lat <= 14.0 and lat > max_lat:
        max_lat = lat
    if max_lat <= 0.0:
      return 0
    return min(3, max(1, int(round(max_lat / lane_w))))

  def update(
      self,
      *,
      navi_current_lane: int = 0,
      navi_lane_count: int = 0,
      mapped_lane_count: int = 0,
      lane_width_m: float = DEFAULT_LANE_W,
      left_road_edge_m: float = 0.0,
      right_road_edge_m: float = 0.0,
      left_lane_available: bool = False,
      right_lane_available: bool = False,
      left_line_yellow: bool = False,
      left_line_blue: bool = False,
      right_line_solid: bool = False,
      left_radar_leads: Iterable = (),
      right_radar_leads: Iterable = (),
  ) -> LanePositionEstimate:
    w = float(lane_width_m) if (math.isfinite(lane_width_m) and 2.7 <= lane_width_m <= 4.5) else self.DEFAULT_LANE_W

    # Keep a camera lane number when it fits both sources. A disagreement is not an exact road width.
    if 1 <= navi_current_lane <= navi_lane_count < 15:
      if mapped_lane_count and mapped_lane_count != navi_lane_count:
        lane = navi_current_lane if navi_current_lane <= mapped_lane_count else 0
        self._ema_left_m = (lane - 0.5) * w if lane else None
        self._ema_right_m = None
        self._last_est = LanePositionEstimate(current_lane=lane, lanes_left=max(0, lane - 1),
                                              source="camera/map", label=f"{lane}/?" if lane else "?/?")
        return self._last_est
      n_left = navi_current_lane - 1
      n_right = navi_lane_count - navi_current_lane
      # Anchor background EMA to stock navi so any subsequent dropout continues seamlessly.
      self._ema_left_m = (n_left + 0.5) * w
      self._ema_right_m = (n_right + 0.5) * w
      self._last_est = LanePositionEstimate(
          current_lane=navi_current_lane,
          total_lanes=navi_lane_count,
          lanes_left=n_left,
          lanes_right=n_right,
          confidence=1.0,
          source="navi",
          label=f"{navi_current_lane}/{navi_lane_count}",
      )
      return self._last_est

    # 2. Priority 2: multi-sensor fallback (vision roadEdges + camera lane colors + radar).
    left_edge_valid = math.isfinite(left_road_edge_m) and 1.0 <= left_road_edge_m <= 22.0
    right_edge_valid = math.isfinite(right_road_edge_m) and 1.0 <= right_road_edge_m <= 22.0

    raw_left_m = float(left_road_edge_m) if left_edge_valid else (0.5 * w if not left_lane_available else 1.5 * w)
    if left_line_yellow:
      raw_left_m = 0.5 * w
    elif left_line_blue:
      raw_left_m = min(raw_left_m, 1.5 * w)

    raw_right_m = float(right_road_edge_m) if right_edge_valid else (0.5 * w if not right_lane_available else 1.5 * w)
    if not right_lane_available and right_line_solid:
      raw_right_m = min(raw_right_m, 0.6 * w)

    alpha_l = 0.45 if left_line_yellow or not left_lane_available else 0.18
    alpha_r = 0.45 if not right_lane_available else 0.18
    self._ema_left_m = raw_left_m if self._ema_left_m is None else (alpha_l * raw_left_m + (1.0 - alpha_l) * self._ema_left_m)
    self._ema_right_m = raw_right_m if self._ema_right_m is None else (alpha_r * raw_right_m + (1.0 - alpha_r) * self._ema_right_m)

    n_left = max(0, int(round((self._ema_left_m - 0.5 * w) / w)))
    n_right = max(0, int(round((self._ema_right_m - 0.5 * w) / w)))

    if left_line_yellow or not left_lane_available:
      n_left = 0
    else:
      n_left = max(n_left, self._radar_min_lanes_on_side(left_radar_leads, is_left=True, lane_w=w))

    if not right_lane_available:
      n_right = 0
    else:
      n_right = max(n_right, self._radar_min_lanes_on_side(right_radar_leads, is_left=False, lane_w=w))

    total = max(1, min(self.MAX_TOTAL_LANES, n_left + 1 + n_right))
    cur_lane = max(1, min(total, n_left + 1))
    n_right = max(0, total - cur_lane)

    conf = 0.35
    if left_edge_valid and right_edge_valid:
      conf += 0.30
    if left_line_yellow or left_line_blue or not left_lane_available or not right_lane_available:
      conf += 0.15
    conf = round(min(0.85, conf), 2)

    self._last_est = LanePositionEstimate(
        current_lane=cur_lane,
        total_lanes=total,
        lanes_left=cur_lane - 1,
        lanes_right=n_right,
        confidence=conf,
        source="sensor",
        label=f"{cur_lane}/{total}",
    )
    return self._last_est
