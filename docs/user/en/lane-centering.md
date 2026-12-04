# Laneless corrections (clamps and lane centering removed)

The laneless minimum-distance clamp steering correction (`ClampSteerGain`, `ClampSteerAlert`) and lane centering correction (`LaneCenterEnable`, `LaneCenterMinSpeed`, `LaneCenterThreshold`, `LaneCenterGain`) were removed on 2026-12-04. In GV80 facelift logs, both corrections repeatedly added 0.5–1 second correction pulses on top of the model curvature, tapping the wheel at highway speed and swinging it left and right just before stopping. The settings are gone from Carrot Web as well, and the `clamp steering correction` alert no longer sounds.

The lane-mode minimum-distance path clamp (`ClampEnable`, `ClampMinDistLane`, `ClampMinDistEdge`) was removed on the same day. It pushed the path inward when it came closer than the set distance (default 135cm and 115cm) to a lane line or road edge. The `Min-distance clamp` group is gone from the `ej` tab as well.

Laneless steering now uses the model curvature as is, with only the existing target smoothing and the final lateral acceleration, jerk, curvature and steering-angle limits. The lane-mode path is the lane planner path plus `PathOffset`, used as is. Driving after the removal has not been validated on the road.

## Lane correction during obstacle avoidance

`LaneAvoidanceMode` is a K8 Hybrid and KIA EV4 trial. `0` is off and the default `1` logs candidates. Mode `2` used to reduce the laneless lane centering correction; that correction was removed, so mode 2 no longer affects steering and only logs candidates like mode 1.

Front/corner radar must corroborate a stopped or slow roadside vehicle and the model path must already provide passing space inside the same lane for a candidate to be logged. This does not generate an avoidance path. Detection operates at about 18–64.8 km/h. Driver steering/pedals, blinkers, lane changes, automatic turns, surrounding traffic/blind spots, and stale or invalid inputs restrict detection.

## Camera offset

`CameraOffset` in `ej > Camera offset` (default 0 = off, -50–50 cm) adds curvature that shifts the car sideways in laneless mode. Positive moves right, negative moves left. It does not measure the vehicle position; it adds the fixed curvature for shifting by the set distance at the one-second lookahead point (5–30 m), i.e. lateral acceleration of twice the offset (about 0.6 m/s² for 30 cm). It is capped at 1.5 m/s² and 0.02 m⁻¹ with a 0.01 m⁻¹/s slew limit.

It operates only when the left lane line is visible and either the right line is not, or no further-left line is visible (leftmost lane). Right-line-only is excluded because pushing right could approach the kerb. The condition must hold for one second to engage and be lost for two seconds to release. It fades in over 5–10 km/h and pauses during lane changes and for two seconds afterward. Lane mode does not use it.

The laneless clamp correction that used to stop the offset from pushing the car too close to a line has been removed. Physical driving performance has not been validated.
