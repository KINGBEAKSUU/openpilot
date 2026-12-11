# 2026-12-11 route geometry integration

- Follow upstream 4f5d82ffa062 distance-domain route geometry, braking and release under the standing carrot-ssikssik navigation priority. Existing 20 m fine-chord helper API remains for compatibility/regressions, but no longer drives the production route path; RouteGeometry supplies the new curve estimate. Preserve other branch-specific controls, route/source ownership, steering, DM, models and UI.
- Compose only the route-calculation conflict. Keep source admission and downstream factor/floor behavior. Do not newly merge other branches or import their DBC changes.
- Verify both legacy helper regressions and the production route geometry tests. Offline/synthetic comparisons are not closed-loop or on-road validation. No device write, service restart or CAN transmission.
