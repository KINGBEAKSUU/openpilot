# 2026-12-09 selected-route ADASIS integration

- Merge upstream c3e50706f while preserving this branch's existing features and receive-only EV4 DBC updates.
- Append vehicleNaviTurnSource@147; preserve every prior CarState field ordinal, including mapped lane count, unknown-distance and mainline flags.
- Preserve optional EV4 power message registration alongside the new per-frame navigation size checks.
- Preserve explicit unknown-side fork type 11 and distance-confirmation state; apply upstream bounded ADASIS hold only to left/right ADASIS candidates.
- Use upstream setting descriptions and default-off policy. Keep the existing Joongyu backend; native KickOutput tests remain conditionally skipped while its flag is disabled.
- Offline tests do not establish actual vehicle or road behavior. No vehicle install, CAN transmit or setting change.
