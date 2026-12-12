# 2026-12-10 radar, Tesla and ATC-origin integration

- Integrate upstream 9518ffdc5: isolated incomplete Bosch scan grace, bounded per-object acceleration interpolation, guarded Tesla Gen2 reception and explicit ATC-origin audio metadata.
- Preserve this branch's current lane-change admission, pre-lane distance/progress and fork behavior. Compose added origin/reset state with existing state rather than replacing it. Keep both existing user regressions and incoming origin/audio checks.
- Preserve deployed schema ordinals. modelV2.meta.atcLaneChange is appended without shifting existing fields; it gates audio only. No new Hyundai steering bound or CAN transmit path is enabled.
- Keep branch CPU affinity/clock/fan, model selection, HUD and DM behavior unchanged by this integration.
- Regression tests exposed an existing undefined kick local in the native-supported simulation path. Read the existing CanfdBlinkerKick setting once and reuse it; retain this branch's disabled native Kick flag and existing Joongyu output ownership.
