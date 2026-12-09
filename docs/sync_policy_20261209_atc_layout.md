# 2026-12-09 ATC menu and receive DBC sync

- Merge upstream cfb4b1606. ATC has a direct first-screen category; relocate supported settings without changing any parameter definition, default or saved key.
- Keep branch-specific Lab/ej controls and their remaining menu entries; update schema assertions for this composed menu.
- Keep existing EV4_MAP_LANE_COUNT alongside upstream MAP_LANE_COUNT where the branch already used the former alias. Both describe the same receive-only bits; keep source and generated DBC identical.
- Bus-specific EV4 DBCs remain observational, with no new runtime control consumer or CAN transmitter.
