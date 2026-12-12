# 2026-12-11 navigation and apply diagnostics

- Merge upstream b03fa2054, preserving current branch steering limits, remote/SPAS behavior, navigation ownership, DM, models and UI. Diagnostics add bounded wall/thread CPU phase timing only: retain park-assist yielding, remote update ordering and reserved APRK diagnostic filtering.
- Resolve controller/card conflicts by composing existing behavior with timing marks; do not replace either file wholesale. Combine Tesla test fixture fields with the new timing fields.
- Apply upstream camera/bump curve restoration using the configured distance, completion margin and rate directly. Preserve separate confirmed-exit taper lead. Repair stale Wiki fixture totals (296 -> actual 298 settings), without changing the catalog membership.
- Native Params is replaced only in the offline test harness; its missing put_int method is a no-op in that harness. No vehicle Params, radio, services, sysfs or CAN operation is performed. Passing offline tests do not establish the cause of a recorded CAN interruption or closed-loop driving behavior.
