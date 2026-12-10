# 2026-12-10 CPU placement integration

- Integrate upstream PR617 / 083ac63f0 scheduling placement. Keep real-time priorities, control algorithms, radar detection/lead selection and frequencies unchanged by this merge.
- Preserve this branch's existing CPU/GPU frequency policies and power-level helpers. Do not replace them with the upstream context's fixed min/max pwrlevel writes.
- Keep existing matching CPU-placement comments where only prose differs. Adopt the parameterized signal-observer affinity expectation, including allowed-core fallback.
- On dev, extend the power-save fixture with mocked existing CPU/GPU helper methods and verify their calls while testing IRQ placement. No real sysfs write or affinity operation occurs in these tests.
- Other branches keep their own features. No vehicle installation, settings change, service restart, CAN transmission or road validation.

## 20:00 KST upstream restoration

- Merge upstream 94c18aa77129. This branch already runs selfdrived on core6/FIFO53, so comment-only conflicts retain the existing explanation and the runtime remains unchanged.
- Preserve this branch's existing C4 UI little-core allowance, GPU/CPU clock helpers and fan policy. The upstream parked report keeps its own UI6 mask; it does not authorize replacing this branch's existing user UI policy.
- Other branches receive only selfdrived core7-to-core6 restoration and the matching source-placement test. No scheduling, sysfs, service or vehicle operations are performed by this sync. Offline tests do not reproduce the upstream parked measurements.
- An existing HUD source guard falsely rejected the valid built-in `int | None` annotation in the unchanged lane-arrow renderer. Restrict the guard to unions involving pyray factories (`rl.*`), retaining its intended import-time TypeError protection. No HUD runtime code is changed.
