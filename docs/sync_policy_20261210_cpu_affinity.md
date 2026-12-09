# 2026-12-10 CPU placement integration

- Integrate upstream PR617 / 083ac63f0 scheduling placement. Keep real-time priorities, control algorithms, radar detection/lead selection and frequencies unchanged by this merge.
- Preserve this branch's existing CPU/GPU frequency policies and power-level helpers. Do not replace them with the upstream context's fixed min/max pwrlevel writes.
- Keep existing matching CPU-placement comments where only prose differs. Adopt the parameterized signal-observer affinity expectation, including allowed-core fallback.
- On dev, extend the power-save fixture with mocked existing CPU/GPU helper methods and verify their calls while testing IRQ placement. No real sysfs write or affinity operation occurs in these tests.
- Other branches keep their own features. No vehicle installation, settings change, service restart, CAN transmission or road validation.
