# 2026-12-09 native Bluetooth and stub integration

Merge upstream 13ff4306aa87272351ef32549c68898e6a088bdf while preserving the current Joongyu controller, its four Kick modes, EV4 power receive messages and current user navigation/control changes. Keep both the existing optional EV4 power registrations and the new per-stub size check.

Do not add a second native CanfdBlinkerKick catalog entry or replace this branch's backend with the upstream native flag. The native flag is zero here, and kick_supported remains false. Native Bluetooth integration tests are conditionally inapplicable when that flag is zero (the contributor branch also documents this distinction in 51f334ead); no vehicle output or setting is enabled to satisfy a test. These regressions automatically run if the native flag becomes nonzero. Existing Joongyu/APRK/controller tests remain enabled.

Retain the current radar guide text and omit conflicting native-only settings prose that would advertise a different backend. Include Android file workflow changes independently. No device or vehicle operations or physical validation.
