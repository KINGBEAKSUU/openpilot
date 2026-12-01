# Waze speed and Mapbox route coexistence sync

Source upstream/carrot-wip 2c380c9be (c5bbdfd8f plus literal test fixtures).
Separate external route ownership from speed-only Waze connection. Preserve
Carrot 7713/7714 route priority, require fresh Waze after disconnect, and clear
stale Mapbox instructions. Append externalRouteActive without changing existing
schema ordinals. Stock-navigation speed exclusion remains unchanged.

Local dev/ssikssik merges retain vehicle_navi_active route selection, stock TBT
and straight guidance, bounded close-turn holds and existing route helper. The
helper uses explicit externalRouteActive when available, retaining legacy-object
fallback and direct carrotNavi admission. All existing vehicle_navi methods and
Hyundai CarState are unchanged; dev EV4 fallback policy is preserved.

Offline navigation/stock-policy/Wiki tests: 363 passed. Real cereal schema; native IPC/Params replaced only in a temporary external test harness. No physical device settings, installation, CAN traffic or road validation.
