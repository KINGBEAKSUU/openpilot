# November 29 units, startup guidance and ARS510 sync

Merge upstream/carrot-wip 34932eba99985556bbed2d2c773431d0ee0d05a1
(commits 24dc80b89, 80844a266, 34932eba9). Joongyu has no newer commits.

- Follow selected display units at the settings editor boundary. Keep fixed-kph
  values separate from already-selected-unit presets and button thresholds.
  Preserve stored values, profiles, history and all catalog ranges/defaults/steps.
- Long cruise holds snap to 10 mph in imperial mode, 10 km/h in metric mode.
  Preserve local paddle overrides and other cruise behaviors.
- Explain ignition-off admission while Jetson waits for a prepared model.
  No runtime, board support, signatures or model selections change.
- Correct Toyota ARS510 velocity reference, target IDs, lateral wrap and summary
  reserved-bit rejection; preserve fused profile and existing freshness/error gates.
- Existing dev/ssikssik navigation policy and all unrelated local features remain.

Offline validation: 596 relevant Python checks and 872 browser checks passed. Wiki drafts generated/validated and documentation checks performed.
No physical installation, vehicle configuration writes, CAN traffic or road validation.
