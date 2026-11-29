# November 29 upstream synchronization

Source: upstream/carrot-wip d1a4be183f142d2103f8cc707b5f60ef73c12628
(commits 5a745f058 and d1a4be183). Joongyu remains b8d8c0467.

Adopt voice gap-level commands with actual Params readback and concise receipts.
Retain local paddle override rejection and combine it with gap-command cases.
Adopt bounded near-line reassignment continuity and earlier TBT turn completion
within 20 degrees after an established turn. Retain existing manual-turn angle,
first-submission two-second SPAS minimum and immediate driver/input cancellation.
Keep branch-specific Turnlight names and menu grouping, with updated descriptions.
No new navigation behavior or changes to branch-specific navigation merge policy.

Validation: 1133 related Python tests passed, 66 skipped; 36 assistant Node tests and 25 Wiki tests passed. Generated Wiki Markdown validated.
Wiki regression counts were stale after prior user-added parameters; align the expected counts with the actual unique branch catalog.
The branch sets CANFD_BLINKER_KICK=0. Source-loop tests demanding that disabled upstream Kick path now use the same explicit capability skips as dev; production capability is unchanged.
No physical vehicle installation, device setting changes, CAN transmission or road validation.
