# December 2 upstream synchronization

Source: upstream/carrot-wip 66a728aee; Joongyu b8d8c046 (already merged in dev).

Keep each branch based on its own latest origin. Accept compatible ATC dashed-lane
rechecks and actual-start audio; preserve existing controls and navigation policy.

For dev, retain existing lane clamp, centering/avoidance/offset and entry-lead
correctors, configurable limits, previously ported low-speed filter, tunnel and
roundabout torque admission, and freeway pre-lane moves. Upstream's ordinary ATC
dashed admission must not replace the separate user pre-lane admission. Preserve
existing pre-lane repeat delay; merge crossing confirmation for ordinary ATC.
The same decisions apply to ssikssik only where those features already exist.
No changes to EV4 limits, native safety, DM, USB2CAN settings or device state.
Navigation-model notification/distance fixes were already present in dev.

Tests use real control logic/schema and offline IPC/Params. Legacy steering test
names differ by branch: use existing park-assist test where present, otherwise
current steering-mode and handover tests. Stalk fixtures lacked the schema-default
blindspot fields; one baseline failure reproduced before adding those fields.
No live device, native firmware, closed-loop driving or physical validation.
