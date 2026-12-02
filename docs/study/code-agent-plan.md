# Second agent (code-as-policy): plan (written 2026-12-02, before any counted run of it)

Question: does geometric measurement in perception help a different, simpler agent too? The second agent
(src/dooms/code_agent.py) is one Claude Sonnet 4.5 model writing a Python program against a small robot API (locate,
locate_area, move_to, move_both, open/close_gripper, insert_onto, lower_until_contact, wipe, home, tcp), up to 3 turns
with error / printed output / picture feedback. No task decomposition, recipes, monitor or automatic recovery. Only
perception is shared with Dooms: locate() uses the vision grounder; geometry ON measures the feature, OFF uses the
pointed pixel lifted with depth (as in the Dooms ablation).

## Design
- 7 CaP-Gym robosuite tasks, 40 episodes per task per condition (ON, OFF) = 560 episodes; fresh random scenes; CaP-X
  task_completed() judges. Frozen tag bench-code-v1; ON and OFF run at the same time from the same worktree.
- Caps (user-approved option A, $55 total): ON $28, OFF $27. A stop at a cap is reported with the episodes done.
- spill_wipe: OFF wipes one pointed spot (no measured area), so it cannot pass by construction: reported, not pooled.

## Analysis
- Primary: ON vs OFF pooled over the 6 other tasks, Cochran-Mantel-Haenszel stratified by task (continuity corrected).
- Secondary: per task two-sided Fisher exact, Holm over the 6; Wilson 95% CIs; cost per episode; failure causes.
- Reported however it comes out; no gate depends on it.

## Known before the run (not blind)
The API was changed after the live price test (dev labels code-live-on/off: ON 6/14, OFF 3/7, $1.67): reach limits and
messages, move_both, insert_onto, one re-point on a failed grounding. Those changes were checked only with a stand-in
for the model (scripts/capgym/code_check.py), not with Claude. insert_onto reuses Dooms' Insert controller and yaw
branch choice: the agents are not fully independent in execution either.
