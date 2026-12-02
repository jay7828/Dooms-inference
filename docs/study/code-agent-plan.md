# Second agent (code-as-policy): plan (written 2026-12-02, before any counted run of it)

> **Credit:** the same four-agent, task-axis design was published first as GTA-2 (Seker, Aggarwal, Wickramarachchi, Francis, Kroemer, [arXiv 2609.09808](https://arxiv.org/abs/2609.09808); see also GTA-1, [arXiv 2505.11680](https://arxiv.org/abs/2505.11680)). We credit it as prior work and do not claim the design as new; what this repository adds is listed under [Credit and prior work](https://github.com/jay7828/Dooms-inference#credit-and-prior-work).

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

## Result (run 2026-12-02, tag bench-code-v1, commit 0088969; one model in every record)
550 of 560 episodes recorded: a Bedrock outage (> 1 h) stopped 10 two-arm episodes, not recorded (infrastructure.log):
ON handover ep38-39, OFF lift ep38-39, OFF handover ep34-39. Model cost ON $21.96, OFF $26.35 (total $48.31 of $55).

| Task | ON | Wilson 95% | OFF | Wilson 95% | Fisher p (Holm over 6) |
|---|---|---|---|---|---|
| cube_lifting | 40/40 | 91-100 | 40/40 | 91-100 | 1 |
| cube_stack | 38/40 | 83-99 | 36/40 | 77-96 | 0.68 (1) |
| cube_restack | 20/40 | 35-65 | 17/40 | 29-58 | 0.65 (1) |
| nut_assembly | 7/40 | 9-32 | 0/40 | 0-9 | 0.012 (0.059) |
| spill_wipe | 26/40 | 50-78 | 4/40 | 4-23 | not pooled (planned as impossible OFF; see note) |
| two_arm_lift | 23/40 | 42-71 | 1/38 | 0-13 | 5e-8 (3e-7) |
| two_arm_handover | 0/38 | 0-9 | 0/34 | 0-10 | 1 |

Primary (CMH over the 6 pooled tasks): ON 128/238 vs OFF 94/232, p = 4e-6, MH odds ratio 4.1. Geometry helps this agent too,
mainly on two_arm_lift (and nut, not significant after Holm). The code agent is far weaker than Dooms (no scene check, wrong
"finished" calls, a single wipe pass, step budget on nut, `import` blocked by its sandbox, handover never solved).

### Update: complete (560/560)
The 10 unrecorded episodes were run afterwards from the same frozen tag (user approved, cost $1.48): all 10 failed.
Final: two_arm_lift OFF 1/40 (Fisher p = 4.5e-8), two_arm_handover ON 0/40, OFF 0/40. Pooled over the 6 tasks ON 128/240 vs
OFF 94/240, CMH p = 2.6e-6, MH odds ratio 4.2. Total model cost $49.79 of $55.

Note on spill_wipe: the plan called OFF impossible because Dooms OFF wipes a single point. The code agent's OFF reached
4/40 anyway (its program sweeps around the pointed spot itself), so "impossible by construction" holds for Dooms only.
It stays out of the pooled test as planned.

### Follow-up code changes (after the counted run; frozen tag bench-code-v1 is unchanged)
Review fixes, not used by any reported number: variables persist between a program's turns; `import numpy` / `import
math` allowed; names and attributes starting with `_` refused (sandbox); a program can no longer swallow the step-budget,
episode-over or infrastructure exceptions; a 900 s limit per program; `home()` forgets the grasp; replans counted per
follow-up program.
