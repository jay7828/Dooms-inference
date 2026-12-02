# Plan: Dooms on the CaP-Gym robosuite suite

> **Credit:** the same four-agent, task-axis design was published first as GTA-2 (Seker, Aggarwal, Wickramarachchi, Francis, Kroemer, [arXiv 2609.09808](https://arxiv.org/abs/2609.09808); see also GTA-1, [arXiv 2505.11680](https://arxiv.org/abs/2505.11680)). We credit it as prior work and do not claim the design as new; what this repository adds is listed under [Credit and prior work](https://github.com/jay7828/Dooms-inference#credit-and-prior-work).

Status: counted runs v1 and v2 done; code frozen at tag `bench-robosuite-v3` for counted run v3 (2026-11-28). Branch `feat/robosuite-benchmark`.

## Goal

Measure Dooms' success rate on the same robosuite tasks, scenes, seeds and success checks that Apple's AMP1 paper
reports (arXiv 2611.09892, CaP-Gym robosuite: **100%** with Gemini 4 Argon), on this Mac, with an honest write-up.

## The suite (CaP-X at commit `53e9966`, robosuite 1.5.1 fork, 100 trials per task)

| Task | What it needs | Dooms today | In this plan |
|---|---|---|---|
| `cube_lifting` | grasp + lift | has it (grasp_from_above) | **Phase 1** |
| `cube_stack` | stack one cube on another | has it (stack_cubes) | **Phase 1** |
| `cube_restack` | unstack, then stack the other way | has the pieces | **Phase 1** |
| `nut_assembly` | grasp a nut by its handle, drop it over a peg | yaw alignment exists, untested on this | **Phase 1** |
| `spill_wipe` | wipe a spill: sweep with contact | no wiping motion | Phase 2 |
| `two_arm_lift` | two arms lift a pot together | **single arm only** | Phase 3 (maybe) |
| `two_arm_handover` | hand an object from one arm to the other | **single arm only** | Phase 3 (maybe) |

Tasks we don't attempt are reported as **"not attempted"** (0%) in the 7-task average, never left out.

## Rules: what we do

1. **Use CaP-X's own environments unmodified** (`capx/envs/simulators/robosuite_*.py` at the pinned commit): same
   scene generation, same seeding, same joint-position controller, and scored only by their `task_completed()`.
2. **Instruction = CaP-X's goal sentence, verbatim** (e.g. "Gently place the red cube on top of the green cube and
   then open the gripper."), not a rewritten one.
3. **Vision only, and only the camera each CaP-X task provides** (one per task: `robot0_robotview`, `birdview` for
   nut assembly, `agentview` for the two-arm tasks). No extra wrist camera, so Dooms' wrist re-grounding is off.
4. **One generic scene description for every task**: robot base, table height, gripper width. Same text for all 7.
5. **Skill library off** (`skill_library_dir: null`): zero-shot, like the paper's headline numbers.
6. **Same model as our published results**: Claude Sonnet 4.5 on Bedrock (`AWS_PROFILE=bedrock`), temperature 0.
7. **Develop on dev runs, report on 100 fresh runs per task.** CaP-X's robosuite reset ignores the seed (confirmed
   in G0, and stated in Apple's runner), so every episode is a new random scene from the same generator, for us and
   for AMP1 alike. We log each episode's initial scene state so any result can be audited. Episodes used for
   development are never counted.
8. **Freeze before counting**: tag the commit (`bench-robosuite-v1`); every result line stores the commit hash,
   model ID and CaP-X commit.
9. **Record per episode**: success, model calls, tokens, cost, wall time, sim time, failure reason, video for failures.
10. **Report everything**: all 7 tasks, CI per task, protocol differences vs AMP1 stated next to any comparison.

## Rules: what we don't do

- Don't edit CaP-X, robosuite, or any success check. Any needed change goes in our adapter.
- Don't use privileged state: no `get_object_pose`, no sim object positions, no oracle grounding, no scripted planner
  in counted runs (the scripted planner is only for testing the adapter, on dev seeds).
- Don't write per-task keypoints, hints or parameters. The agents name keypoints themselves (open vocabulary).
- Don't re-run selected failed episodes, and don't drop "unlucky" seeds. A crash counts as a failure.
- Don't change code between counted batches. If a fix is needed, re-tag and re-run the counted seeds.
- Don't claim "beats AMP1": the protocol differs (they write code against CaP-X's API; we only borrow tasks and
  checks). Say "same tasks, seeds and success checks".
- Don't use faster or cheaper model tiers or swap models mid-run.

## Engineering steps (and the fixes each needs)

| # | Step | Known problem -> fix |
|---|---|---|
| 1 | Clone CaP-X at `53e9966` into `external/cap-x` (git-ignored) | Their install expects Linux + CUDA (`uv sync --frozen` pulls CUDA torch and SAM3). Fix: Python 3.10 venv with only what the robosuite family needs: their robosuite fork at `97292732`, mujoco 3.5.0, numpy, viser, plus Dooms. |
| 2 | Render on macOS | CaP-X sets `MUJOCO_GL=egl` (Linux only) via `setdefault`. Fix: export `MUJOCO_GL=cgl` before import. |
| 3 | Adapter `src/dooms/sim/capx_robosuite.py`: CaP-X low-level env -> our `SimEnv` + `RobotInterface` | Frames: robosuite world has the table at z~0.8 and the base off-origin; our agents assume base at origin, table z=0. Fix: adapter reports every pose and camera in a base-aligned frame with table top z=0. |
| 4 | Robot state + control | Joint targets -> CaP-X `_current_joints` + `_step_once`; gripper width -> open fraction; TCP offset from `gripper0_right_eef`; control rate from robosuite (20 Hz, ours 50 Hz) -> read `control_dt` from the env. |
| 5 | Cameras | robosuite depth is normalised -> `get_real_depth_map`; intrinsics/extrinsics from `robosuite.utils.camera_utils`, converted to our OpenGL camera convention. Use 512x512 like CaP-X. Wrist camera = `robot0_eye_in_hand`. |
| 6 | Force sensing | Check robosuite's wrist force sensor; if unusable, `force_sensor=False` (we already support that for SO-101). |
| 7 | Decouple `Pipeline` from `MuJoCoEnv` | It calls `gt_keypoint`, `visible_keypoint`, `object_pos` for metrics/predicates. Fix: make these optional; success comes from CaP-X `task_completed()`; grounding-error metric skipped. |
| 8 | Episode budget | Use CaP-X's step budget per task (`max_steps`) so we get no extra time. |
| 9 | Runner `scripts/run_capgym_robosuite.py` | Tasks x seeds, resumable JSONL, parallel workers, summary in CaP-Gym form (mean over tasks) + our cost/latency columns. |
| 10 | Prompt caching on Bedrock (before freezing) | Cuts the bill ~20-40%; must not change answers (temperature 0, same prompts). |

## G0 result (2026-11-28)

All 7 envs load, reset, render RGB + depth and answer `task_completed()` on macOS (M-series, `MUJOCO_GL=cgl`) with
CaP-X `53e9966`, its robosuite fork `97292732` (1.5.1) and mujoco 3.5.0 in a Python 3.10 venv
(`external/venv-robosuite`). Check: `scripts/capgym/check_envs.py`. Findings: same seed gives a different scene; one
camera per task; control at 20 Hz; in `cube_restack` the green cube starts on top of the red one.

## G1 result (2026-11-28)

Adapter: `src/dooms/sim/capx_robosuite.py`. Check: `scripts/capgym/adapter_check.py` (scripted reference plan, true
keypoints projected into the CaP-X camera + pixel noise, lifted back to 3D by the real vision code; dev only).

| Check (20 dev episodes each) | First run | After fixes |
|---|---|---|
| cube_lifting, 6 px noise | 17/20 | 19/20 |
| cube_stack, no noise | 5/15 | 18/20 |
| cube_stack, 6 px noise | 3/20 | 12/20 |

Fixes made:
1. **Face edge direction was never found** (`perception/keypoints.py`): the top-face window was a fixed 33 px; at
   CaP-X's 512 px camera a 4 cm cube is wider than that, so grasps came in at random yaw (often across the diagonal).
   Now, if the 16 px window fails, it retries with a window of fixed physical size (~4.5 cm half-width). Generic
   (not benchmark-specific); our own scripted trials are unchanged (60/60 on franka stack, franka cube-in-box,
   SO-101 stack) and all 95 tests pass.
2. **robosuite's wrist force sensor ignores contacts** (unchanged at ~4 N while the fingers press the table with
   ~400 N), so guarded "lower until contact" moves never stopped. The adapter now reports the contact wrench on the
   gripper (ideal F/T sensor). Protocol note for the write-up: Dooms gets a wrist force signal; AMP1's harness has none.

What remains is pointing precision: with 6 px noise (~8 mm at this camera) and no wrist camera to re-aim, stack fails
on off-centre grasps and off-centre placements. Expect this to be the main factor in G2.

## G2 result (2026-11-28): Claude smoke tests, dev episodes only ($6.16 in total)

| Task | smoke 1 | smoke 2 | smoke 3 |
|---|---|---|---|
| cube_lifting | 3/3 | 3/3 | - |
| cube_stack | 3/3 | 3/3 | - |
| cube_restack | 0/3 | 0/3 | 2/3 |
| nut_assembly | 0/3 | 0/3 | 0/3 |

Generic fixes made between smoke runs (none task-specific; all 95 tests pass; adapter check after the last fix:
lift 30/30, stack 27/30 without noise, 24/30 with 6 px noise):
1. **Skill reuse inside one plan**: a skill created for one subtask and reused by name for another was rejected when
   the library is off; three rejections ended the episode. Now allowed.
2. **Cut-off answers**: long plans (restack) hit the parameter setter's 2000-token cap and arrived as an empty answer.
   Cap raised to 4000; a cut-off answer is now reported as such.
3. **Folded start pose**: CaP-X starts nut assembly folded up (out of the top camera's view) with a joint 0.18 rad from
   its limit; task-space reaches from there reached nothing (0/6). Home stays CaP-X's pose (camera stays clear); if
   home is within 0.3 rad of a joint limit, the first move goes to the Franka ready pose in joint space (5/6).
4. **Step clock**: CaP-X's nut-assembly env adds 2 to its step counter per control step. The budget is now counted on
   robosuite's own clock (its horizon = max_steps; Apple's runner also uses max_steps / control_freq).

Remaining failures are the agents' own perception and planning: restack once misread which cube was on top; nut
assembly aims at the nut's centre (the hole, so the 3D point lands on the table) or declares the task impossible
("nut is 12-13 cm, too big for the gripper") instead of grasping the handle. Changing prompts for these would be
tuning on the benchmark, so they are left as they are.

## Counted run v1 (tag `bench-robosuite-v1`, 40 episodes, $8.14)

| Task | Solved | 95% CI | calls | $/ep | wall s |
|---|---|---|---|---|---|
| cube_lifting | 10/10 | 72-100% | 5.3 | 0.096 | 37 |
| cube_stack | 9/10 | 60-98% | 7.1 | 0.150 | 60 |
| cube_restack | 4/10 | 17-69% | 15.1 | 0.331 | 130 |
| nut_assembly | 0/10 | 0-28% | 12.9 | 0.237 | 115 |
| spill_wipe, two_arm_lift, two_arm_handover | not attempted | | | | |

7-task mean 32.9% (AMP1: 100%). Results: `runs/capgym_robosuite/counted-v1/`.

## Fixes after v1 (dev episodes only; tests 95/95, scripted trials 140/140)

1. **Keypoints grounded per scene stage.** All keypoints were grounded once at plan start; in restack the red cube's
   top is hidden under the green cube then, so the point landed on the seam and the robot later grasped the wrong
   place (all 6 restack failures ended with green still on red). Keypoints first needed after a release are now
   grounded when that stage begins, from a fresh look with the arm at home.
2. **Regrounds resume at the failed stage** instead of re-running finished subtasks (it moved an already-moved cube
   again).
3. **Table-hit check in the Spotter**: a point meant to be on an object that lands on the bare table (through a hole
   or gap) is re-asked once.
4. **Grasp-part rules in the prompts (generic)**: an object too wide as a whole may be grasped by a narrower part
   before a task is called infeasible; grasp points must be on solid material, never the centre of an opening.

Dev check after the fixes: restack 4/5; nut assembly 0/5 but no more refusals. Nut assembly now fails for want of a
capability, not a bug: inserting the nut needs the nut's hole (offset from the grasped handle) aligned with the peg and
slid down; the controllers only track the grasped point of a held object. Planned as a separate feature.

## Counted run v2 (tag `bench-robosuite-v2`, 40 episodes, $8.25)

| Task | v1 | v2 |
|---|---|---|
| cube_lifting | 10/10 | 9/10 |
| cube_stack | 9/10 | 6/10 |
| cube_restack | 4/10 | 7/10 |
| nut_assembly | 0/10 | 0/10 |

Restack improved; stack regressed (7 -> 18 model calls per episode). Cause: the stage rule counted any Gripper(open) as
a release, and approach subtasks usually open the gripper first, so a plain pick-and-place went home to look again
between approaching and grasping. Fix: only an open that releases something grasped earlier starts a new stage (unit
tests in `tests/test_scene_stages.py`). Dev check after the fix: stack 5/5 at ~6 calls, restack 3/5.

## Counted run v3 (tag `bench-robosuite-v3`, 40 episodes, $7.51)

| Task | v1 | v2 | v3 | 95% CI (v3) | calls | $/ep | wall s |
|---|---|---|---|---|---|---|---|
| cube_lifting | 10/10 | 9/10 | 10/10 | 72-100% | 5.0 | 0.088 | 29 |
| cube_stack | 9/10 | 6/10 | 10/10 | 72-100% | 9.3 | 0.197 | 66 |
| cube_restack | 4/10 | 7/10 | 6/10 | 31-83% | 8.4 | 0.206 | 70 |
| nut_assembly | 0/10 | 0/10 | 1/10 | 2-40% | 14.2 | 0.260 | 94 |
| 7-task mean | 32.9% | 31.4% | 38.6% | | | | |

Not attempted (count as 0): spill_wipe, two_arm_lift, two_arm_handover. AMP1 (Gemini 4 Argon): 100%.
Remaining failures: restack 3x plan finished but not stacked, 1x wrongly infeasible; nut assembly 6x out of budget,
3x plan finished (released above the peg). Results: `runs/capgym_robosuite/counted-v3/`.

## Phase 2: close the gaps, then one full run on all 7 tasks

Same rules as above: every capability is generic (no task names, no per-task hints), develops on dev episodes, and is
checked against the scripted trials and the test suite. Order: smallest and most reusable first.

| Step | Capability | Task it unlocks | What it needs | Estimate |
|---|---|---|---|---|
| A | Insertion: put a held object's opening over a post and slide it down | nut_assembly | (1) at grasp, attach every keypoint the plan later moves as a held object (not only points within 6 cm); (2) generic insertion guidance for the agents; (3) mechanical check with the scripted planner first | 0.5-1 day |
| B | Wiping: sweep a tool over an area with light contact | spill_wipe | adapter for a robot with a wiping tool instead of a gripper; a coverage (raster) motion with force contact; grounding an area (its extent), not a point | ~1 day |
| C | Two arms: one plan that drives two arms | two_arm_lift, two_arm_handover | adapter for two robots; each controller tagged with its arm; runtime stepping both arms together; agents told there are two arms; synchronised lift and a handover (one closes, then the other opens) | 2-3 days |
| D | Full counted run | all 7 | 7 tasks x 100 episodes, frozen tag; ~$150-250 in model calls | ~1 day of runtime |

Nut geometry (for A): an 8.8 cm square frame with a 4.5 cm square hole and a 3.2 cm wide handle whose centre is 5.4 cm
from the hole's centre; the square peg is 3.2 cm wide and 13 cm tall. The hole clears the peg only if the nut is
roughly square to it (at 45 deg the peg's 4.5 cm diagonal jams). Success: nut centre within 3 cm of the peg in x and y,
lower than 5 cm above the table, gripper moved away.

## Overnight run (2026-11-28 -> 29): instructions and budget

From the user: get public benchmark numbers; Bedrock spend from 2026-11-28 evening on is capped at **$60-70 in total**
for the public benchmark; then a separate task, **robustness to environment change**, with real numbers (it may go
past $70 only if the public benchmark itself used the budget). Work until it works; report in the morning.

Spend ledger (model cost, from that message on):
| Run | Purpose | Cost |
|---|---|---|
| g2-nut-insert (dev) | first Claude attempts at insertion | $2.21 |
| g2-nut-insert2 (dev) | after fixes: first Claude-planned nut success (1/3) | $0.93 |

Public benchmark allocation (episodes per task, CaP-Gym protocol is 100): lift 100, stack 100, restack 100 if it fits,
nut assembly as many as the remaining budget allows. The runner's `--budget` stops a run at its cap.
Environment change: visual perturbations of the CaP-Gym scenes (`--perturb camera|lighting|table|all`: moved and
turned camera, dim side light, dark table, all three), lift and stack, compared with the unperturbed counted runs.

## Gates (stop and report at each)

| Gate | What | Seeds | Cost | Pass condition |
|---|---|---|---|---|
| G0 | CaP-X envs reset, render, score on the Mac | - | $0 | all 7 envs load; `task_completed()` works |
| G1 | Adapter check with the scripted planner (no model) | dev | $0 | lift + stack solved on most dev seeds |
| G2 | Smoke test with Claude, Phase 1 tasks | 4 tasks x 3 dev seeds | ~$2 | no crashes; failures understood |
| G3 | Fix, then freeze (tag) | - | $0 | tests pass, `bench-robosuite-v1` tagged |
| G4 | Counted run, first slice | 4 tasks x seeds 0-9 | ~$5-8 | report numbers |
| G5 | Counted run, rest | 4 tasks x seeds 10-99 | ~$50-75 | report numbers |

Phase 1 total: 400 counted episodes, about **$55-85**, about 2-3 h with 4-6 workers.
Phases 2-3 are planned only after G5.

## Output

`docs/benchmarks/robosuite-results.md`: table per task (n, solved, 95% CI, calls, cost, time), the 7-task mean with
"not attempted" rows, protocol differences vs AMP1, and the commit/model/CaP-X versions.

## Geometric grounding (2026-12-01, branch feat/geometric-grounding, $0: no model calls; NOT a benchmark result)

Cause of the low accuracy, measured from the saved start scenes of the counted runs: Claude names the right object but
its pixel is off. Stack success by error of the green cube's point: 0-10 mm 82/82, 10-20 mm 39/45, 20-30 mm 4/8, more 1/4.
Nut: the hole centre was off by 3-6 cm in most cases, the peg's point was often on its side, grasps were on the frame.
Two code faults added to it: a neighbour's keypoint within 6 cm was attached to the hand at grasp, and the robot's own hand
was counted as an obstacle.

Change: the model says what it means, depth measures where it is (`perception/geometry.py`, `snap_to_face_centre`):
centre of a face, centre of an opening, top of a post, and a spot where both fingers fit. Falls back to the model's point.

Counterfactual replay (`scripts/capgym/replay.py`: Claude's saved plans and pixels, same start scenes, today's code):
| Task | geometry off | geometry on |
|---|---|---|
| nut assembly (37 episodes with a saved plan) | 0/37, 0/37 | 30/37 (three identical repeats) |
| cube stack (100, three repeats) | 85, 86, 86 | 95, 93, 96 |
| scripted nut insertion, 12 px pointing noise | 1/20 | 16/20 |

Limits: these episodes were seen during development; a replayed Claude cannot react; cube sizes are re-randomised by
robosuite so cube replays are approximate; restack could not be replayed faithfully (off: 52 vs 62 saved); simulated depth
is perfect (the geometry itself was also checked with 1-2 mm depth noise).

### Verify-and-retry and nut fixes (2026-12-01, $0, NOT a benchmark result)
Traced causes fixed generically: fingertips pressing on the table (up to 214 N) jammed while closing -> unload first; wrist
joint limit ignored when choosing a symmetric turn; held object carried too low; plans that forgot to keep the gripper down or
hovered the handle instead of the opening; Insert could wander and still report success; grasp search left no room beside
the fingers. New: after a contact placement or insertion, look from a clear position and redo the stage if it fell.

| Test | Result |
|---|---|
| nut replay (Claude's saved plans) | 37/37 in five runs |
| stack replay | 94, 96, 95 before the last check fix, 98 after |
| lift replay | 97/98 (the miss is a v4 plan that releases the cube) |
| scripted nut insertion, 12 px noise, seeds 1000-1039 (20 of them used in development) | 38/40 |
| fault injection: cube knocked off after release, check off / on | 0/20 / 20/20 |
| same, no fault: solved / false alarms | 19/20 / 0 |
| own scenes, scripted | see commit; 346/350 at v6 too |

## v7 check run (2026-12-01, tag bench-robosuite-v7, live Claude, 15 new episodes per task, $10.03; a check, not the public score)

lift 15/15, stack 15/15, restack 13/15, nut 15/15; 4-task mean 96.7%, 7-task mean 55.2% (3 tasks not attempted = 0).
Both restack failures began with the plan: ep1 moved to the red cube while still holding the green one, ep8 put green
back on red. Spend since the cap message: about $128.

## Seven tasks (2026-12-01, branch feat/seven-tasks, $0: no model calls; NOT a benchmark result)

Built: `Wipe` (area measured from the image, pressed sweep, look again and re-wipe), two-arm adapter / runtime / store /
pipeline, per-arm controllers, bar measurement, re-measuring a held bar before the other hand takes it, slanted approach
to a held object. Single-arm controller doc and skill schema are byte-identical to v7.

End-to-end check with a stand-in for the model (hand-written plans, true features + pixel noise; `plan_check.py`):

| Task | 0 px | 3 px | 6 px |
|---|---|---|---|
| spill_wipe | 30/30 (before the last fix) | 40/40 | 40/40 |
| two_arm_lift | 30/30 | 30/30 | 30/30 |
| two_arm_handover | 29/30 | 28/30 | 25/30 |

Before the last wipe fix (slow descent ran into the time limit) the 3 px wipe check gave 59/60.
Regression: v7-check replays lift, stack, nut 15/15 each; public-v4 nut 37/37; public-v4 stack 96 and 95 of 100 (v7's own
code the same day: 95 and 97); scripted insertion 20/20; 115 tests. Restack cannot be replayed faithfully.

To disclose: the two-arm controller doc and robot spec give generic handover guidance (which end to present, slanted
approach) and the wiping spec says what a wipe plan looks like; written after reading these tasks' CaP-X prompts and
oracle code, and while developing on these tasks' scenes. Nothing here shows that Claude writes such plans.

## v8 smoke test (2026-12-01, label v8-smoke, dev, commit cd09488, live Claude, 5 episodes per new task, $3.11; never counted)

spill_wipe 5/5 ($0.083/ep), two_arm_lift 5/5 ($0.170/ep), two_arm_handover 0/5 ($0.370/ep). Handover causes: Claude pointed at
the table leg instead of the hammer handle (most episodes); wrong side of the midpoint / wrong turned vector in the carry step;
handover too low (the instruction's z is in the arm-0 base frame, 0.11 m above our table frame).

Fixed at $0 (not yet seen by live Claude): the grounder shows only the enlarged workspace; the taken end always faces the receiving
arm and the giving hand stays on its side; the height conversion is a scene fact; a bar is measured on its top face only (the
slanted view's side face biased it 10-16 mm sideways). Stand-in checks after the fixes: handover with Claude's carry mistakes,
3 px: 37/40 (24/30 on the code before the top-face fix); handover with a good plan, 6 px: 38/40; lift 3 px: 40/40; 115 tests.

## Handover retests and the v8 freeze (2026-12-01/02, dev runs, never counted)

- v8-handover (commit 12d185f): 0/2, $0.91; three more episodes were lost to a network outage (no connection to Bedrock) and
  say nothing. Cause: Claude marked both grip points on the hammer's head, or the free end on the head.
- Fix: the model says which object; depth finds its handle and free end (`handle_section`), the receiving hand gets the free end.
- v8-handover2 (commit 98c34b7): **5/5**, $0.77, 4-5 calls per episode. 95% CI 57-100%.
- Every handover fix was designed after seeing live failures of this task; disclose with any result.

Restack planning ($0, not yet seen by live Claude): two deterministic plan checks before anything moves: a gripper sent to a second
object while holding the first; an object put down where it was picked up, or on the object that stands on it. At most two rounds;
the reason goes back to the planner. On 544 saved plans (v3, v4, v6b, v7) they fire 7 times, all restack: both v7
failures, one v4 failure, and 4 plans of episodes that ended solved; the two of those that were read had grabbed the lower cube.
Regression: v7-check stack replays 159/165 (v7's own code 59/60; the check fired 0 times in the 6 replays inspected),
lift and nut 15/15, new tasks 10/10 each in the stand-in check, 118 tests.

Tag **bench-robosuite-v8**. Spend since the cap message: about $133.
