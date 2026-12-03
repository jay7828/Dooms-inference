# Dooms public-v10: paired counterfactual replay (E1) and pointing error vs ground truth (E2)

Zero-cost: no model or AWS call was made. Every process ran with AWS credentials and config removed
(`nocred.sh`: `env -u AWS_PROFILE -u AWS_ACCESS_KEY_ID -u AWS_SECRET_ACCESS_KEY -u AWS_SESSION_TOKEN
-u AWS_BEARER_TOKEN_BEDROCK AWS_CONFIG_FILE=/dev/null AWS_SHARED_CREDENTIALS_FILE=/dev/null`). Inside the replay, botocore's
`BaseClient._make_api_call` is also replaced by a function that raises and counts. The LLM object is an uninitialised
`ScriptedLLM` shell with no client. Every row records `llm_calls` and `aws_attempts`, and all of them are 0 (see "Evidence" at the end).

Source: the counted run `public-v10` in `runs/frozen-v10/runs/capgym_robosuite/public-v10/` (commit 802e037 = tag
bench-robosuite-v10), 6 non-spill tasks x 100 episodes, with 581 saved successes. It was only read, never modified.
Code: worktree `runs/replay-v10`, branch `exp/paired-replay` from tag bench-robosuite-v10, not committed or pushed.
Its diff is in `worktree.diff`.

## How the replay works (scripts/capgym/replay_v10.py)

* **Start state.** Each episode is reset, then gets the saved `initial_qpos.npy`. Two further fixes were needed for the
  replay to be faithful:
  1. The adapter records home = the arm pose of *this* reset (robosuite adds random initialisation noise). Home is now
     set to the saved start pose. Without this, single-arm go_home went to a different pose. The older
     `scripts/capgym/replay.py` has this flaw.
  2. robosuite draws some **object sizes at random on every reset, and initial_qpos does not save them**. Lift's cube
     half-sizes are drawn from 20-22 mm. Handover's hammer has a random handle radius, handle length, head size,
     density and friction. `fit_sizes.py` recovers the visible ones by matching a render of the saved start (after the
     same go_home the pipeline runs) to the saved `scene.png`, inside a window around the object. Cube: median window
     mean abs diff 0.16 (worst 0.57) grey levels, about 25 px > 30. Hammer: median 1.0 (worst 4.5), about 115 px > 30.
     The hammer is about 10 px wide in this camera, so its sizes are known only to about 1 mm (radius) and a few mm
     (length). Density and friction cannot be seen, so they are fixed at their range midpoints (175, 4.0) for every
     condition. Mass and inertia are recomputed from the fitted geometry.
  Nut assembly, stack, restack and two-arm lift have fixed sizes. Their rendered start matches `scene.png` exactly
  (nut: 0 differing pixels).
* **Answers.**
  * Plans: `plan_N.json` are used in order. A further plan with none saved is **NEEDS MODEL** (a hard stop, outcome
    unknown).
  * Grounder: each request gets the first unused saved answer with the same label (`coarse`, `refine:<name>`) that
    passes the grounder's own check (names, image bounds). If none is unused, it gets the last used answer that
    passes; this is a **re-ask**, flagged per episode. A request no saved answer can serve is NEEDS MODEL.
  * When the saved run itself ended because the planner gave no valid answer, ON reaching that same plan request
    counts as that failure reproduced. Another condition counts the same way only if it sends the identical request.
  * The 3 saved episodes that never produced a first plan (lifting ep056, restack ep004 and ep014: planner errors
    before any grounding) count as failures in every condition. Geometry cannot affect them.
* **Two-arm crop.** ON's coarse pixels were given on the enlarged, masked workspace crop. The replay always maps them
  back with the same crop transform (`replay_workspace`). "Crop off" therefore means only that the depth and image used
  *after* pointing are not masked. The crop's effect on what the model points at **cannot be replayed**: a model
  shown the full image would have answered differently.
* Determinism: replaying the same episodes twice gave identical outcomes and step counts (29/29 checked).

## Factor sub-switches (worktree diff)

`geometric_grounding` is unchanged. A new `pipeline.geometry_factors` dict holds sub-switches (`GEO_FACTORS` in
`vision_grounder.py`), all on by default. All on reproduces the frozen code: validation below, and 24/24 unit tests in
test_geometry, test_scene_stages, test_pipeline_mock_llm and test_obstacles pass against the worktree. If the master
switch is off, every factor is off. `on-X` is ON with X off. `off+X` is the master switch on with only X on. With all
factors off, the code paths equal OFF.

| factor | what it gates |
|---|---|
| snap | moves the position onto the measured feature: face centre (incl. grasp faces that fit), opening centre, post top; two arms: bar position |
| grasp | single arm: grasp search (`graspable_spot`) + 90 deg yaw + safe depth for searched grasps. Two arms: finger direction across the measured bar, axis down, bar depth (with snap off the bar's direction is still measured, position stays the model's) |
| insert_yaw | measured square opening turned square to the post |
| insert_swap | the inserted point (not the handle) hovers over the post |
| hold_down | held object moved with the gripper pointing down |
| carry | carry up first, then across; HOVER_MIN over the post |
| wipe | stain-region measurement, firm and flat wiping (spill only, not run) |
| clearance | blocked finger side: square face gripped across its free pair of sides |
| crop | two arms: mask outside the workspace (see the caveat above) |
| reject | two arms: no measurable bar or handle gives a GroundingError (a re-ask) instead of keeping the model's point |
| pair | two arms: the handover's two grips are placed on the measured handle (free end, head room) |
| relook | two arms: re-measure a bar held in the air before the other hand takes it |

Not part of the switch in the frozen code (always on, even OFF): two-arm slanted reach-in, `_face_receiver`, and two-arm
hold-down. The table re-point (a point that lands on bare table is asked again) is also not part of the switch.

## Key findings

The tables follow below.

1. **Validation.** ON replay reproduces **553/581 saved successes and 18/19 saved failures (95.2%)**. Excluding the
   hammer task it is **481/483 and 16/17 (99.4%)**. Keypoints match the original log to under 0.5 mm in almost all
   episodes.
   **two_arm_handover fails the 90% bar (74%)**: its first measured keypoints differ from the original by a median of
   5.6 mm (p90 15 mm), because the hammer's random geometry and mass are not saved. E1 was therefore **stopped for
   handover**: no paired or factorised handover numbers are reported. Partial factor files are in
   `e1-handover-stopped/` and are not to be used. Even with perfect fidelity, OFF on handover is 100/100 NEEDS MODEL:
   under ON the two handover grips are never refined, so OFF would need refine answers that do not exist.
2. **ON vs OFF depends on how a step the saved run never faced is scored.** Under OFF, many episodes reach a point
   where the real system would call the model again: a replan after the clearance OBSTACLE check, or after an
   execution failure. The paired effect is therefore reported as two bounds plus a clean subset:
   * NEEDS MODEL = failure ("success using only the answers ON got"): pooled 5 tasks **482/500 vs 282/500, RD +40.0
     pp [35.6, 44.3]**. Nut +96, two-arm lift +82, restack +12, stack +9, lifting +1.
   * NEEDS MODEL = success (any further model call always recovers): **483/500 vs 420/500, RD +12.6 pp [9.4, 16.1]**,
     carried entirely by nut assembly (+66 pp). Cubes and two-arm lift are about 0.
   * Episodes needing neither a model step nor a re-ask in either condition (n = 281, mostly cube tasks): +0.0 pp
     [-1.6, 1.6]. On cube tasks, when OFF does not trip a check that asks for a replan, OFF executes as well as ON.
   For the cube tasks, ON's benefit is that it avoids clearance OBSTACLE replans (9 of 10 stack, 7 of 13 restack OFF
   stops). Whether a replan would have recovered is unknown here.
3. **Nut assembly is the clear causal case.** OFF never completes the first plan. 56 OFF episodes stall in "Grasp the
   nut", where the fingers are driven onto the nut at the model's point. Factorised: removing the grasp search alone
   (on-grasp) takes ON from 96 to 2/100. Adding it alone to OFF (off+grasp) gives 38/100. Removing snap gives 22/100,
   but with 95 re-asks (see caveats). Removing insert_yaw costs 12 pp [5.2, 20.0]. insert_swap costs 5 pp
   (not significant). carry, hold_down and clearance have no measurable effect.
4. **Two-arm lift.** In 71 of its failures OFF stalls in the grasp.
   * Removing grasp (finger direction across the measured bar, and depth) is the largest loss: on-grasp gives 23/100,
     RD -72 pp [-79.4, -61.6].
   * Adding grasp alone to OFF (off+grasp) gives 70/100, RD +57 pp [45.3, 66.1].
   * Removing snap (bar position) costs 20 pp [12.4, 28.6].
   * reject, crop (the mask after pointing) and relook show no measurable effect when removed (-3, -1, 0 pp, all not
     significant).
   Here NEEDS MODEL is scored as failure. Many OFF-side rows hit a replan, so read them as "success with ON's
   answers only".
5. **E2 pointing error.** The model's refined pixel, lifted with depth, is typically 5-9 mm from the true cube top
   centre (p90 13-19 mm). The measured point is under 0.1 mm off (it snaps to the face centre). OFF's plane-fit lift is
   no better than the raw lift.
   * Nut hole: raw is 22 mm off in 3-D but 11 mm in xy, because the ray goes through the hole to the table. Measured:
     0.4 mm.
   * Peg top: raw 10 mm median, p90 60 mm. Measured: 0.6 mm (p90 8.5).
   * Nut grasp points: 48 mm from the handle (the model points at the ring, not the handle), but on the nut's material
     in most cases (p90 6.6 mm off it). The grasp search moves them onto the material.
   * Pot handles: raw points are off the bar by 11-14 mm median; measured points are on it (1.4 mm).
   * Hammer: pair points are coarse "which object" pixels only. The model's "free end" lies about 22 cm off, near the
     head end, in most episodes. The measured free end is 4.8 mm off. Hammer ground truth rests on the fitted geometry,
     so treat it as approximate.

## Caveats

* Replay is development evidence on seen episodes. It cannot show what the model would have said in a situation the
  saved run never reached. NEEDS MODEL and re-asks are counted separately, and every paired table is given as two
  bounds and a clean subset.
* **Re-asks** return a saved answer pointed in an *earlier* image. The main source is `_reobserve_held`. Under OFF, and
  under on-snap for nut, the hole centre is not "measured", so the pipeline looks again at the held nut. The replay
  then reuses the original pixel, which was taken at the nut's start position. This makes the nut OFF, on-snap and
  off+X rows only approximate. The 85-95 re-ask counts in those rows are this.
* Two-arm crop: only the mask after pointing is replayable; the pointing benefit of the crop is not.
* Handover: no valid E1. E2 ground truth there is approximate (fitted hammer).
* restack `red_cube_top` at the first grounding is mostly hidden under the green cube, so its GT is the hidden top face.
  Treat this row as not comparable.
* Ground truth (`gt_features.py`), all in the adapter frame:
  * cube top = body centre + half-extent along the most upward body axis;
  * nut hole = SquareNut_center_site (x, y) at the nut's top-surface height;
  * nut handle = SquareNut_handle_site (x, y) at the top height;
  * nut material = the five SquareNut_g* collision boxes;
  * peg top = peg1 (x, y) at the top of its collision geoms;
  * pot handle = top-centre of pot_handle{i}_c, scored against the nearer handle because robosuite's numbering need
    not match the model's names (8/194 swapped);
  * hammer free end = 2 cm in from the handle end away from the head, on top of the handle;
  * hammer grip = distance to the handle's top line.
* E2 uses only the first grounding of plan 0. This is at the saved initial state after go_home, identical to the
  original. The raw and plane lifts use the unmasked image, as OFF would.


# Tables

## Validation (replay ON vs the saved public-v10 outcomes)

| task | replayed | saved successes reproduced | saved failures reproduced | agreement | same subtask log | same step count | NEEDS MODEL | re-asked | max keypoint dev (mm) | mean wall s/ep |
|---|---|---|---|---|---|---|---|---|---|---|
| cube_lifting | 100 | 99/99 | 1/1 | 100.0% | 100/100 | 97/100 | 0 | 0 | 0.3 | 2.5 |
| cube_stack | 100 | 97/97 | 3/3 | 100.0% | 99/100 | 98/100 | 0 | 1 | 0.1 | 4.1 |
| cube_restack | 100 | 94/94 | 5/6 | 99.0% | 99/100 | 97/100 | 0 | 0 | 7.8 | 6.4 |
| nut_assembly | 100 | 96/97 | 3/3 | 99.0% | 98/100 | 95/100 | 0 | 0 | 3.7 | 7.7 |
| two_arm_lift | 100 | 95/96 | 4/4 | 99.0% | 98/100 | 96/100 | 1 | 1 | 179.8 | 7.8 |
| two_arm_handover | 100 | 72/98 | 2/2 | 74.0% | 83/100 | 13/100 | 16 | 16 | 41.1 | 9.7 |
| **all** | 600 | 553/581 | 18/19 | 95.2% | 577/600 | 496/600 | 17 | 18 | | |

## E1 paired ON vs OFF (same scenes, same saved model answers)


**ON vs OFF: all episodes; a NEEDS MODEL step counts as a failure of that condition**

| task | n | both | ON only | OFF only | both fail | ON | OFF | McNemar exact p | RD (pp) [95% CI] |
|---|---|---|---|---|---|---|---|---|---|
| cube_lifting | 100 | 98 | 1 | 0 | 1 | 99/100 | 98/100 | 1 | +1.0 [-2.6, +5.5] |
| cube_stack | 100 | 87 | 10 | 1 | 2 | 97/100 | 88/100 | 0.012 | +9.0 [+2.8, +16.5] |
| cube_restack | 100 | 83 | 12 | 0 | 5 | 95/100 | 83/100 | 0.00049 | +12.0 [+5.9, +19.5] |
| nut_assembly | 100 | 0 | 96 | 0 | 4 | 96/100 | 0/100 | 2.5e-29 | +96.0 [+89.1, +98.4] |
| two_arm_lift | 100 | 12 | 83 | 1 | 4 | 95/100 | 13/100 | 8.8e-24 | +82.0 [+71.7, +88.1] |
| **pooled** | 500 | 280 | 202 | 2 | 16 | 482/500 | 282/500 | 1.6e-57 | +40.0 [+35.6, +44.3] |

**ON vs OFF: all episodes; a NEEDS MODEL step counts as a success of that condition (the other bound)**

| task | n | both | ON only | OFF only | both fail | ON | OFF | McNemar exact p | RD (pp) [95% CI] |
|---|---|---|---|---|---|---|---|---|---|
| cube_lifting | 100 | 99 | 0 | 0 | 1 | 99/100 | 99/100 | 1 | +0.0 [-3.6, +3.6] |
| cube_stack | 100 | 96 | 1 | 2 | 1 | 97/100 | 98/100 | 1 | -1.0 [-6.1, +3.6] |
| cube_restack | 100 | 93 | 2 | 3 | 2 | 95/100 | 96/100 | 1 | -1.0 [-6.6, +4.3] |
| nut_assembly | 100 | 28 | 68 | 2 | 2 | 96/100 | 30/100 | 4.2e-18 | +66.0 [+54.3, +74.7] |
| two_arm_lift | 100 | 96 | 0 | 1 | 3 | 96/100 | 97/100 | 1 | -1.0 [-5.3, +2.6] |
| **pooled** | 500 | 412 | 71 | 8 | 9 | 483/500 | 420/500 | 9.7e-14 | +12.6 [+9.4, +16.1] |

**ON vs OFF: excluding episodes where either condition hit NEEDS MODEL or a re-ask**

| task | n | both | ON only | OFF only | both fail | ON | OFF | McNemar exact p | RD (pp) [95% CI] |
|---|---|---|---|---|---|---|---|---|---|
| cube_lifting | 98 | 97 | 0 | 0 | 1 | 97/98 | 97/98 | 1 | +0.0 [-3.7, +3.7] |
| cube_stack | 88 | 87 | 0 | 0 | 1 | 87/88 | 87/88 | 1 | +0.0 [-4.1, +4.1] |
| cube_restack | 86 | 83 | 1 | 0 | 2 | 84/86 | 83/86 | 1 | +1.2 [-3.0, +6.2] |
| two_arm_lift | 9 | 8 | 0 | 1 | 0 | 8/9 | 9/9 | 1 | -11.1 [-43.5, +20.2] |
| **pooled** | 281 | 275 | 1 | 1 | 4 | 276/281 | 276/281 | 1 | +0.0 [-1.6, +1.6] |

### Steps a model would have had to answer

| condition | task | replayed | NEEDS MODEL (hard stop) | with re-asks | what was missing (top) |
|---|---|---|---|---|---|
| on | cube_lifting | 100 | 0 | 0 |  |
| on | cube_stack | 100 | 0 | 1 |  |
| on | cube_restack | 100 | 0 | 0 |  |
| on | nut_assembly | 100 | 0 | 0 |  |
| on | two_arm_lift | 100 | 1 | 1 | replan after execution failure x1 |
| on | two_arm_handover | 100 | 16 | 16 | replan after execution failure x16 |
| off | cube_lifting | 100 | 1 | 2 | replan after execution failure x1 |
| off | cube_stack | 100 | 10 | 2 | replan after OBSTACLE check x9, replan after PLAN check x1 |
| off | cube_restack | 100 | 13 | 5 | replan after OBSTACLE check x7, replan after execution failure x4, replan after PLAN check x2 |
| off | nut_assembly | 100 | 30 | 85 | replan after OBSTACLE check x20, replan after execution failure x10 |
| off | two_arm_lift | 100 | 84 | 88 | replan after execution failure x81, grounder refine:pot_handle_1 x3 |
| off | two_arm_handover | 100 | 100 | 0 | grounder refine:hammer_handle_grip x100 |

## E1 factorised (reference: ON for `on-X`, OFF for `off+X`)

| task | condition | n | success | vs reference: both / ref only / cond only / neither | McNemar exact p | RD vs reference (pp) [95% CI] | NEEDS MODEL | with re-asks |
|---|---|---|---|---|---|---|---|---|
| nut_assembly | off+carry | 100 | 0/100 | 0 / 0 / 0 / 100 | 1 | +0.0 [-3.7, +3.7] | 30 | 85 |
| nut_assembly | off+clearance | 100 | 0/100 | 0 / 0 / 0 / 100 | 1 | +0.0 [-3.7, +3.7] | 30 | 85 |
| nut_assembly | off+grasp | 100 | 38/100 | 0 / 0 / 38 / 62 | 7.3e-12 | +38.0 [+28.4, +47.8] | 1 | 94 |
| nut_assembly | off+hold_down | 100 | 1/100 | 0 / 0 / 1 / 99 | 1 | +1.0 [-2.8, +5.4] | 30 | 86 |
| nut_assembly | off+insert_swap | 100 | 0/100 | 0 / 0 / 0 / 100 | 1 | +0.0 [-3.7, +3.7] | 30 | 85 |
| nut_assembly | off+insert_yaw | 100 | 0/100 | 0 / 0 / 0 / 100 | 1 | +0.0 [-3.7, +3.7] | 30 | 85 |
| nut_assembly | off+snap | 100 | 3/100 | 0 / 0 / 3 / 97 | 0.25 | +3.0 [-1.2, +8.5] | 30 | 81 |
| nut_assembly | on-carry | 100 | 96/100 | 95 / 1 / 1 / 3 | 1 | +0.0 [-4.4, +4.4] | 0 | 4 |
| nut_assembly | on-clearance | 100 | 96/100 | 96 / 0 / 0 / 4 | 1 | +0.0 [-3.4, +3.4] | 0 | 1 |
| nut_assembly | on-grasp | 100 | 2/100 | 2 / 94 / 0 / 4 | 1e-28 | -94.0 [-96.8, -86.4] | 30 | 82 |
| nut_assembly | on-hold_down | 100 | 96/100 | 94 / 2 / 2 / 2 | 1 | +0.0 [-5.1, +5.1] | 0 | 7 |
| nut_assembly | on-insert_swap | 100 | 91/100 | 90 / 6 / 1 / 3 | 0.12 | -5.0 [-11.4, +0.3] | 0 | 3 |
| nut_assembly | on-insert_yaw | 100 | 84/100 | 83 / 13 / 1 / 3 | 0.0018 | -12.0 [-20.0, -5.2] | 0 | 14 |
| nut_assembly | on-snap | 100 | 22/100 | 21 / 75 / 1 / 3 | 2e-21 | -74.0 [-81.4, -63.1] | 1 | 95 |
| two_arm_lift | off+crop | 100 | 12/100 | 12 / 1 / 0 / 87 | 1 | -1.0 [-4.5, +2.2] | 85 | 89 |
| two_arm_lift | off+grasp | 100 | 70/100 | 11 / 2 / 59 / 28 | 1.6e-15 | +57.0 [+45.3, +66.1] | 26 | 38 |
| two_arm_lift | off+reject | 100 | 14/100 | 12 / 1 / 2 / 85 | 1 | +1.0 [-3.2, +5.4] | 81 | 86 |
| two_arm_lift | off+relook | 100 | 11/100 | 11 / 2 / 0 / 87 | 0.5 | -2.0 [-6.2, +1.6] | 85 | 90 |
| two_arm_lift | off+snap | 100 | 22/100 | 6 / 7 / 16 / 71 | 0.093 | +9.0 [-0.4, +18.4] | 73 | 83 |
| two_arm_lift | on-crop | 100 | 94/100 | 94 / 1 / 0 / 5 | 1 | -1.0 [-5.1, +2.5] | 2 | 4 |
| two_arm_lift | on-grasp | 100 | 23/100 | 23 / 72 / 0 / 5 | 4.2e-22 | -72.0 [-79.4, -61.6] | 71 | 83 |
| two_arm_lift | on-reject | 100 | 92/100 | 91 / 4 / 1 / 4 | 0.38 | -3.0 [-8.7, +1.9] | 4 | 7 |
| two_arm_lift | on-relook | 100 | 95/100 | 95 / 0 / 0 / 5 | 1 | +0.0 [-3.3, +3.3] | 1 | 2 |
| two_arm_lift | on-snap | 100 | 75/100 | 75 / 20 / 0 / 5 | 1.9e-06 | -20.0 [-28.6, -12.4] | 21 | 29 |

## E2 pointing error vs simulator ground truth (first grounding, initial state)

| task | feature | n | measured by ON | raw lift: median / p90 3-D (xy) | OFF plane-fit lift: median / p90 3-D (xy) | ON measured: median / p90 3-D (xy) | plane differs from raw (>1 mm) | region miss raw / ON (median mm) |
|---|---|---|---|---|---|---|---|---|
| cube_lifting | red_cube_top | 99 | 99 | 8.8 / 19.1 (8.6 / 19.1) | 9.7 / 20.4 (9.7 / 20.4) | 0.0 / 0.1 (0.0 / 0.1) | 81/99 |  |
| cube_stack | green_cube_top | 100 | 96 | 7.5 / 16.1 (7.3 / 16.0) | 7.3 / 15.8 (7.3 / 15.8) | 0.0 / 0.1 (0.0 / 0.1) | 51/100 |  |
| cube_stack | red_cube_top | 100 | 98 | 5.3 / 12.9 (5.1 / 12.8) | 5.6 / 14.0 (5.6 / 14.0) | 0.0 / 0.1 (0.0 / 0.1) | 46/100 |  |
| cube_restack | green_cube_top | 98 | 98 | 6.1 / 13.6 (6.0 / 13.5) | 6.0 / 13.1 (6.0 / 13.1) | 0.0 / 0.1 (0.0 / 0.1) | 65/98 |  |
| cube_restack | red_cube_top | 25 | 3 | 17.5 / 20.4 (17.4 / 20.3) | 15.9 / 19.1 (15.7 / 19.0) | 16.6 / 34.0 (15.6 / 19.0) | 14/25 |  |
| nut_assembly | nut_grasp | 100 | 100 | 47.6 / 90.9 (46.5 / 90.9) | 48.0 / 90.9 (46.7 / 90.9) | 13.0 / 14.1 (13.0 / 14.1) | 27/100 | 0.0 / 0.0 (p90 6.6 / 0.0) |
| nut_assembly | nut_hole | 100 | 100 | 22.5 / 26.3 (10.8 / 20.1) | 22.6 / 26.3 (10.8 / 20.2) | 0.4 / 0.5 (0.4 / 0.5) | 13/100 |  |
| nut_assembly | nut_other | 1 | 0 | 46.5 / 46.5 (46.5 / 46.5) | 46.5 / 46.5 (46.5 / 46.5) | 46.5 / 46.5 (46.5 / 46.5) | 0/1 |  |
| nut_assembly | peg_top | 100 | 100 | 10.0 / 60.1 (10.0 / 20.4) | 10.0 / 60.1 (10.0 / 20.4) | 0.6 / 8.5 (0.6 / 8.5) | 5/100 |  |
| two_arm_lift | pot_handle0 | 97 | 97 | 29.3 / 114.7 (27.3 / 74.5) | 29.4 / 121.1 (28.1 / 78.6) | 22.1 / 53.9 (22.1 / 53.9) | 74/97 | 13.8 / 1.4 (p90 103.0 / 31.2) |
| two_arm_lift | pot_handle1 | 97 | 97 | 31.3 / 160.0 (29.5 / 114.5) | 31.4 / 164.4 (31.4 / 115.1) | 26.3 / 86.9 (26.3 / 86.9) | 78/97 | 10.6 / 1.4 (p90 144.4 / 75.0) |
| two_arm_handover | hammer_free_end (coarse pixel only) | 100 | 100 | 219.0 / 258.5 (217.2 / 258.4) | 215.4 / 253.8 (213.7 / 253.6) | 4.8 / 6.1 (3.7 / 4.7) | 89/100 |  |
| two_arm_handover | hammer_grip (coarse pixel only) | 100 | 100 | 37.0 / 137.2 (34.5 / 132.3) | 35.3 / 133.0 (34.6 / 126.8) | 13.8 / 33.0 (13.2 / 32.2) | 78/100 | 13.8 / 4.6 (p90 45.9 / 5.5) |

### Outcome vs first-grounding error

| task | worst raw-lift error (3-D) of the episode's first grounding | episodes | ON success (saved run) | OFF success / OFF replayable without a model step (paired replay) | ON measured error median (mm) |
|---|---|---|---|---|---|
| cube_lifting | 0-5 mm | 26 | 26/26 | 26/26 | 0.0 |
| cube_lifting | 5-10 mm | 29 | 29/29 | 29/29 | 0.0 |
| cube_lifting | 10-20 mm | 36 | 36/36 | 36/36 | 0.0 |
| cube_lifting | 20-40 mm | 8 | 8/8 | 7/7 | 0.0 |
| cube_stack | 0-5 mm | 18 | 18/18 | 17/17 | 0.0 |
| cube_stack | 5-10 mm | 34 | 33/34 | 29/29 | 0.0 |
| cube_stack | 10-20 mm | 42 | 41/42 | 38/38 | 0.0 |
| cube_stack | 20-40 mm | 5 | 5/5 | 4/5 | 0.2 |
| cube_stack | 40- mm | 1 | 0/1 | 0/1 | 99.9 |
| cube_restack | 0-5 mm | 30 | 30/30 | 30/30 | 0.0 |
| cube_restack | 5-10 mm | 31 | 31/31 | 26/26 | 0.0 |
| cube_restack | 10-20 mm | 32 | 28/32 | 23/25 | 13.6 |
| cube_restack | 20-40 mm | 5 | 5/5 | 4/4 | 19.4 |
| nut_assembly | 10-20 mm | 1 | 1/1 | 0/1 | 12.9 |
| nut_assembly | 20-40 mm | 28 | 27/28 | 0/21 | 13.2 |
| nut_assembly | 40- mm | 71 | 69/71 | 0/48 | 12.9 |
| two_arm_lift | 10-20 mm | 12 | 12/12 | 2/2 | 11.3 |
| two_arm_lift | 20-40 mm | 38 | 38/38 | 2/2 | 30.9 |
| two_arm_lift | 40- mm | 47 | 43/47 | 9/12 | 56.3 |
| two_arm_handover | 20-40 mm | 4 | 4/4 | 0/0 | 28.0 |
| two_arm_handover | 40- mm | 96 | 94/96 | 0/0 | 13.6 |

## Evidence of zero model calls

* Every process was started through `nocred.sh`, which unsets all AWS credential variables and points the AWS config and
  credentials files at /dev/null.
* In-process guard: botocore `BaseClient._make_api_call` raises and counts. Across all **3,979 replayed episode rows**
  (all conditions, including the archived first validation and the stopped handover runs), `aws_attempts` = 0 and
  `llm_calls` = 0. No log contains a refused AWS call.
* The pipeline's LLM is a `ScriptedLLM.__new__` shell with no client. Planner calls read `plan_N.json` and grounder
  calls read `transcript.json`.

## Files

* `e1/<cond>/<task>.jsonl`: one row per episode, holding the outcome, NEEDS MODEL, re-asks, fidelity (subtask log and
  keypoint deviation from the original), the scene image diff, and every grounding (pixel, raw / plane / measured /
  stored point, simulator ground truth).
* `e1-val10-fifo/`: the first 10-episode validation (the earlier FIFO answer lookup; identical outcomes).
* `e1-handover-stopped/`: partial handover factor runs. Stopped because fidelity was 74%; do not use.
* `sizes/<task>.json`: fitted object sizes and fit quality per episode.
* `tables.md` (generated by `scripts/capgym/replay_analysis.py`), `e2_points.jsonl` (per-point errors),
  `worktree.diff`, `logs/`, and `jobs_*.txt` with `run_jobs.sh` and `nocred.sh` to rerun.
* Wall time: about 2 h elapsed (22:40-00:43), 29.5 k process-seconds of replay plus size fitting. Up to 6 processes
  ran at once, with thread counts pinned to 1.
