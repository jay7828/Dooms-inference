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
