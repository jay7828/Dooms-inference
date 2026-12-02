# Pointing-error study: plan (written 2026-12-02, before any run of the study)

> **Credit:** the same four-agent, task-axis design was published first as GTA-2 (Seker, Aggarwal, Wickramarachchi, Francis, Kroemer, [arXiv 2609.09808](https://arxiv.org/abs/2609.09808); see also GTA-1, [arXiv 2505.11680](https://arxiv.org/abs/2505.11680)). We credit it as prior work and do not claim the design as new; what this repository adds is listed under [Credit and prior work](https://github.com/jay7828/Dooms-inference#credit-and-prior-work).

Question: how does pointing error change the success of a zero-shot manipulation pipeline, and how much does geometric
measurement recover? No model calls; a stand-in gives fixed plans and points at the true feature + Gaussian pixel noise.

## Design
- Tasks: the 7 CaP-Gym robosuite tasks, fresh random scenes (robosuite ignores seeds, so conditions do not share scenes).
  Judge: CaP-X task_completed(). Step budgets as in the benchmark.
- Factor 1, noise: sigma = 0, 2, 4, 6, 8 px (per image axis, per keypoint, per grounding; the zoom step keeps the same error).
- Factor 2, geometry ON (as in v8) or OFF (position = the pointed pixel lifted with depth and a plane fit; no face centring, opening /
  post / grasp search, bar or handle measurement, held re-measurement, workspace crop). Everything else is identical,
  including retries, the release check and the plan. The plan names the finger direction in both conditions.
- 40 episodes per cell: 7 x 5 x 2 x 40 = 2800. No run is discarded except simulator crashes, which are reported.
- spill_wipe: OFF means a single pointed spot, so it cannot pass by construction. Reported separately, not pooled.

## Analysis
- Primary: per task, ON vs OFF at sigma = 4 px, two-sided Fisher exact test, Holm correction over the 6 pooled tasks.
- Secondary: success vs sigma (Wilson 95% CI), vs the first-grounding error in mm (logistic fit per task and condition); pooled mean over
  the 6 tasks; mean number of regrounds. All cells are reported.
- What would count against the idea: no significant gain at 4 px in most tasks, or a loss at sigma = 0 (geometry harming good points).

## Known before the study (not blind)
The geometry code was developed on these tasks, and spot checks of the two-arm and wipe tasks at 0, 3 and 6 px and of the cube and nut
tasks by replay were already run with geometry ON. Plans for the study are hand-written. Real errors of a model are not
Gaussian (it also points at the wrong part); the study says nothing about that, nor about planning.

## Amendment 1 (before the study run; after a 4-episode plumbing check at sigma = 0)
With geometry OFF, nut_assembly and two_arm_lift failed 4/4 with perfect points: the plan's finger direction relied on a measured edge.
That would be an unfair OFF condition. The finger direction now comes from two pointed keypoints in both conditions
(nut: hole -> handle; pot: handle 0 -> handle 1; hammer: grip -> free end). Cubes keep their top-face edge (available in both).
The plumbing episodes (runs/study/plumbing*) are not part of the study.

## Amendment 2: sensor errors (written while the main study was running, before looking at any of its results)
At sigma = 4 px, ON and OFF, the 6 pooled tasks, 40 episodes per cell, each error alone:
depth noise 2 mm and 5 mm (Gaussian, independent per pixel); camera pose error 0.5 deg + 5 mm and 1 deg + 10 mm (random
direction, fixed per episode, not told to the system, no self-calibration). Compared with the main study's 4 px cells.

## Live part and gates (fixed before any of it was run)
- Gate 1: ON significantly better than OFF at 4 px on at least 3 of the 6 tasks (primary test), and not significantly worse at 0 px on any.
- Gate 2: live check on the frozen tag, 10 restack and 10 handover episodes, each at least 8/10. Not counted in the benchmark.
- Full benchmark: 7 tasks x 100 on the same tag; live OFF (--no-geometry): 7 tasks x 20.
- Gate 3: 7-task mean of the full benchmark at least 85%, and live ON vs OFF (pooled over the 6 tasks, ON = the benchmark) p < 0.05
  in a Cochran-Mantel-Haenszel test stratified by task.
- Infrastructure failures (network, throttling, credentials) are waited out; episodes hit by them are not recorded and are rerun.

## Interim rule for the full benchmark (2026-12-02, before any v9 episode was run)
After 50 episodes of every task, one check: continue to 100 only if the 7-task mean is at least 80%; otherwise stop and report the
partial result. This can only stop the run for poor results, which biases the mean of completed runs slightly upward; it will be disclosed.
Gate 3's test is computed on the 100 episodes. No code change at the interim check.

## Result of Gate 1 (2026-12-02, 2:10 AM): FAIL
2800 episodes, no crashes. At 4 px ON is significantly better on 2 of 6 tasks (handover 40/40 vs 25/40, nut 37/40 vs 25/40; Holm p < 0.02);
the rule needed 3. Not worse at 0 px anywhere. The paid steps were not started. Full output: pointing-error-results.txt.

## Result of amendment 2, sensor errors (2026-12-02): 1920 episodes, no crashes
Mean of 6 tasks at 4 px, ON/OFF: no sensor error 98.8/87.5%, depth 2 mm 98.3/80.4%, depth 5 mm 96.7/77.5%,
camera 0.5 deg + 5 mm 95.4/82.5%, camera 1 deg + 10 mm 73.3/65.0%.
- Depth noise: ON vs OFF significant on nut and handover only (as in the main study). ON not significantly below its noise-free cells.
- Camera 0.5 deg + 5 mm: significant on nut only; handover ON falls from 40/40 to 31/40.
- Camera 1 deg + 10 mm: ON vs OFF significant on no task; ON falls on nut (17/40), two-arm lift (25/40) and handover (18/40).
  The geometry measures in the wrong frame, so it cannot correct a calibration error.
- Cubes: no significant ON/OFF difference in any condition.
- Choices made at analysis time (the amendment only said "compared"): Fisher two-sided, Holm over 6 tasks within each comparison.
- Depth noise is independent per pixel, which fits average away; real sensors have correlated errors. The camera error is constant per episode.
- Gate 1 is unaffected (FAIL). Full output: sensor-error-results.txt (scripts/capgym/sensor_error_analysis.py).

## Result: public benchmark (bench-robosuite-v10, commit 802e037) and Gate 3
Run 2026-12-02, Claude Sonnet 4.5 on Bedrock, frozen worktree, one commit and one model in every record, episodes 0-99 per task,
no infrastructure events. Interim check at 50 episodes (96.6%, rule: continue if >= 80%). Code changed v9 -> v10 after failed live
checks (see above); Gate 1 had failed and the run went ahead by the user's decision.

| Task | ON (benchmark) | Wilson 95% | OFF (live, 20) | Fisher p |
|---|---|---|---|---|
| cube_lifting | 99/100 | 95-100 | 20/20 | 1 |
| cube_stack | 97/100 | 92-99 | 20/20 | 1 |
| cube_restack | 94/100 | 88-97 | 17/20 | 0.17 |
| nut_assembly | 97/100 | 92-99 | 0/20 | 6e-20 |
| spill_wipe | 99/100 | 95-100 | 0/20 (by construction: one spot, no area) | not pooled |
| two_arm_lift | 96/100 | 90-98 | 4/20 | 7e-13 |
| two_arm_handover | 98/100 | 93-99 | 3/20 | 1e-15 |

7-task mean 97.1%; model cost $111.46 (benchmark) + $35.39 (OFF). Gate 3: mean >= 85% and CMH over the 6 pooled tasks
p = 4e-47 (continuity corrected; MH odds ratio 26.6). PASS. OFF ran after ON on the same commit; scenes differ (robosuite ignores
seeds), so the two arms are not paired.
