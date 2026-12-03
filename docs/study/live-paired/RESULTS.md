# Live paired runs on public-v10 starts: OFF (Experiment 1) and generic mask baseline (Experiment 2)

Plan: `docs/study/live-paired-plan.md` (branch `exp/live-paired`, worktree `runs/live-v10b`), fixed before any counted
episode. Code tag `bench-robosuite-v10b` = commit 30891ad (Experiment 1 ran on it). Experiment 2 ran on fe05c3f, which
is 30891ad plus a docs-only plan amendment (restore fidelity per task). Model: Claude Sonnet 4.5 on Bedrock, as in public-v10.
The CaP-X `task_completed()` judge is the only judge. Analysis: `analyze.py` here (tables also in `tables.md`).

## Restore check (`--init-from`)

* Restore = `fit_sizes.restore_initial`, ported unchanged from the paired-replay worktree: reset, fitted object sizes
  (handover hammer only), saved `initial_qpos.npy`, home = saved start pose (single arm; two-arm home is the fixed
  look posture).
* Zero-cost check (`scripts/capgym/init_check.py`, episodes 0-2 per task, plus the 10 smoke episodes end to end):
  * restored qpos equals the saved one exactly (max difference 0.0); object body positions equal the saved free-joint poses;
  * nut_assembly: rendered start = saved scene.png pixel for pixel (0 differing pixels);
  * two_arm_lift: mean abs difference 0.2-0.46 grey levels, about 700-1400 pixels > 30, and all but 2-8 of them on the
    robot arms (sub-mm settling of the go-home move). The pot is identical;
  * two_arm_handover: about 0.4-0.55 mean, 43-153 non-robot pixels > 30 along the hammer outline (fitted sizes);
  * nut and pot geom sizes, positions, friction and masses are identical on every reset (4 resets checked); only the
    hammer is randomised (sizes up to 1.1 cm and mass change 0.1 kg between resets), so it gets the fitted sizes.
* **Handover pairing is approximate**: sizes fitted to about 1 mm, mass and friction unknown (range midpoints). The
  paired replay reproduced the saved handover outcomes only 74% of the time with this restore.

## Smoke tests (`--dev`, never counted): $3.99

2 episodes for each of the 5 task/condition combinations; all 10 failed. Restores matched (above). Cost per episode was
$0.32-0.58, mean $0.40 (OFF $0.39, mask $0.40), under the $0.45 stop line on average, though 4 single episodes were above
it. The mask images (`<ep>/pN_mask.png`) showed sensible regions: pot handles and the hammer handle segmented on their
own by colour and depth, the nut segmented whole, with its centroid in the hole, which is what a generic region does. One
bug was found and fixed before any counted episode: the seed could land on a depth-edge pixel with a blended colour and
find no region. The fix seeds on pixels without a height step and is recorded in a plan amendment.

## Experiment 1: live OFF vs saved ON, episodes 0-49 (100/100 run, no outages)

| comparison (new vs ref) | pairs | ref solved | new solved | both | ref only | new only | neither | McNemar exact p | RD new - ref, 95% Newcombe CI |
|---|---|---|---|---|---|---|---|---|---|
| two_arm_lift: OFF vs ON | 50 | 48/50 | 14/50 | 13 | 35 | 1 | 1 | 1.1e-09 | -68.0 pp [-79.2, -50.6] |
| two_arm_handover: OFF vs ON (approx. paired) | 50 | 48/50 | 0/50 | 0 | 48 | 0 | 2 | 7.1e-15 | -96.0 pp [-98.9, -84.2] |
| pooled (descriptive) | 100 | 96 | 14 | 13 | 83 | 1 | 3 | 8.8e-24 | -82.0 pp [-88.1, -71.7] |

Context: saved unpaired live OFF (public-v10-off, other scenes) was lift 4/20 and handover 3/20. The zero-cost paired
replay OFF over episodes 0-49 was lift 8/9 determined (41 NEEDS MODEL) and handover 0 determined.

## Experiment 2: generic mask baseline, episodes 0-39 (120/120 run, no outages)

| comparison (new vs ref) | pairs | ref solved | new solved | both | ref only | new only | neither | McNemar exact p | RD new - ref, 95% Newcombe CI |
|---|---|---|---|---|---|---|---|---|---|
| nut_assembly: mask vs ON | 40 | 37/40 | 0/40 | 0 | 37 | 0 | 3 | 1.5e-11 | -92.5 pp [-97.4, -77.3] |
| two_arm_lift: mask vs ON | 40 | 39/40 | 23/40 | 23 | 16 | 0 | 1 | 3.1e-05 | -40.0 pp [-55.1, -24.2] |
| two_arm_handover: mask vs ON (approx. paired) | 40 | 38/40 | 0/40 | 0 | 38 | 0 | 2 | 7.3e-12 | -95.0 pp [-98.6, -80.5] |
| two_arm_lift: mask vs live OFF (Exp 1) | 40 | 12/40 | 23/40 | 6 | 6 | 17 | 11 | 0.035 | +27.5 pp [+4.7, +46.8] |
| two_arm_handover: mask vs live OFF (Exp 1) | 40 | 0/40 | 0/40 | 0 | 0 | 0 | 40 | 1 | +0.0 pp [-8.8, +8.8] |
| nut_assembly: mask vs **paired-replay** OFF (26 determined eps) | 26 | 0/26 | 0/26 | 0 | 0 | 0 | 26 | 1 | +0.0 pp [-12.9, +12.9] |

Nut OFF: there is no live paired OFF. The row above uses the zero-cost paired replay OFF (`runs/replay-v10-out/e1/off`),
which leaves 14 of episodes 0-39 undetermined (NEEDS MODEL); those are left out. The saved unpaired live OFF
(public-v10-off) was 0/20.

In short, the generic region recovers part of the gap on two-arm lift (mask 23/40 vs OFF 12/40 vs ON 39/40) but none on
nut assembly or handover (0/40 each).

Mask coverage: a region was found for 130 of 132 nut grounding calls and 158 of 171 lift calls, but only 79 of 225
handover calls (the rest fell back to the model's point, as OFF). Two structural failures of a centroid-per-region
design showed up:
(1) nut: the whole nut is one region and its centroid lies in the hole, so the grasp lands on nothing
(34/40 failures are the CaP-X step budget running out);
(2) handover: the grip point and the free end both land on the handle's one region and get the same centroid, so the
handover direction vector has zero length (2 episodes crashed this way, and it probably hurts others).

## Costs

| label | task | n | solved | $ total | $/ep | max $/ep | mean wall s |
|---|---|---|---|---|---|---|---|
| live-off-paired | two_arm_lift | 50 | 14 | 15.26 | 0.305 | 0.410 | 122 |
| live-off-paired | two_arm_handover | 50 | 0 | 21.89 | 0.438 | 0.636 | 170 |
| live-mask | nut_assembly | 40 | 0 | 15.27 | 0.382 | 0.673 | 138 |
| live-mask | two_arm_lift | 40 | 23 | 11.21 | 0.280 | 0.486 | 110 |
| live-mask | two_arm_handover | 40 | 0 | 18.14 | 0.454 | 0.638 | 180 |
| smoke (5 combos x 2, --dev) | | 10 | 0 | 3.99 | 0.399 | 0.576 | |

**Total model cost: $85.76** (smoke $3.99 + Experiment 1 $37.15 + Experiment 2 $44.62), under the $100 cap (raised
from $80 before any counted episode; the $80 cap would have truncated Experiment 2). No infrastructure outages, so no
re-runs were needed. Per-label budgets: Experiment 1 $42, Experiment 2 $54; neither was reached.

## Failure causes (from the error fields, keyword classes)

* live OFF lift (36): 33 motion stalled (target out of reach; 23 on approach, 8 on grasp, 2 on lower), 2 dropped, 1 grasp missed.
* live OFF handover (50): 28 stalled (15 approach, 13 grasp), 13 timed out, 4 dropped, 3 planner errors (skill
  generator used an unknown keypoint), 2 finished without the judge accepting.
* mask nut (40): 34 CaP-X step budget used up, 6 finished without the judge accepting.
* mask lift (17): 17 stalled (13 approach, 4 grasp).
* mask handover (40): 21 timed out, 13 stalled, 3 planner errors (unknown keypoint), 2 zero-length grip-to-free-end
  vector (the collapse above), 1 grasp missed.

## Caveats

* ON outcomes come from the earlier public-v10 run (same code and model). Each pair differs by condition AND by a fresh
  model draw, so this is not a same-draw counterfactual.
* Handover pairs are approximate (fitted hammer sizes, unknown mass and friction).
* Nut mask vs OFF uses replay OFF on 26 determined episodes; a live paired nut OFF was not run (not in the plan).
* The mask baseline is one simple, object-agnostic design (one region, centroid and principal axis), not the best
  possible segmentation method. Finger direction: grasps close across the region's principal horizontal axis (the same
  way ON uses its measured axis); everything else is as OFF.
* Experiment 2 records carry commit fe05c3f (the tag plus a docs-only commit), not the tag's 30891ad.
