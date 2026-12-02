# Live paired runs on public-v10 starts (plan, fixed before any counted episode)

Code: branch `exp/live-paired`, tag `bench-robosuite-v10b` = tag `bench-robosuite-v10` plus new code paths that run only
behind new flags (defaults unchanged):

* `run_robosuite.py --init-from <label dir> [--init-sizes <dir>]`: each episode starts from that label's saved start
  (`<task>/epNNN/initial_qpos.npy`), restored as the paired replay does (`scripts/capgym/fit_sizes.py: restore_initial`,
  copied unchanged from the replay worktree). For two_arm_handover the hammer sizes robosuite draws at random are not in
  initial_qpos; they come from the replay's fits to each episode's saved `scene.png`
  (`configs/capgym/init_sizes/public-v10/`, density / friction at range midpoints). Nut assembly and two-arm lift have
  fixed sizes. Each record carries `init_from` and `init_episode_dir`.
* `run_robosuite.py --geometry-mode mask` (`pipeline.geometric_grounding_mode: mask`): measurement OFF, plus a generic
  baseline. Each pointed keypoint (except wipe areas and points meant for the bare table, which OFF also leaves alone)
  is placed at the top-surface centroid of the depth/colour connected region its pixel lands on
  (`perception/geometry.py: mask_region`, no object- or part-specific code); a hand lowered onto such a grasp point
  closes across the region's principal horizontal axis (eef_y at 90 deg to it, as ON uses its measured axis). Nothing
  else differs from OFF. No region found: the model's own point, as OFF.

Model, prompts, instructions, CaP-X judge, max steps: as public-v10 (Claude Sonnet 4.5 on Bedrock, CaP-X
`task_completed()` is the only judge).

## Experiment 1: live OFF, paired with saved ON

* `--agent dooms --no-geometry --init-from runs/frozen-v10/runs/capgym_robosuite/public-v10 --tasks two_arm_lift
  two_arm_handover --episodes 50 --label live-off-paired` (episodes 0-49).
* Paired with the saved ON outcome of the same episode in public-v10.
* Analysis per task: 2x2 table (both / ON only / OFF only / neither); McNemar exact two-sided p (binomial on the
  discordant pairs); risk difference OFF - ON with a 95% Newcombe paired CI (Newcombe 1998, method 10, Wilson score
  limits). Also pooled over the two tasks (descriptive).

## Experiment 2: mask baseline

* `--geometry-mode mask --init-from <public-v10> --tasks nut_assembly two_arm_lift two_arm_handover --episodes 40
  --label live-mask` (episodes 0-39).
* Mask vs ON: paired with saved public-v10 ON, same analysis as Experiment 1.
* Mask vs OFF: two-arm tasks paired with Experiment 1's live OFF (episodes 0-39), same analysis. Nut assembly: there is
  no live paired OFF. The zero-cost paired replay OFF (`runs/replay-v10-out/e1/off/nut_assembly.jsonl`, same starts) is
  available and is used, paired on the episodes it determined (it marks 14 of 0-39 NEEDS MODEL, undetermined, and those
  are left out; most others needed re-asks). The saved unpaired live OFF (public-v10-off, 0/20) is reported beside it.
  Which one each number comes from is stated in the results.

## Rules

* Counted runs only from the clean tagged tree (the runner refuses a dirty tree without `--dev`); smoke tests are
  `--dev` under separate labels and never counted.
* InfrastructureDown episodes are not recorded and are re-run (within budget). Any other crash is a failure with its
  reason kept, as in public-v10.
* An episode is analysed only if both members of its pair exist. If a budget stops a label early, the analysis covers
  the episodes completed, and says so.
* Restore check before counting: restored starts must match the saved `scene.png` (pixel difference) and the saved
  object poses; stop if not.

## Caveats (stated with every result)

* ON outcomes come from the earlier public-v10 run (same code commit and model); the new condition is a new live run.
  Model sampling differs between the two, so a pair differs by condition AND by a fresh model draw. This is not a
  same-draw counterfactual (the paired replay is that, for its own limits).
* Handover's hammer sizes are fitted (about 1 mm radius, a few mm length), density and friction fixed at midpoints; so
  handover starts are close to, not identical with, the saved ones.
* The mask baseline is one simple generic design, not the best possible segmentation method.

## Budget

Hard total cap $100 in model cost (raised from $80 by the user before any counted episode), smoke tests included.
Smoke tests at most about $5. Experiment 1 `--budget 42`; Experiment 2 `--budget` = min(50, 100 - total spent so far -
a margin for in-flight episodes), set at launch. The runner checks a label's budget before each episode, so a label can
pass its budget by at most the episodes already running. Stop when the cap is reached; report what was done. Stop
without spending if cost per episode exceeds $0.45 in the smoke tests, if errors are systematic, or if the restore check
fails.

## Amendment (before any counted episode)

* Smoke tests ($3.99, `--dev`, labels smoke-off / smoke-mask) showed the mask seed could land on a depth-edge pixel
  (blended colour) and find no region. Fixed generically: the seed and its colour come from pixels with no height step
  (`mask_region` step 2). Tag `bench-robosuite-v10b` was moved to this commit; nothing counted ran on the earlier one.
* Budget: Experiment 1 runs first; Experiment 2's `--budget` is set at its launch to 100 - total spent - 3 (margin for
  in-flight episodes), at most 55. Each label runs as two runner processes over halves of the episode range (4 workers).
* Restore fidelity (zero-cost check, before Experiment 2; Experiment 1 already used the same restore): nut assembly and
  two-arm lift objects have identical geom sizes, positions, friction and masses on every reset (checked over 4 resets),
  their restored qpos equals the saved one exactly, and their rendered start matches scene.png (nut: 0 differing pixels;
  pot: 2-8 non-robot pixels > 30, the rest is sub-mm arm settling). Home: single-arm home = the saved start pose
  (restore_initial), two-arm home is the fixed look posture. two_arm_handover pairing is APPROXIMATE: hammer sizes fitted
  to scene.png (about 1 mm), mass and friction unknown (range midpoints); the paired replay reproduced saved handover
  outcomes only 74% of the time with this restore. Handover results are reported as approximately paired.
