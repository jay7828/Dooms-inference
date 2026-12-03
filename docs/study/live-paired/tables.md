## Experiment 1: live OFF vs saved ON (episodes 0-49)

| comparison (new vs ref) | pairs | ref solved | new solved | both | ref only | new only | neither | McNemar exact p | RD new - ref, 95% Newcombe CI |
|---|---|---|---|---|---|---|---|---|---|
| two_arm_lift: OFF vs ON | 50 | 48/50 | 14/50 | 13 | 35 | 1 | 1 | 1.1e-09 | -68.0 pp [-79.2, -50.6] |
| two_arm_handover: OFF vs ON | 50 | 48/50 | 0/50 | 0 | 48 | 0 | 2 | 7.1e-15 | -96.0 pp [-98.9, -84.2] |
| pooled (descriptive) | 100 | 96 | 14 | 13 | 83 | 1 | 3 | 8.8e-24 | -82.0 pp [-88.1, -71.7] |

## Experiment 2: mask baseline (episodes 0-39)

| comparison (new vs ref) | pairs | ref solved | new solved | both | ref only | new only | neither | McNemar exact p | RD new - ref, 95% Newcombe CI |
|---|---|---|---|---|---|---|---|---|---|
| nut_assembly: mask vs ON | 40 | 37/40 | 0/40 | 0 | 37 | 0 | 3 | 1.5e-11 | -92.5 pp [-97.4, -77.3] |
| two_arm_lift: mask vs ON | 40 | 39/40 | 23/40 | 23 | 16 | 0 | 1 | 3.1e-05 | -40.0 pp [-55.1, -24.2] |
| two_arm_handover: mask vs ON | 40 | 38/40 | 0/40 | 0 | 38 | 0 | 2 | 7.3e-12 | -95.0 pp [-98.6, -80.5] |
| two_arm_lift: mask vs live OFF (Exp 1) | 40 | 12/40 | 23/40 | 6 | 6 | 17 | 11 | 0.035 | +27.5 pp [+4.7, +46.8] |
| two_arm_handover: mask vs live OFF (Exp 1) | 40 | 0/40 | 0/40 | 0 | 0 | 0 | 40 | 1 | +0.0 pp [-8.8, +8.8] |
| nut_assembly: mask vs replay OFF (determined eps) | 26 | 0/26 | 0/26 | 0 | 0 | 0 | 26 | 1 | +0.0 pp [-12.9, +12.9] |

nut_assembly saved live OFF (public-v10-off, unpaired, different scenes): 0/20 solved. Mask live (0-39): 0/40.

## Costs and failure causes

| label | task | n | solved | $ total | $/ep | max $/ep | mean wall s |
|---|---|---|---|---|---|---|---|
| live-mask | nut_assembly | 40 | 0 | 15.27 | 0.382 | 0.673 | 138 |
| live-mask | two_arm_handover | 40 | 0 | 18.14 | 0.454 | 0.638 | 180 |
| live-mask | two_arm_lift | 40 | 23 | 11.21 | 0.280 | 0.486 | 110 |
| live-off-paired | two_arm_handover | 50 | 0 | 21.89 | 0.438 | 0.636 | 170 |
| live-off-paired | two_arm_lift | 50 | 14 | 15.26 | 0.305 | 0.410 | 122 |
| smoke-mask | nut_assembly | 2 | 0 | 0.84 | 0.422 | 0.576 | 160 |
| smoke-mask | two_arm_handover | 2 | 0 | 0.94 | 0.468 | 0.479 | 197 |
| smoke-mask | two_arm_lift | 2 | 0 | 0.64 | 0.320 | 0.320 | 144 |
| smoke-off | two_arm_handover | 2 | 0 | 0.86 | 0.430 | 0.478 | 244 |
| smoke-off | two_arm_lift | 2 | 0 | 0.71 | 0.357 | 0.374 | 150 |

Total model cost of all labels in this worktree (smoke + counted): $85.76

**live-mask / nut_assembly** failures (40):
- 34 x CaP-X step budget used up
- 6 x no error reported (CaP-X judge: not completed)

**live-mask / two_arm_handover** failures (40):
- 20 x motion timed out (not converged) [approach]
- 12 x motion stalled (target probably out of reach) [approach]
- 5 x agent / runtime error
- 1 x motion timed out (not converged) [other]
- 1 x motion stalled (target probably out of reach) [grasp]
- 1 x grasp missed (closed on nothing)

**live-mask / two_arm_lift** failures (17):
- 13 x motion stalled (target probably out of reach) [approach]
- 4 x motion stalled (target probably out of reach) [grasp]

**live-off-paired / two_arm_handover** failures (50):
- 15 x motion stalled (target probably out of reach) [approach]
- 13 x motion stalled (target probably out of reach) [grasp]
- 11 x motion timed out (not converged) [approach]
- 4 x dropped the held object
- 3 x agent / runtime error
- 2 x motion timed out (not converged) [hand]
- 2 x no error reported (CaP-X judge: not completed)

**live-off-paired / two_arm_lift** failures (36):
- 23 x motion stalled (target probably out of reach) [approach]
- 8 x motion stalled (target probably out of reach) [grasp]
- 2 x dropped the held object
- 2 x motion stalled (target probably out of reach) [lower]
- 1 x grasp missed (closed on nothing)
