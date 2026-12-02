### healthy (cropking_nft46): 10 trials per policy (seeds 0, 1, 2, 3, 4, 5, 6, 7, 8, 9)

| Policy | Views | Coverage R at the end | AUC@15 | R@10 | Arm energy (J) | Arm time (s) | Failed moves |
|---|---|---|---|---|---|---|---|
| SSL-Semantic-NBV voxel planner (theirs) | 15.0 | 0.634 ± 0.011 | 0.502 ± 0.006 | 0.602 ± 0.010 | 25.9 ± 0.9 | 110 ± 9 | 0 |
| semantic (ours) | 10.6 | 0.583 ± 0.016 | 0.469 ± 0.013 | 0.570 ± 0.011 | 14.5 ± 1.0 | 45 ± 4 | 0 |
| predefined sweep | 15.0 | 0.559 ± 0.022 | 0.397 ± 0.009 | 0.442 ± 0.013 | 20.6 ± 0.9 | 75 ± 9 | 0 |
| random | 15.0 | 0.604 ± 0.020 | 0.484 ± 0.020 | 0.547 ± 0.023 | 25.8 ± 1.8 | 99 ± 5 | 1 |

Two-sided Mann-Whitney U, SSL-Semantic-NBV's planner against each policy:

| Against | Coverage R at the end | AUC@15 | R@10 | Arm energy (J) | Arm time (s) |
|---|---|---|---|---|---|
| semantic (ours) | < 0.001 | 0.003 | < 0.001 | < 0.001 | < 0.001 |
| predefined sweep | < 0.001 | < 0.001 | < 0.001 | < 0.001 | < 0.001 |
| random | 0.028 | 0.427 | < 0.001 | 0.571 | 0.104 |

Their arm control (MoveIt pose goal): 150 of 150 views reached by the pose goal, 0 by the joint-goal fallback. Their planner: 2196 ± 59 ms per choice (median 2192, max 3006), 140 choices.

At an equal arm-energy budget (the value after the last view within the budget), mean ± 95 % CI:

| Policy | coverage R at 10 J | coverage R at 15 J | coverage R at 20 J |
|---|---|---|---|
| SSL-Semantic-NBV voxel planner (theirs) | 0.495 ± 0.024 | 0.574 ± 0.013 | 0.608 ± 0.011 |
| semantic (ours) | 0.509 ± 0.025 | 0.573 ± 0.011 | 0.583 ± 0.016 |
| predefined sweep | 0.385 ± 0.020 | 0.438 ± 0.016 | 0.535 ± 0.017 |
| random | 0.471 ± 0.028 | 0.520 ± 0.020 | 0.570 ± 0.017 |
