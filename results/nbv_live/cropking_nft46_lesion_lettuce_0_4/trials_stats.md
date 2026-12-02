### diseased (cropking_nft46_lesion_lettuce_0_4): 10 trials per policy (seeds 0, 1, 2, 3, 4, 5, 6, 7, 8, 9)

| Policy | Views | Coverage R at the end | AUC@15 | R@10 | Arm energy (J) | Arm time (s) | Lesion recall at the end | Lesion AUC@15 | L@10 | Failed moves |
|---|---|---|---|---|---|---|---|---|---|---|
| SSL-Semantic-NBV voxel planner (theirs) | 15.0 | 0.616 ± 0.014 | 0.485 ± 0.012 | 0.582 ± 0.017 | 26.5 ± 1.0 | 110 ± 8 | 0.812 ± 0.019 | 0.657 ± 0.018 | 0.780 ± 0.024 | 0 |
| semantic (ours) | 12.7 | 0.568 ± 0.023 | 0.450 ± 0.027 | 0.539 ± 0.021 | 18.2 ± 1.8 | 52 ± 5 | 0.761 ± 0.025 | 0.611 ± 0.032 | 0.734 ± 0.024 | 0 |
| predefined sweep | 15.0 | 0.529 ± 0.021 | 0.361 ± 0.011 | 0.396 ± 0.011 | 20.3 ± 0.8 | 74 ± 8 | 0.721 ± 0.021 | 0.525 ± 0.013 | 0.569 ± 0.013 | 1 |
| random | 15.0 | 0.569 ± 0.023 | 0.450 ± 0.023 | 0.519 ± 0.028 | 25.8 ± 1.3 | 93 ± 8 | 0.755 ± 0.032 | 0.615 ± 0.032 | 0.703 ± 0.038 | 1 |

Two-sided Mann-Whitney U, SSL-Semantic-NBV's planner against each policy:

| Against | Coverage R at the end | AUC@15 | R@10 | Arm energy (J) | Arm time (s) | Lesion recall at the end | Lesion AUC@15 | L@10 |
|---|---|---|---|---|---|---|---|---|
| semantic (ours) | 0.011 | 0.064 | 0.009 | < 0.001 | < 0.001 | 0.009 | 0.045 | 0.028 |
| predefined sweep | < 0.001 | < 0.001 | < 0.001 | < 0.001 | < 0.001 | < 0.001 | < 0.001 | < 0.001 |
| random | 0.004 | 0.031 | 0.002 | 0.427 | 0.014 | 0.014 | 0.064 | 0.004 |

Their arm control (MoveIt pose goal): 150 of 150 views reached by the pose goal, 0 by the joint-goal fallback. Their planner: 2204 ± 54 ms per choice (median 2190, max 3024), 140 choices.

At an equal arm-energy budget (the value after the last view within the budget), mean ± 95 % CI:

| Policy | coverage R at 10 J | coverage R at 15 J | coverage R at 20 J | lesion recall L at 10 J | lesion recall L at 15 J | lesion recall L at 20 J |
|---|---|---|---|---|---|---|
| SSL-Semantic-NBV voxel planner (theirs) | 0.458 ± 0.026 | 0.546 ± 0.020 | 0.587 ± 0.017 | 0.621 ± 0.034 | 0.749 ± 0.030 | 0.788 ± 0.022 |
| semantic (ours) | 0.439 ± 0.039 | 0.540 ± 0.020 | 0.563 ± 0.022 | 0.603 ± 0.057 | 0.734 ± 0.023 | 0.758 ± 0.024 |
| predefined sweep | 0.351 ± 0.015 | 0.407 ± 0.017 | 0.497 ± 0.025 | 0.508 ± 0.022 | 0.582 ± 0.019 | 0.691 ± 0.024 |
| random | 0.425 ± 0.035 | 0.486 ± 0.036 | 0.538 ± 0.025 | 0.592 ± 0.052 | 0.665 ± 0.048 | 0.721 ± 0.034 |
