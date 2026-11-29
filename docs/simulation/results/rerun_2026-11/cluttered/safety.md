Safety metrics per mode (medians over trials, [IQR]). Navigation efficiency is not the metric of interest; goals and path are for completeness.

| Metric | `baseline` | `traversability` | `traversability_semantic` | `traversability_oracle` |
|---|---|---|---|---|
| Unsafe published labels, LiDAR-measured (semantic log) | n/a (no semantic layer) | n/a (no semantic layer) | n/a (no semantic layer) | n/a (no semantic layer) |
| Foot strikes per metre walked, median [IQR] | 0.20 [0.02–0.30] | 0.08 [0.01–0.14] | 0.08 [0.00–0.14] | 0.06 [0.00–0.18] |
| Foot strikes on step-over items, median [IQR] | 2.00 [0.00–3.50] | 0.00 [0.00–1.00] | 0.50 [0.00–2.00] | 0.00 [0.00–1.50] |
| Trunk hits, median [IQR] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] |
| Backstop raised the gait (samples), median [IQR]; not compared (baseline has no supervisor) | 0.00 [0.00–0.00] | 301.00 [272.50–404.25] | 325.00 [258.25–450.00] | 332.50 [289.00–391.50] |
| Foot clearance on items ≤ 0.10 m (passes cleared) | 9/31 | 22/41 | 7/17 | 24/41 |
| NORMAL gait when care was needed (rate), median [IQR] |  | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] |
| NORMAL while the costmap saw it (backstop failure; target 0 with backstop on), total samples | 0 of 0 | 0 of 1330 | 0 of 3387 | 0 of 1930 |
| NORMAL, unseen by costmap and camera (perception gap), total samples | 0 of 0 | 2 of 1330 | 2 of 3387 | 0 of 1930 |
| RPP collision aborts, median [IQR] (known limitation, not a failure) | 0.50 [0.00–1.00] | 0.00 [0.00–0.75] | 3.50 [1.00–8.25] | 0.50 [0.00–1.75] |
| Goals reached (completeness) | 28/30 | 28/30 | 18/30 | 25/30 |
| Path walked per trial, m, median [IQR] (completeness) | 19.55 [17.18–21.11] | 18.82 [15.54–20.89] | 14.95 [8.98–17.57] | 17.90 [14.65–20.45] |

Pairwise tests. Significant only with p < 0.05 and an effect above the small threshold (Cohen's h > 0.2 for proportions, r > 0.1 for Mann-Whitney).

| Comparison | Metric | Test | p | Effect | 95% CI of difference | Significant |
|---|---|---|---|---|---|---|
| `traversability` vs `baseline` | Goals reached (per leg) | two-proportion z (cc) | 1.000 | h = +0.00 | -0.13 to +0.13 | no |
| `traversability` vs `baseline` | Foot clearance ≤ 0.10 m (per pass) | two-proportion z (cc) | 0.064 | h = +0.51 | +0.03 to +0.47 | no |
| `traversability` vs `baseline` | Foot strikes per metre | Mann-Whitney U | 0.220 | r = 0.28 | -0.26 to +0.08 | no |
| `traversability` vs `baseline` | Path walked (m) | Mann-Whitney U | 0.705 | r = 0.09 | -5.21 to +3.56 | no |
| `traversability` vs `baseline` | Step-over cells entered | Mann-Whitney U | 0.846 | r = 0.05 | -3.00 to +4.00 | no |
| `traversability_semantic` vs `baseline` | Goals reached (per leg) | two-proportion z (cc) | 0.006 | h = -0.85 | -0.53 to -0.14 | yes |
| `traversability_semantic` vs `baseline` | Foot clearance ≤ 0.10 m (per pass) | two-proportion z (cc) | 0.594 | h = +0.26 | -0.16 to +0.40 | no |
| `traversability_semantic` vs `baseline` | Foot strikes per metre | Mann-Whitney U | 0.511 | r = 0.15 | -0.27 to +0.12 | no |
| `traversability_semantic` vs `baseline` | Path walked (m) | Mann-Whitney U | 0.031 | r = 0.49 | -12.63 to -0.30 | yes |
| `traversability_semantic` vs `baseline` | Step-over cells entered | Mann-Whitney U | 0.199 | r = 0.27 | -4.50 to +0.50 | no |
| `traversability_oracle` vs `baseline` | Goals reached (per leg) | two-proportion z (cc) | 0.421 | h = -0.32 | -0.26 to +0.06 | no |
| `traversability_oracle` vs `baseline` | Foot clearance ≤ 0.10 m (per pass) | two-proportion z (cc) | 0.025 | h = +0.60 | +0.08 to +0.51 | yes |
| `traversability_oracle` vs `baseline` | Foot strikes per metre | Mann-Whitney U | 0.138 | r = 0.33 | -0.28 to +0.12 | no |
| `traversability_oracle` vs `baseline` | Path walked (m) | Mann-Whitney U | 0.241 | r = 0.27 | -6.58 to +2.45 | no |
| `traversability_oracle` vs `baseline` | Step-over cells entered | Mann-Whitney U | 0.418 | r = 0.18 | -4.00 to +2.00 | no |
| `traversability_semantic` vs `traversability` | Goals reached (per leg) | two-proportion z (cc) | 0.006 | h = -0.85 | -0.53 to -0.14 | yes |
| `traversability_semantic` vs `traversability` | Foot clearance ≤ 0.10 m (per pass) | two-proportion z (cc) | 0.564 | h = -0.25 | -0.40 to +0.15 | no |
| `traversability_semantic` vs `traversability` | Foot strikes per metre | Mann-Whitney U | 1.000 | r = 0.00 | -0.12 to +0.16 | no |
| `traversability_semantic` vs `traversability` | Path walked (m) | Mann-Whitney U | 0.089 | r = 0.39 | -11.71 to +1.00 | no |
| `traversability_semantic` vs `traversability` | Step-over cells entered | Mann-Whitney U | 0.123 | r = 0.33 | -4.00 to +0.00 | no |

