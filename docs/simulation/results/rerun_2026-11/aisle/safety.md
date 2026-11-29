Safety metrics per mode (medians over trials, [IQR]). Navigation efficiency is not the metric of interest; goals and path are for completeness.

| Metric | `traversability` | `traversability_semantic` | `traversability_oracle` |
|---|---|---|---|
| Unsafe published labels, LiDAR-measured (semantic log) | n/a (no semantic layer) | n/a (no semantic layer) | n/a (no semantic layer) |
| Foot strikes per metre walked, median [IQR] | 0.11 [0.08–0.14] | 0.05 [0.00–0.13] | 0.13 [0.08–0.34] |
| Foot strikes on step-over items, median [IQR] | 3.00 [2.00–3.75] | 1.00 [0.00–2.00] | 2.50 [1.25–3.75] |
| Trunk hits, median [IQR] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] |
| Backstop raised the gait (samples), median [IQR]; not compared (baseline has no supervisor) | 321.00 [308.25–349.75] | 194.00 [139.00–333.25] | 342.00 [258.75–536.25] |
| Foot clearance on items ≤ 0.10 m (passes cleared) | 159/182 | 102/112 | 126/150 |
| NORMAL gait when care was needed (rate), median [IQR] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] |
| NORMAL while the costmap saw it (backstop failure; target 0 with backstop on), total samples | 0 of 3942 | 0 of 4925 | 0 of 6009 |
| NORMAL, unseen by costmap and camera (perception gap), total samples | 0 of 3942 | 0 of 4925 | 0 of 6009 |
| RPP collision aborts, median [IQR] (known limitation, not a failure) | 0.00 [0.00–0.00] | 1.00 [1.00–5.75] | 1.50 [1.00–3.00] |
| Goals reached (completeness) | 30/30 | 19/30 | 17/30 |
| Path walked per trial, m, median [IQR] (completeness) | 26.19 [26.14–26.25] | 15.12 [7.95–24.38] | 16.45 [9.38–26.32] |

Pairwise tests. Significant only with p < 0.05 and an effect above the small threshold (Cohen's h > 0.2 for proportions, r > 0.1 for Mann-Whitney).

| Comparison | Metric | Test | p | Effect | 95% CI of difference | Significant |
|---|---|---|---|---|---|---|
| `traversability_semantic` vs `traversability` | Goals reached (per leg) | two-proportion z (cc) | 0.001 | h = -1.30 | -0.54 to -0.19 | yes |
| `traversability_semantic` vs `traversability` | Foot clearance ≤ 0.10 m (per pass) | two-proportion z (cc) | 0.431 | h = +0.12 | -0.03 to +0.11 | no |
| `traversability_semantic` vs `traversability` | Foot strikes per metre | Mann-Whitney U | 0.120 | r = 0.35 | -0.13 to +0.08 | no |
| `traversability_semantic` vs `traversability` | Path walked (m) | Mann-Whitney U | 0.104 | r = 0.37 | -19.05 to +0.09 | no |
| `traversability_semantic` vs `traversability` | Step-over cells entered | Mann-Whitney U | 0.308 | r = 0.23 | -5.50 to +2.00 | no |
| `traversability_oracle` vs `traversability` | Goals reached (per leg) | two-proportion z (cc) | 0.000 | h = -1.44 | -0.61 to -0.26 | yes |
| `traversability_oracle` vs `traversability` | Foot clearance ≤ 0.10 m (per pass) | two-proportion z (cc) | 0.474 | h = -0.10 | -0.11 to +0.04 | no |
| `traversability_oracle` vs `traversability` | Foot strikes per metre | Mann-Whitney U | 0.734 | r = 0.08 | -0.06 to +0.29 | no |
| `traversability_oracle` vs `traversability` | Path walked (m) | Mann-Whitney U | 0.273 | r = 0.25 | -17.92 to +0.17 | no |
| `traversability_oracle` vs `traversability` | Step-over cells entered | Mann-Whitney U | 0.272 | r = 0.25 | -5.00 to +2.00 | no |
| `traversability_semantic` vs `traversability` | Goals reached (per leg) | two-proportion z (cc) | 0.001 | h = -1.30 | -0.54 to -0.19 | yes |
| `traversability_semantic` vs `traversability` | Foot clearance ≤ 0.10 m (per pass) | two-proportion z (cc) | 0.431 | h = +0.12 | -0.03 to +0.11 | no |
| `traversability_semantic` vs `traversability` | Foot strikes per metre | Mann-Whitney U | 0.120 | r = 0.35 | -0.13 to +0.08 | no |
| `traversability_semantic` vs `traversability` | Path walked (m) | Mann-Whitney U | 0.104 | r = 0.37 | -19.05 to +0.09 | no |
| `traversability_semantic` vs `traversability` | Step-over cells entered | Mann-Whitney U | 0.308 | r = 0.23 | -5.50 to +2.00 | no |

