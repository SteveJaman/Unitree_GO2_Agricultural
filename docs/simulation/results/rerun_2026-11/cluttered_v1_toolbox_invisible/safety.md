Safety metrics per mode (medians over trials, [IQR]). Navigation efficiency is not the metric of interest; goals and path are for completeness.

| Metric | `baseline` | `traversability` | `traversability_semantic` | `traversability_oracle` |
|---|---|---|---|---|
| Unsafe published labels, LiDAR-measured (semantic log) | n/a (no semantic layer) | n/a (no semantic layer) | n/a (no semantic layer) | n/a (no semantic layer) |
| Foot strikes per metre walked, median [IQR] | 0.15 [0.10–0.25] | 0.07 [0.00–0.26] | 0.05 [0.00–0.20] | 0.10 [0.00–0.20] |
| Foot strikes on step-over items, median [IQR] | 2.00 [1.00–2.00] | 0.50 [0.00–1.75] | 0.00 [0.00–0.00] | 0.00 [0.00–1.50] |
| Trunk hits, median [IQR] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] |
| Backstop raised the gait (samples), median [IQR]; not compared (baseline has no supervisor) | 0.00 [0.00–0.00] | 328.50 [291.25–367.00] | 325.50 [223.25–386.75] | 341.50 [297.75–423.25] |
| Foot clearance on items ≤ 0.10 m (passes cleared) | 11/32 | 23/34 | 9/10 | 11/27 |
| NORMAL gait when care was needed (rate), median [IQR] |  | 0.00 [0.00–0.04] | 0.00 [0.00–0.01] | 0.00 [0.00–0.00] |
| NORMAL while the costmap saw it (backstop failure; target 0 with backstop on), total samples | 0 of 0 | 0 of 1453 | 0 of 2486 | 0 of 1596 |
| NORMAL, unseen by costmap and camera (perception gap), total samples | 0 of 0 | 19 of 1453 | 9 of 2486 | 6 of 1596 |
| RPP collision aborts, median [IQR] (known limitation, not a failure) | 0.00 [0.00–0.75] | 0.00 [0.00–0.00] | 2.00 [0.00–9.00] | 0.00 [0.00–1.00] |
| Goals reached (completeness) | 27/30 | 28/30 | 21/30 | 26/30 |
| Path walked per trial, m, median [IQR] (completeness) | 19.41 [15.46–20.81] | 18.73 [15.48–21.22] | 16.34 [11.42–20.48] | 18.53 [15.46–21.15] |

Pairwise tests. Significant only with p < 0.05 and an effect above the small threshold (Cohen's h > 0.2 for proportions, r > 0.1 for Mann-Whitney).

| Comparison | Metric | Test | p | Effect | 95% CI of difference | Significant |
|---|---|---|---|---|---|---|
| `traversability` vs `baseline` | Goals reached (per leg) | two-proportion z (cc) | 1.000 | h = +0.12 | -0.11 to +0.17 | no |
| `traversability` vs `baseline` | Foot clearance ≤ 0.10 m (per pass) | two-proportion z (cc) | 0.014 | h = +0.68 | +0.11 to +0.56 | yes |
| `traversability` vs `baseline` | Foot strikes per metre | Mann-Whitney U | 0.209 | r = 0.29 | -0.23 to +0.14 | no |
| `traversability` vs `baseline` | Path walked (m) | Mann-Whitney U | 0.970 | r = 0.02 | -4.97 to +5.06 | no |
| `traversability` vs `baseline` | Step-over cells entered | Mann-Whitney U | 0.846 | r = 0.05 | -3.00 to +3.50 | no |
| `traversability_semantic` vs `baseline` | Goals reached (per leg) | two-proportion z (cc) | 0.107 | h = -0.52 | -0.40 to -0.00 | no |
| `traversability_semantic` vs `baseline` | Foot clearance ≤ 0.10 m (per pass) | two-proportion z (cc) | 0.007 | h = +1.25 | +0.31 to +0.80 | yes |
| `traversability_semantic` vs `baseline` | Foot strikes per metre | Mann-Whitney U | 0.168 | r = 0.31 | -0.28 to +0.10 | no |
| `traversability_semantic` vs `baseline` | Path walked (m) | Mann-Whitney U | 0.345 | r = 0.22 | -9.21 to +3.50 | no |
| `traversability_semantic` vs `baseline` | Step-over cells entered | Mann-Whitney U | 0.145 | r = 0.31 | -3.51 to +1.00 | no |
| `traversability_oracle` vs `baseline` | Goals reached (per leg) | two-proportion z (cc) | 1.000 | h = -0.10 | -0.20 to +0.13 | no |
| `traversability_oracle` vs `baseline` | Foot clearance ≤ 0.10 m (per pass) | two-proportion z (cc) | 0.815 | h = +0.13 | -0.18 to +0.31 | no |
| `traversability_oracle` vs `baseline` | Foot strikes per metre | Mann-Whitney U | 0.424 | r = 0.19 | -0.24 to +0.09 | no |
| `traversability_oracle` vs `baseline` | Path walked (m) | Mann-Whitney U | 0.940 | r = 0.03 | -5.15 to +4.71 | no |
| `traversability_oracle` vs `baseline` | Step-over cells entered | Mann-Whitney U | 0.583 | r = 0.13 | -3.50 to +2.00 | no |
| `traversability_semantic` vs `traversability` | Goals reached (per leg) | two-proportion z (cc) | 0.045 | h = -0.64 | -0.42 to -0.05 | yes |
| `traversability_semantic` vs `traversability` | Foot clearance ≤ 0.10 m (per pass) | two-proportion z (cc) | 0.322 | h = +0.57 | -0.02 to +0.47 | no |
| `traversability_semantic` vs `traversability` | Foot strikes per metre | Mann-Whitney U | 0.843 | r = 0.05 | -0.25 to +0.18 | no |
| `traversability_semantic` vs `traversability` | Path walked (m) | Mann-Whitney U | 0.226 | r = 0.28 | -9.16 to +3.30 | no |
| `traversability_semantic` vs `traversability` | Step-over cells entered | Mann-Whitney U | 0.147 | r = 0.30 | -5.50 to +1.00 | no |

