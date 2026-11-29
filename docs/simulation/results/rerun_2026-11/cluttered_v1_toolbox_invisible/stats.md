Per mode over trials: mean ± SD [min–max]; p from Welch's t-test against `baseline`.

| Metric | `baseline` (n=10) | `traversability` (n=10) | `traversability_semantic` (n=10) | `traversability_oracle` (n=10) | p vs baseline: traversability | p vs baseline: traversability_semantic | p vs baseline: traversability_oracle |
|---|---|---|---|---|---|---|---|
| Goals reached (of 3) | 2.70 ± 0.48 [2.00–3.00] | 2.80 ± 0.42 [2.00–3.00] | 2.10 ± 1.10 [0.00–3.00] | 2.60 ± 0.97 [0.00–3.00] | 0.628 | 0.140 | 0.774 |
| Total time (s) | 89.59 ± 27.05 [57.40–144.70] | 87.76 ± 27.54 [58.60–158.80] | 105.69 ± 31.02 [59.10–153.50] | 92.00 ± 33.60 [59.20–153.50] | 0.883 | 0.232 | 0.862 |
| Distance walked (m) | 19.46 ± 5.94 [12.20–32.54] | 19.65 ± 5.96 [12.19–33.24] | 15.30 ± 6.63 [1.76–23.70] | 18.27 ± 7.96 [1.79–32.82] | 0.944 | 0.157 | 0.712 |
| SPL | 0.88 ± 0.17 [0.58–1.00] | 0.90 ± 0.17 [0.53–1.00] | 0.68 ± 0.36 [0.00–1.00] | 0.84 ± 0.32 [0.00–1.00] | 0.725 | 0.142 | 0.783 |
| Foot strikes on step-over items | 2.00 ± 2.26 [0.00–8.00] | 1.20 ± 1.69 [0.00–5.00] | 0.40 ± 0.97 [0.00–3.00] | 0.80 ± 1.32 [0.00–3.00] | 0.383 | 0.062 | 0.168 |
| Foot strikes, all objects | 3.90 ± 3.03 [0.00–9.00] | 2.50 ± 2.99 [0.00–9.00] | 1.40 ± 1.71 [0.00–4.00] | 2.40 ± 2.55 [0.00–7.00] | 0.313 | 0.039 | 0.247 |
| Trunk hits | 0.20 ± 0.42 [0.00–1.00] | 0.20 ± 0.42 [0.00–1.00] | 0.20 ± 0.42 [0.00–1.00] | 0.20 ± 0.42 [0.00–1.00] | 1.000 | 1.000 | 1.000 |
| Objects touched | 1.90 ± 1.52 [0.00–5.00] | 1.10 ± 1.10 [0.00–3.00] | 0.60 ± 0.70 [0.00–2.00] | 1.00 ± 1.05 [0.00–3.00] | 0.197 | 0.030 | 0.144 |
| Nav2 collision aborts | 0.80 ± 1.62 [0.00–5.00] | 0.40 ± 0.97 [0.00–3.00] | 4.10 ± 4.70 [0.00–11.00] | 0.60 ± 0.84 [0.00–2.00] | 0.513 | 0.059 | 0.734 |
| Plans refused: start in lethal space | 0.00 ± 0.00 [0.00–0.00] | 0.00 ± 0.00 [0.00–0.00] | 0.00 ± 0.00 [0.00–0.00] | 0.90 ± 2.85 [0.00–9.00] |  |  | 0.343 |
| Goals re-sent | 1.50 ± 1.84 [0.00–4.00] | 1.30 ± 1.70 [0.00–4.00] | 4.30 ± 4.47 [0.00–13.00] | 2.10 ± 4.04 [0.00–13.00] | 0.804 | 0.092 | 0.676 |
| Closest to a tall object or wall (m) | 0.06 ± 0.09 [0.00–0.28] | 0.06 ± 0.09 [0.00–0.28] | 0.15 ± 0.18 [0.00–0.51] | 0.08 ± 0.12 [0.00–0.30] | 0.930 | 0.199 | 0.727 |
| Sim real-time factor | 1.00 ± 0.00 [1.00–1.00] | 1.01 ± 0.02 [1.00–1.08] | 1.00 ± 0.00 [1.00–1.00] | 1.00 ± 0.00 [1.00–1.00] | 0.343 |  |  |

Band metrics, robot centre on 0.05 m cells, bands from the true object footprints (step over ≤ 0.12 m, lethal ≥ 0.22 m):

| Metric | `baseline` median [IQR] | `traversability` median [IQR] | `traversability_semantic` median [IQR] | `traversability_oracle` median [IQR] |
|---|---|---|---|---|
| step_over_cells_entered | 1.00 [0.25–2.75] | 2.00 [0.00–3.00] | 0.00 [0.00–1.50] | 0.50 [0.00–2.75] |
| caution_cells_entered | 0.00 [0.00–4.50] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] |
| lethal_cells_entered | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] |
| time_on_step_over_s | 0.21 [0.04–0.42] | 0.18 [0.00–0.42] | 0.00 [0.00–0.32] | 0.09 [0.00–0.48] |
| time_on_caution_s | 0.00 [0.00–0.80] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] |
| time_on_lethal_s | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] |
| normal_when_tall_ahead_rate |  | 0.00 [0.00–0.04] | 0.00 [0.00–0.01] | 0.00 [0.00–0.00] |
| normal_when_tall_ahead_count | 0.00 [0.00–0.00] | 0.00 [0.00–1.50] | 0.00 [0.00–1.75] | 0.00 [0.00–0.75] |
| normal_costmap_saw | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] |
| normal_unseen | 0.00 [0.00–0.00] | 0.00 [0.00–1.50] | 0.00 [0.00–1.75] | 0.00 [0.00–0.75] |
| backstop_raised_samples | 0.00 [0.00–0.00] | 328.50 [291.25–367.00] | 325.50 [223.25–386.75] | 341.50 [297.75–423.25] |

`baseline` legs reached: 27/30

`traversability` legs reached: 28/30

`traversability_semantic` legs reached: 21/30

`traversability_oracle` legs reached: 26/30

Fisher exact, per leg, `traversability` vs `baseline`: p = 1.000

Fisher exact, per leg, `traversability_semantic` vs `baseline`: p = 0.104

Fisher exact, per leg, `traversability_oracle` vs `baseline`: p = 1.000

Fusion summary: {"box_observations": 242, "mean_abs_height_err_m": 0.055, "median_abs_height_err_m": 0.012, "mean_xy_err_m": 0.141, "band_correct": 221, "gait_samples": 14969, "gait_match_boxes": 0.215, "gait_match_costmap": 0.47}
