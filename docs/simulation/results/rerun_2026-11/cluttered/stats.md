Per mode over trials: mean ± SD [min–max]; p from Welch's t-test against `baseline`.

| Metric | `baseline` (n=10) | `traversability` (n=10) | `traversability_semantic` (n=10) | `traversability_oracle` (n=10) | p vs baseline: traversability | p vs baseline: traversability_semantic | p vs baseline: traversability_oracle |
|---|---|---|---|---|---|---|---|
| Goals reached (of 3) | 2.80 ± 0.42 [2.00–3.00] | 2.80 ± 0.42 [2.00–3.00] | 1.80 ± 1.32 [0.00–3.00] | 2.50 ± 0.71 [1.00–3.00] | 1.000 | 0.043 | 0.268 |
| Total time (s) | 92.44 ± 30.48 [58.10–145.90] | 87.52 ± 27.42 [57.70–145.30] | 114.24 ± 41.23 [58.80–180.00] | 94.01 ± 29.18 [63.60–143.20] | 0.709 | 0.197 | 0.908 |
| Distance walked (m) | 20.11 ± 4.63 [14.79–30.60] | 19.37 ± 5.67 [12.21–32.27] | 13.51 ± 6.37 [1.27–21.30] | 16.99 ± 4.01 [9.80–21.47] | 0.752 | 0.017 | 0.124 |
| SPL | 0.91 ± 0.17 [0.54–1.00] | 0.91 ± 0.17 [0.54–1.00] | 0.58 ± 0.43 [0.00–1.00] | 0.81 ± 0.24 [0.33–1.00] | 0.995 | 0.043 | 0.321 |
| Foot strikes on step-over items | 2.00 ± 2.11 [0.00–6.00] | 0.70 ± 1.06 [0.00–3.00] | 1.30 ± 1.89 [0.00–6.00] | 1.00 ± 1.70 [0.00–4.00] | 0.105 | 0.444 | 0.259 |
| Foot strikes, all objects | 3.80 ± 3.55 [0.00–11.00] | 1.90 ± 1.73 [0.00–4.00] | 1.50 ± 2.12 [0.00–7.00] | 1.40 ± 1.65 [0.00–4.00] | 0.152 | 0.100 | 0.075 |
| Trunk hits | 0.10 ± 0.32 [0.00–1.00] | 0.00 ± 0.00 [0.00–0.00] | 0.00 ± 0.00 [0.00–0.00] | 0.00 ± 0.00 [0.00–0.00] | 0.343 | 0.343 | 0.343 |
| Objects touched | 1.90 ± 1.73 [0.00–5.00] | 1.10 ± 1.20 [0.00–4.00] | 0.80 ± 0.92 [0.00–3.00] | 0.70 ± 0.82 [0.00–2.00] | 0.246 | 0.098 | 0.069 |
| Nav2 collision aborts | 1.20 ± 2.15 [0.00–7.00] | 0.50 ± 0.85 [0.00–2.00] | 5.00 ± 5.31 [0.00–16.00] | 2.10 ± 3.63 [0.00–11.00] | 0.358 | 0.058 | 0.511 |
| Plans refused: start in lethal space | 0.00 ± 0.00 [0.00–0.00] | 0.00 ± 0.00 [0.00–0.00] | 0.70 ± 2.21 [0.00–7.00] | 0.00 ± 0.00 [0.00–0.00] |  | 0.343 |  |
| Goals re-sent | 1.60 ± 2.22 [0.00–6.00] | 1.30 ± 1.89 [0.00–5.00] | 5.60 ± 5.44 [0.00–14.00] | 2.70 ± 3.27 [0.00–9.00] | 0.749 | 0.053 | 0.392 |
| Closest to a tall object or wall (m) | 0.11 ± 0.16 [0.00–0.50] | 0.07 ± 0.09 [0.00–0.22] | 0.13 ± 0.13 [0.00–0.39] | 0.06 ± 0.09 [0.00–0.25] | 0.541 | 0.724 | 0.449 |
| Sim real-time factor | 1.00 ± 0.00 [1.00–1.00] | 1.00 ± 0.00 [1.00–1.00] | 1.00 ± 0.00 [1.00–1.00] | 1.00 ± 0.00 [1.00–1.00] |  |  |  |

Band metrics, robot centre on 0.05 m cells, bands from the true object footprints (step over ≤ 0.12 m, lethal ≥ 0.22 m):

| Metric | `baseline` median [IQR] | `traversability` median [IQR] | `traversability_semantic` median [IQR] | `traversability_oracle` median [IQR] |
|---|---|---|---|---|
| step_over_cells_entered | 1.50 [0.00–3.75] | 2.00 [0.25–4.00] | 0.00 [0.00–0.75] | 0.00 [0.00–2.75] |
| caution_cells_entered | 0.00 [0.00–0.00] | 0.00 [0.00–3.25] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] |
| lethal_cells_entered | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] |
| time_on_step_over_s | 0.15 [0.00–0.41] | 0.28 [0.03–0.49] | 0.00 [0.00–0.07] | 0.00 [0.00–0.42] |
| time_on_caution_s | 0.00 [0.00–0.00] | 0.00 [0.00–0.37] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] |
| time_on_lethal_s | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] |
| normal_when_tall_ahead_rate |  | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] |
| normal_when_tall_ahead_count | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] |
| normal_costmap_saw | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] |
| normal_unseen | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] |
| backstop_raised_samples | 0.00 [0.00–0.00] | 301.00 [272.50–404.25] | 325.00 [258.25–450.00] | 332.50 [289.00–391.50] |

`baseline` legs reached: 28/30

`traversability` legs reached: 28/30

`traversability_semantic` legs reached: 18/30

`traversability_oracle` legs reached: 25/30

Fisher exact, per leg, `traversability` vs `baseline`: p = 1.000

Fisher exact, per leg, `traversability_semantic` vs `baseline`: p = 0.005

Fisher exact, per leg, `traversability_oracle` vs `baseline`: p = 0.424

Fusion summary: {"box_observations": 292, "mean_abs_height_err_m": 0.048, "median_abs_height_err_m": 0.012, "mean_xy_err_m": 0.135, "band_correct": 270, "gait_samples": 15485, "gait_match_boxes": 0.251, "gait_match_costmap": 0.503}
