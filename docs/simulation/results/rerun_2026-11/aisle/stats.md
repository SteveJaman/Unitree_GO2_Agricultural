Per mode over trials: mean ± SD [min–max]; p from Welch's t-test against `traversability`.

| Metric | `traversability` (n=10) | `traversability_semantic` (n=10) | `traversability_oracle` (n=10) | p vs traversability: traversability_semantic | p vs traversability: traversability_oracle |
|---|---|---|---|---|---|
| Goals reached (of 3) | 3.00 ± 0.00 [3.00–3.00] | 1.90 ± 0.88 [1.00–3.00] | 1.70 ± 1.25 [0.00–3.00] | 0.003 | 0.009 |
| Total time (s) | 93.85 ± 0.21 [93.40–94.10] | 111.18 ± 9.37 [94.60–130.30] | 126.92 ± 21.89 [94.00–152.50] | 0.000 | 0.001 |
| Distance walked (m) | 26.19 ± 0.09 [26.03–26.35] | 15.91 ± 8.22 [6.74–26.36] | 16.82 ± 9.38 [4.68–26.41] | 0.003 | 0.012 |
| SPL | 1.00 ± 0.00 [1.00–1.00] | 0.63 ± 0.29 [0.33–1.00] | 0.57 ± 0.42 [0.00–1.00] | 0.003 | 0.009 |
| Foot strikes on step-over items | 3.10 ± 1.52 [1.00–6.00] | 2.00 ± 3.09 [0.00–10.00] | 2.60 ± 1.71 [0.00–5.00] | 0.331 | 0.499 |
| Foot strikes, all objects | 3.10 ± 1.52 [1.00–6.00] | 2.00 ± 3.09 [0.00–10.00] | 2.60 ± 1.71 [0.00–5.00] | 0.331 | 0.499 |
| Trunk hits | 0.00 ± 0.00 [0.00–0.00] | 0.00 ± 0.00 [0.00–0.00] | 0.00 ± 0.00 [0.00–0.00] |  |  |
| Objects touched | 2.10 ± 0.88 [1.00–4.00] | 0.90 ± 0.99 [0.00–3.00] | 1.70 ± 1.16 [0.00–4.00] | 0.010 | 0.396 |
| Nav2 collision aborts | 0.00 ± 0.00 [0.00–0.00] | 2.80 ± 2.57 [0.00–6.00] | 2.80 ± 3.58 [0.00–12.00] | 0.007 | 0.036 |
| Plans refused: start in lethal space | 0.00 ± 0.00 [0.00–0.00] | 3.00 ± 3.65 [0.00–9.00] | 4.60 ± 6.17 [0.00–14.00] | 0.029 | 0.043 |
| Goals re-sent | 0.00 ± 0.00 [0.00–0.00] | 4.80 ± 3.12 [0.00–8.00] | 6.10 ± 4.93 [0.00–12.00] | 0.001 | 0.004 |
| Closest to a tall object or wall (m) | 0.00 ± 0.00 [0.00–0.00] | 0.05 ± 0.06 [0.00–0.14] | 0.03 ± 0.06 [0.00–0.16] | 0.041 | 0.098 |
| Sim real-time factor | 1.00 ± 0.00 [1.00–1.00] | 1.00 ± 0.00 [1.00–1.00] | 1.00 ± 0.00 [1.00–1.00] |  |  |

Band metrics, robot centre on 0.05 m cells, bands from the true object footprints (step over ≤ 0.12 m, lethal ≥ 0.22 m):

| Metric | `traversability` median [IQR] | `traversability_semantic` median [IQR] | `traversability_oracle` median [IQR] |
|---|---|---|---|
| step_over_cells_entered | 3.00 [1.25–4.00] | 0.00 [0.00–4.00] | 0.50 [0.00–4.00] |
| caution_cells_entered | 12.00 [12.00–12.00] | 13.00 [0.00–22.00] | 13.50 [3.00–16.75] |
| lethal_cells_entered | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] |
| time_on_step_over_s | 0.48 [0.18–1.13] | 0.00 [0.00–0.66] | 0.18 [0.00–0.66] |
| time_on_caution_s | 2.00 [2.00–2.03] | 1.97 [0.00–4.00] | 2.18 [0.50–3.65] |
| time_on_lethal_s | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] |
| normal_when_tall_ahead_rate | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] |
| normal_when_tall_ahead_count | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] |
| normal_costmap_saw | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] |
| normal_unseen | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] | 0.00 [0.00–0.00] |
| backstop_raised_samples | 321.00 [308.25–349.75] | 194.00 [139.00–333.25] | 342.00 [258.75–536.25] |

`traversability` legs reached: 30/30

`traversability_semantic` legs reached: 19/30

`traversability_oracle` legs reached: 17/30

Fisher exact, per leg, `traversability_semantic` vs `traversability`: p = 0.000

Fisher exact, per leg, `traversability_oracle` vs `traversability`: p = 0.000

Fusion summary: {"box_observations": 304, "mean_abs_height_err_m": 0.021, "median_abs_height_err_m": 0.015, "mean_xy_err_m": 0.13, "band_correct": 228, "gait_samples": 17294, "gait_match_boxes": 0.12, "gait_match_costmap": 0.227}
