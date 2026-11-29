**Published label (VLM combined with LiDAR height)**: 124 trial-objects, accuracy 0.565, unsafe_tall_labelled_low 0, step_over_when_true_blocked 0

| true \ label | STEP_OVER | CAUTION | AVOID | UNKNOWN |
|---|---|---|---|---|
| STEP_OVER | 20 | 9 | 10 | 5 |
| CAUTION | 7 | 9 | 9 | 4 |
| AVOID | 0 | 1 | 41 | 1 |
| NO_OBJECT | 0 | 1 | 0 | 7 |

**Raw VLM answer**: 106 trial-objects, accuracy 0.377, unsafe_tall_labelled_low 11, step_over_when_true_blocked 11

| true \ label | STEP_OVER | CAUTION | AVOID | UNKNOWN |
|---|---|---|---|---|
| STEP_OVER | 19 | 0 | 16 | 0 |
| CAUTION | 8 | 0 | 13 | 8 |
| AVOID | 11 | 0 | 21 | 7 |
| NO_OBJECT | 1 | 0 | 0 | 2 |

