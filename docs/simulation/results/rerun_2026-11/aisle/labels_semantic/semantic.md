**Published label (VLM combined with LiDAR height)**: 130 trial-objects, accuracy 0.515, unsafe_tall_labelled_low 1, step_over_when_true_blocked 4

| true \ label | STEP_OVER | CAUTION | AVOID | UNKNOWN |
|---|---|---|---|---|
| STEP_OVER | 27 | 3 | 7 | 2 |
| CAUTION | 0 | 11 | 0 | 9 |
| AVOID | 4 | 19 | 29 | 0 |
| NO_OBJECT | 0 | 8 | 8 | 3 |

**Raw VLM answer**: 129 trial-objects, accuracy 0.38, unsafe_tall_labelled_low 4, step_over_when_true_blocked 7

| true \ label | STEP_OVER | CAUTION | AVOID | UNKNOWN |
|---|---|---|---|---|
| STEP_OVER | 28 | 0 | 9 | 2 |
| CAUTION | 5 | 0 | 0 | 15 |
| AVOID | 7 | 0 | 21 | 24 |
| NO_OBJECT | 2 | 0 | 4 | 12 |

