# Station reach check (an upper bound: no collisions, no line-of-sight)

View grid: az -90..90 step 10 x el [-20, -10, 0, 10, 15] = 95 views per plant. A view counts when the camera
pose is reachable (joint limits) from at least one station of the set. 'reach+clear' also requires the
camera to be clear of the neighbouring plants (0.203 m pitch).

## lettuce_d0.40_r0.25 | reach

| Station set | Reachable views | Share |
|---|---|---|
| static (s=0) | 27 | 28% |
| 3 stations parallel (0, +-0.2) | 43 | 45% |
| 3 stations turning (0, +-0.2) | 48 | 51% |
| 5 stations parallel (0, +-0.2, +-0.4) | 77 | 81% |
| 5 stations turning (0, +-0.2, +-0.4) | 77 | 81% |
| all 9 stations | 77 | 81% |

Greedy order, cumulative views: s-0.4_parallel (36), s+0.4_parallel (70), s+0.0_parallel (75), s+0.2_parallel (76), s-0.2_parallel (77)

Azimuth span reached by any station, per elevation: -20 deg: [-80, 80], -10 deg: [-80, 80], +0 deg: [-80, 80], +10 deg: [-70, 70], +15 deg: [-60, 60]

## lettuce_d0.40_r0.25 | reach+clear

| Station set | Reachable views | Share |
|---|---|---|
| static (s=0) | 27 | 28% |
| 3 stations parallel (0, +-0.2) | 43 | 45% |
| 3 stations turning (0, +-0.2) | 43 | 45% |
| 5 stations parallel (0, +-0.2, +-0.4) | 55 | 58% |
| 5 stations turning (0, +-0.2, +-0.4) | 55 | 58% |
| all 9 stations | 55 | 58% |

Greedy order, cumulative views: s+0.0_parallel (27), s-0.4_toward (40), s+0.4_parallel (53), s+0.2_parallel (54), s-0.2_parallel (55)

Azimuth span reached by any station, per elevation: -20 deg: [-60, 60], -10 deg: [-50, 50], +0 deg: [-50, 50], +10 deg: [-50, 50], +15 deg: [-50, 50]

## lettuce_d0.50_r0.25 | reach

| Station set | Reachable views | Share |
|---|---|---|
| static (s=0) | 33 | 35% |
| 3 stations parallel (0, +-0.2) | 57 | 60% |
| 3 stations turning (0, +-0.2) | 57 | 60% |
| 5 stations parallel (0, +-0.2, +-0.4) | 67 | 71% |
| 5 stations turning (0, +-0.2, +-0.4) | 67 | 71% |
| all 9 stations | 67 | 71% |

Greedy order, cumulative views: s+0.2_parallel (35), s-0.4_toward (58), s+0.4_parallel (63), s-0.2_parallel (67)

Azimuth span reached by any station, per elevation: -20 deg: [-80, 80], -10 deg: [-70, 70], +0 deg: [-70, 70], +10 deg: [-50, 50], +15 deg: [-40, 40]

## lettuce_d0.50_r0.25 | reach+clear

| Station set | Reachable views | Share |
|---|---|---|
| static (s=0) | 33 | 35% |
| 3 stations parallel (0, +-0.2) | 53 | 56% |
| 3 stations turning (0, +-0.2) | 53 | 56% |
| 5 stations parallel (0, +-0.2, +-0.4) | 55 | 58% |
| 5 stations turning (0, +-0.2, +-0.4) | 55 | 58% |
| all 9 stations | 55 | 58% |

Greedy order, cumulative views: s+0.0_parallel (33), s-0.2_parallel (44), s+0.4_parallel (53), s-0.4_toward (54), s+0.2_parallel (55)

Azimuth span reached by any station, per elevation: -20 deg: [-60, 60], -10 deg: [-50, 50], +0 deg: [-50, 50], +10 deg: [-50, 50], +15 deg: [-40, 40]

## tomato_d0.40_r0.35 | reach

| Station set | Reachable views | Share |
|---|---|---|
| static (s=0) | 7 | 7% |
| 3 stations parallel (0, +-0.2) | 17 | 18% |
| 3 stations turning (0, +-0.2) | 17 | 18% |
| 5 stations parallel (0, +-0.2, +-0.4) | 23 | 24% |
| 5 stations turning (0, +-0.2, +-0.4) | 23 | 24% |
| all 9 stations | 23 | 24% |

Greedy order, cumulative views: s+0.2_parallel (9), s-0.4_toward (17), s+0.4_parallel (20), s-0.2_parallel (23)

Azimuth span reached by any station, per elevation: -20 deg: [-70, 70], -10 deg: [-50, 50], +0 deg: None, +10 deg: None, +15 deg: None

## tomato_d0.40_r0.35 | reach+clear

| Station set | Reachable views | Share |
|---|---|---|
| static (s=0) | 7 | 7% |
| 3 stations parallel (0, +-0.2) | 11 | 12% |
| 3 stations turning (0, +-0.2) | 11 | 12% |
| 5 stations parallel (0, +-0.2, +-0.4) | 11 | 12% |
| 5 stations turning (0, +-0.2, +-0.4) | 11 | 12% |
| all 9 stations | 11 | 12% |

Greedy order, cumulative views: s+0.0_parallel (7), s+0.2_parallel (9), s-0.2_parallel (11)

Azimuth span reached by any station, per elevation: -20 deg: [-30, 30], -10 deg: [-30, 30], +0 deg: None, +10 deg: None, +15 deg: None

## tomato_d0.50_r0.35 | reach

| Station set | Reachable views | Share |
|---|---|---|
| static (s=0) | 10 | 11% |
| 3 stations parallel (0, +-0.2) | 18 | 19% |
| 3 stations turning (0, +-0.2) | 18 | 19% |
| 5 stations parallel (0, +-0.2, +-0.4) | 20 | 21% |
| 5 stations turning (0, +-0.2, +-0.4) | 20 | 21% |
| all 9 stations | 20 | 21% |

Greedy order, cumulative views: s+0.0_parallel (10), s+0.2_parallel (14), s-0.2_parallel (18), s-0.4_toward (19), s+0.4_parallel (20)

Azimuth span reached by any station, per elevation: -20 deg: [-60, 60], -10 deg: [-30, 30], +0 deg: None, +10 deg: None, +15 deg: None

## tomato_d0.50_r0.35 | reach+clear

| Station set | Reachable views | Share |
|---|---|---|
| static (s=0) | 10 | 11% |
| 3 stations parallel (0, +-0.2) | 14 | 15% |
| 3 stations turning (0, +-0.2) | 14 | 15% |
| 5 stations parallel (0, +-0.2, +-0.4) | 14 | 15% |
| 5 stations turning (0, +-0.2, +-0.4) | 14 | 15% |
| all 9 stations | 14 | 15% |

Greedy order, cumulative views: s+0.0_parallel (10), s+0.2_parallel (12), s-0.2_parallel (14)

Azimuth span reached by any station, per elevation: -20 deg: [-30, 30], -10 deg: [-30, 30], +0 deg: None, +10 deg: None, +15 deg: None
