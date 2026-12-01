# Mobile base: do parking stations widen the arm's view?

[Overview](README.md) · [Frontier](frontier.md) · [Species](species.md) · [Early stop](early_stop.md) ·
[Mobile base](mobile_base.md) · [Videos](videos.md) · [Equations](equations.md) ·
[Optimization](optimization.md) · [Sim health](sim_health.md) · [Docs index](../README.md)

**Status (2026-12-01): first test done, reach only.** This is the cheap check of one idea: the
orbit study parks the dog once and the arm reaches a narrow slice of the view sphere (about ±40°
level, 0° from above). In the Ci et al. paper (SSL-Semantic-NBV, IROS 2026) the arm sits on a fixed
base, and they note that no method reached more than 0.9 reconstruction because the sampled
views could not see the plant's backside. A legged base can park at several stations along the
rack. Does that widen what the arm can reach?

## Method

`scripts/tools/plant_study/station_reach_check.py`, the same damped-least-squares IK and joint limits as
[`orbit_reach_check.py`](../../scripts/tools/plant_study/orbit_reach_check.py).

- **Views:** the camera on a sphere of radius r around the plant centre, in the *world* frame
  (azimuth −90…90° in 10° steps, elevation −20, −10, 0, +10, +15°): 95 views per plant. The same
  (azimuth, elevation) is the same view of the plant from every station.
- **Stations:** the dog parks tail-first at stand-off d, shifted along the rack by 0, ±0.2 or ±0.4
  m (the plant sites are 0.203 m apart), either facing along the aisle ("parallel") or turned in
  place to face the plant ("toward"): 9 stations.
- **Configs:** lettuce at (d, r) = (0.40, 0.25) and (0.50, 0.25), centre height 0.844 m; tomato at
  (0.40, 0.35) and (0.50, 0.35), centre height 1.09 m.
- **Two counts:** *reach*, the arm can put the camera there (joint limits only); and
  *reach + clear*, additionally the camera is clear of the neighbouring plants (planning-scene
  radius plus 3 cm, for the plants at ±1 and ±2 sites; the tomato's 0.28 m radius is my estimate).

**Validation.** The static station reproduces the earlier reach-only frontier at the 10° grid:
level ±30° (earlier: ±39°), top 0° (±4°). The under shell differs (±20° against ±11°): the
reachable set there is not contiguous (az 15° fails, 20° succeeds with either seed set, an
isolated arm configuration), and the earlier search stopped at the first failure. So "reachable"
here means *any* IK solution, slightly more generous than the earlier contiguous frontier.

## Result

Reachable views out of 95 (data: [`results/station_reach/`](../../results/station_reach/),
figure [F7](figures/F7_station_reach.png)):

| Plant, (d, r) | Station set | Reach | Reach + clear of neighbours |
|---|---|---|---|
| lettuce (0.40, 0.25) | static | 27 (28 %) | 27 (28 %) |
| | 3 stations (0, ±0.2) | 43 (45 %) | 43 (45 %) |
| | 5 stations (0, ±0.2, ±0.4) | 77 (81 %) | 55 (58 %) |
| lettuce (0.50, 0.25) | static | 33 (35 %) | 33 (35 %) |
| | 3 stations | 57 (60 %) | 53 (56 %) |
| | 5 stations | 67 (71 %) | 55 (58 %) |
| tomato (0.40, 0.35) | static | 7 (7 %) | 7 (7 %) |
| | all 9 stations | 23 (24 %) | 11 (12 %) |
| tomato (0.50, 0.35) | static | 10 (11 %) | 10 (11 %) |
| | all 9 stations | 20 (21 %) | 14 (15 %) |

- **For lettuce, stations help a lot:** at d = 0.40 m, 3 stations give +59 % views over a single
  park and 5 stations +104 % (neighbours clear). Level views reach ±50° (the single park: ±30°),
  top views ±50° (0°), under views ±60° (±20°).
- **At d = 0.50 m, 3 stations already get nearly everything** (53 of the 55 reachable with
  neighbours clear), so a short station set suffices there.
- **Turning in place adds almost nothing.** Once the neighbours are accounted for, "turning" and
  "parallel" stations give the same counts. Parking parallel is enough.
- **The tomato is not rescued.** Stations triple the reach-only count (7 to 23), but only at
  −20° and −10° elevation: no level or top view at any station. The limit is vertical (the plant's
  centre is 0.61 m above the shoulder), and moving sideways does not change that. It needs a
  different fix (the orbit aimed at the lower canopy, or a higher mount).
- **Without the neighbour filter the numbers would be misleading:** reach only suggests ±80° and
  81 % at five stations, but beyond about ±55° the camera would sit inside the next plant.

## What this does not show

- **It is an upper bound.** No collisions with the dog's body, the rack or the plants' leaves, and
  no line-of-sight occlusion by neighbours (a view that is reachable can still look through a
  neighbouring plant).
- **A "view" is not information.** Views are counted on a grid of camera directions. Overlapping
  views see the same leaves; mesh coverage (E4) is not computed here.
- **The stations are assumed reachable.** A station at ±0.4 m puts the dog in front of the
  neighbouring sites; whether Nav2 can park there to a few centimetres, and what the dog's
  localization drift does to the fused views (see the Point-LIO test), is untested.
- **Tomato clearance** uses an estimated radius.

## Next

1. **Collision-checked version in the sim:** place the dog at each station (Gazebo set-pose) and
   test the views with MoveIt's `check_state_validity`, with the rack, the neighbouring plants
   and the dog's body in the scene.
2. **Real coverage:** render the wrist views from the stations and compute the mesh coverage (E4)
   for static against 3 and 5 stations, with the existing evaluator.
3. **Next-best view over (station, arm pose) candidates,** with the gain from the paper's
   protocol divided by the cost (arm energy plus base-move time and energy), against random,
   pre-defined and static-base baselines.
