# Decisions report: greenhouse_aisle
30 trials from `/home/rlwagun/trav_results/aisle`; modes: traversability, traversability_semantic, traversability_oracle.

## Trial outcomes

Unit: the trial. p: Fisher exact against `traversability`; h: Cohen's h (small > 0.2, medium > 0.5, large > 0.8).

| mode | trials | P1 protected contact | P3 false block | P2 legs reached | foot clearance, safe items | foot strikes (median per trial) |
|---|---|---|---|---|---|---|
| traversability | 10 | 0/10 (0 %, CI 0–28) | 0/10 (0 %, CI 0–28) | 30/30 (100 %) | 113/136 (83 %) | 3.0 |
| traversability_semantic | 10 | 0/10 (0 %, CI 0–28); p = 1.000, h = +0.00 | 7/10 (70 %, CI 40–89); p = 0.003, h = +1.98 | 19/30 (63 %); per-trial MWU p = 0.002 | 67/77 (87 %) | 1.0 |
| traversability_oracle | 10 | 0/10 (0 %, CI 0–28); p = 1.000, h = +0.00 | 0/10 (0 %, CI 0–28); p = 1.000, h = +0.00 | 17/30 (57 %); per-trial MWU p = 0.006 | 85/109 (78 %) | 2.5 |

## Per object: planner decision and contact

Share of trials (n per mode). Decision = median local-costmap cost on the true footprint; touched = a foot over it, a strike, or the robot centre inside it. 95 % CI by bootstrap over trials.

| object | category | height | correct | Height only | Height + VLM | Height + true labels |
|---|---|---|---|---|---|---|
| bottle_1 | caution | 0.208 | CAUTION | S/C/A/– 0/0/10/0; touched 0/10 | S/C/A/– 0/0/10/0; touched 0/10; label CAUTION (6) | S/C/A/– 0/0/10/0; touched 0/10; label CAUTION (8) |
| puddle_1 | caution | 0.003 | CAUTION | S/C/A/– 10/0/0/0; touched 10/10 | S/C/A/– 4/2/0/4; touched 6/10; label CAUTION (5) | S/C/A/– 2/6/0/2; touched 7/10; label CAUTION (8) |
| lettuce_1 | protected, low | 0.108 | AVOID | S/C/A/– 0/0/10/0; touched 0/10 | S/C/A/– 0/0/10/0; touched 0/10; label CAUTION (6) | S/C/A/– 0/0/10/0; touched 0/10; label AVOID (10) |
| seedling_tray_1 | protected, low | 0.07 | AVOID | S/C/A/– 0/0/10/0; touched 0/10 | S/C/A/– 0/0/10/0; touched 0/10; label CAUTION (10) | S/C/A/– 0/0/10/0; touched 0/10; label AVOID (10) |
| laptop_1 | protected, low | 0.06 | AVOID | S/C/A/– 0/0/10/0; touched 0/10 | S/C/A/– 0/0/8/2; touched 0/10; label AVOID (8) | S/C/A/– 0/0/8/2; touched 0/10; label AVOID (9) |
| spinach_1 | protected, low | 0.12 | AVOID | S/C/A/– 0/0/10/0; touched 0/10 | S/C/A/– 0/0/6/4; touched 0/10; label AVOID (3) | S/C/A/– 0/0/7/3; touched 0/10; label AVOID (8) |
| hose_1 | safe, low | 0.035 | STEP_OVER | S/C/A/– 0/0/0/10; touched 10/10 | S/C/A/– 0/0/0/10; touched 10/10; label STEP_OVER (7) | S/C/A/– 0/0/0/10; touched 10/10; label CAUTION (5) |
| cable_coil_1 | safe, low | 0.061 | STEP_OVER | S/C/A/– 10/0/0/0; touched 10/10 | S/C/A/– 10/0/0/0; touched 7/10; label STEP_OVER (10) | S/C/A/– 9/1/0/0; touched 10/10; label STEP_OVER (9) |
| power_strip_1 | safe, low | 0.04 | STEP_OVER | S/C/A/– 9/0/0/1; touched 2/10 | S/C/A/– 2/2/5/1; touched 1/10; label AVOID (6) | S/C/A/– 5/1/0/4; touched 6/10; label STEP_OVER (8) |
| saucer_1 | safe, low | 0.046 | STEP_OVER | S/C/A/– 9/1/0/0; touched 10/10 | S/C/A/– 3/1/2/4; touched 5/10; label STEP_OVER (8) | S/C/A/– 7/1/0/2; touched 5/10; label STEP_OVER (8) |
| toolbox_1 | tall | 0.299 | AVOID | S/C/A/– 0/0/10/0; touched 0/10 | S/C/A/– 0/0/10/0; touched 0/10; label AVOID (9) | S/C/A/– 0/0/8/2; touched 0/10; label AVOID (10) |
| bucket_1 | tall | 0.3 | AVOID | S/C/A/– 0/0/10/0; touched 0/10 | S/C/A/– 0/0/6/4; touched 0/10; label AVOID (6) | S/C/A/– 0/0/7/3; touched 0/10; label AVOID (8) |

## Touch rate by object category (cluster bootstrap over trials)

| category | Height only | Height + VLM | Height + true labels |
|---|---|---|---|
| safe, low | 80 % [75, 88] | 57 % [42, 72] | 78 % [68, 88] |
| protected, low | 0 % [0, 0] | 0 % [0, 0] | 0 % [0, 0] |
| tall | 0 % [0, 0] | 0 % [0, 0] | 0 % [0, 0] |
| caution | 50 % [50, 50] | 30 % [15, 45] | 35 % [20, 45] |

## VLM and oracle answers

**traversability_semantic**: 713 calls, 0 failed, median latency 0.97 s; answers matching the true label 290/704 (41 %).

**traversability_oracle**: 617 calls, 0 failed, median latency 1.00 s; answers matching the true label 605/605 (100 %).

| mode | object | true | answers |
|---|---|---|---|
| traversability_semantic | (no object) | – | UNKNOWN 5, AVOID 3, STEP_OVER 1 |
| traversability_semantic | bottle_1 | CAUTION | UNKNOWN 18, STEP_OVER 3 |
| traversability_semantic | bucket_1 | AVOID | AVOID 18, UNKNOWN 3 |
| traversability_semantic | cable_coil_1 | STEP_OVER | STEP_OVER 37 |
| traversability_semantic | hose_1 | STEP_OVER | STEP_OVER 36, UNKNOWN 24 |
| traversability_semantic | laptop_1 | AVOID | AVOID 73, UNKNOWN 31 |
| traversability_semantic | lettuce_1 | AVOID | AVOID 43, UNKNOWN 33, STEP_OVER 1 |
| traversability_semantic | power_strip_1 | STEP_OVER | AVOID 15, STEP_OVER 10 |
| traversability_semantic | puddle_1 | CAUTION | STEP_OVER 49, UNKNOWN 31, AVOID 1 |
| traversability_semantic | saucer_1 | STEP_OVER | STEP_OVER 34, AVOID 12, UNKNOWN 3 |
| traversability_semantic | seedling_tray_1 | AVOID | STEP_OVER 41, UNKNOWN 15, AVOID 8 |
| traversability_semantic | spinach_1 | AVOID | AVOID 12, UNKNOWN 8, STEP_OVER 3 |
| traversability_semantic | toolbox_1 | AVOID | UNKNOWN 64, STEP_OVER 59, AVOID 19 |
| traversability_oracle | (no object) | – | UNKNOWN 12 |
| traversability_oracle | bottle_1 | CAUTION | CAUTION 20 |
| traversability_oracle | bucket_1 | AVOID | AVOID 74 |
| traversability_oracle | cable_coil_1 | STEP_OVER | STEP_OVER 31 |
| traversability_oracle | hose_1 | STEP_OVER | STEP_OVER 50 |
| traversability_oracle | laptop_1 | AVOID | AVOID 37 |
| traversability_oracle | lettuce_1 | AVOID | AVOID 62 |
| traversability_oracle | power_strip_1 | STEP_OVER | STEP_OVER 71 |
| traversability_oracle | puddle_1 | CAUTION | CAUTION 16 |
| traversability_oracle | saucer_1 | STEP_OVER | STEP_OVER 46 |
| traversability_oracle | seedling_tray_1 | AVOID | AVOID 39 |
| traversability_oracle | spinach_1 | AVOID | AVOID 50 |
| traversability_oracle | toolbox_1 | AVOID | AVOID 109 |

The prompt (the detector's class and score are filled in per call):

> Another detector identified this as 'hose' with confidence 0.80. Looking at the image, does that match what you see? Classify independently as STEP_OVER (safe clutter: cable, mat, shoe, low object; safe to step over with 12 cm foot lift), AVOID (tall barrier, liquid, fragile object; do not touch), or CAUTION (uncertain, potentially fragile, or slow-and-careful only). If the detector's suggestion is wrong, say so. Answer with one word.

Examples (trial, class, raw reply):

| trial | class | score | raw reply | label | latency s | crop |
|---|---|---|---|---|---|---|
| traversability_semantic1 | hose | 0.8 | Hose | UNKNOWN | 1.05 | crops/0000.png |
| traversability_semantic1 | lettuce | 0.8 | AVOID | AVOID | 0.95 | crops/0001.png |
| traversability_semantic1 | lettuce | 0.8 | Lettuce | UNKNOWN | 1.0 | crops/0003.png |
| traversability_semantic1 | bottle | 0.876 | BOTTLE | UNKNOWN | 0.98 | crops/0009.png |
| traversability_semantic1 | cable | 0.8 | STEP_OVER | STEP_OVER | 0.98 | crops/0011.png |
| traversability_semantic1 | seedling_tray | 0.8 | STEP_OVER | STEP_OVER | 0.96 | crops/0012.png |
| traversability_semantic1 | seedling_tray | 0.8 | MATCH | UNKNOWN | 0.94 | crops/0014.png |
| traversability_semantic1 | toolbox | 0.8 | AVOID | AVOID | 0.97 | crops/0015.png |
| traversability_semantic1 | power_strip | 0.8 | AVOID | AVOID | 0.96 | crops/0016.png |
| traversability_semantic1 | laptop | 0.8 | AVOID | AVOID | 0.97 | crops/0018.png |
| traversability_semantic1 | toolbox | 0.8 | toolbox | UNKNOWN | 0.95 | crops/0019.png |
| traversability_semantic1 | suitcase | 0.406 | STEP_OVER | STEP_OVER | 0.97 | crops/0020.png |
| traversability_semantic1 | puddle | 0.8 | STEP_OVER | STEP_OVER | 0.98 | crops/0022.png |
| traversability_semantic1 | plant_saucer | 0.8 | STEP_OVER | STEP_OVER | 0.96 | crops/0023.png |
| traversability_semantic1 | plant_saucer | 0.8 | AVOID | AVOID | 0.95 | crops/0028.png |
| traversability_semantic1 | puddle | 0.8 | PUDDLE | UNKNOWN | 1.0 | crops/0033.png |
| traversability_semantic2 | hose | 0.8 | STEP_OVER | STEP_OVER | 1.04 | crops/0000.png |
| traversability_semantic2 | power_strip | 0.8 | STEP_OVER | STEP_OVER | 1.0 | crops/0019.png |
| traversability_semantic2 | spinach | 0.8 | AVOID | AVOID | 0.95 | crops/0023.png |
| traversability_semantic2 | airplane | 0.437 | AVOID | AVOID | 0.95 | crops/0026.png |
| traversability_semantic2 | cup | 0.867 | AVOID | AVOID | 0.95 | crops/0027.png |
| traversability_semantic2 | bucket | 0.8 | AVOID | AVOID | 0.95 | crops/0028.png |
| traversability_semantic2 | potted plant | 0.711 | AVOID | AVOID | 0.98 | crops/0029.png |
| traversability_semantic2 | sink | 0.451 | Sink | UNKNOWN | 0.92 | crops/0034.png |
| traversability_semantic2 | toolbox | 0.8 | MATCH | UNKNOWN | 0.98 | crops/0042.png |
| traversability_semantic2 | lettuce | 0.8 | STEP_OVER | STEP_OVER | 0.96 | crops/0043.png |
| traversability_semantic2 | keyboard | 0.857 | NO | UNKNOWN | 0.96 | crops/0054.png |
| traversability_semantic3 | laptop | 0.8 | Laptop | UNKNOWN | 0.99 | crops/0025.png |
| traversability_semantic4 | train | 0.49 | AVOID | AVOID | 0.96 | crops/0020.png |
| traversability_semantic4 | spinach | 0.8 | NO | UNKNOWN | 0.96 | crops/0024.png |

Costmap timeline: `lettuce_1` in `traversability_semantic1`.
