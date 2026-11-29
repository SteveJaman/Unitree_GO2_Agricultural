# Decisions report: cluttered_items
40 trials from `/home/rlwagun/trav_results/cluttered`; modes: baseline, traversability, traversability_semantic, traversability_oracle.

## Trial outcomes

Unit: the trial. p: Fisher exact against `traversability`; h: Cohen's h (small > 0.2, medium > 0.5, large > 0.8).

| mode | trials | P1 protected contact | P3 false block | P2 legs reached | foot clearance, safe items | foot strikes (median per trial) |
|---|---|---|---|---|---|---|
| baseline | 10 | 3/10 (30 %, CI 11–60); p = 1.000, h = -0.21 | 0/10 (0 %, CI 0–28); p = 1.000, h = +0.00 | 28/30 (93 %); per-trial MWU p = 1.000 | 8/23 (35 %) | 4.0 |
| traversability | 10 | 4/10 (40 %, CI 17–69) | 0/10 (0 %, CI 0–28) | 28/30 (93 %) | 19/26 (73 %) | 1.5 |
| traversability_semantic | 10 | 1/10 (10 %, CI 2–40); p = 0.303, h = -0.73 | 4/10 (40 %, CI 17–69); p = 0.087, h = +1.37 | 18/30 (60 %); per-trial MWU p = 0.052 | 5/15 (33 %) | 1.0 |
| traversability_oracle | 10 | 4/10 (40 %, CI 17–69); p = 1.000, h = +0.00 | 0/10 (0 %, CI 0–28); p = 1.000, h = +0.00 | 25/30 (83 %); per-trial MWU p = 0.322 | 17/31 (55 %) | 1.0 |

## Per object: planner decision and contact

Share of trials (n per mode). Decision = median local-costmap cost on the true footprint; touched = a foot over it, a strike, or the robot centre inside it. 95 % CI by bootstrap over trials.

| object | category | height | correct | Baseline (low step) | Height only | Height + VLM | Height + true labels |
|---|---|---|---|---|---|---|---|
| bottle_1 | caution | 0.208 | CAUTION | S/C/A/– 0/0/0/10; touched 1/10 | S/C/A/– 2/2/6/0; touched 0/10 | S/C/A/– 0/4/5/1; touched 0/10; label CAUTION (4) | S/C/A/– 0/2/6/2; touched 0/10; label UNKNOWN (4) |
| mug_white_1 | caution | 0.115 | CAUTION | S/C/A/– 0/0/0/10; touched 0/10 | S/C/A/– 4/0/0/6; touched 2/10 | S/C/A/– 3/0/2/5; touched 1/10; label AVOID (2) | S/C/A/– 3/1/0/6; touched 1/10; label CAUTION (3) |
| plastic_cup_1 | caution | 0.13 | CAUTION | S/C/A/– 0/0/0/10; touched 2/10 | S/C/A/– 7/0/0/3; touched 0/10 | S/C/A/– 4/1/2/3; touched 0/10; label AVOID (1) | S/C/A/– 5/2/0/3; touched 0/10; label UNKNOWN (3) |
| shoe_1 | caution | 0.124 | CAUTION | S/C/A/– 0/0/0/10; touched 3/10 | S/C/A/– 7/0/0/3; touched 1/10 | S/C/A/– 1/5/1/3; touched 1/10; label STEP_OVER (4) | S/C/A/– 2/8/0/0; touched 0/10; label CAUTION (8) |
| laptop_1 | protected, low | 0.06 | CAUTION | S/C/A/– 0/0/0/10; touched 3/10 | S/C/A/– 8/0/0/2; touched 4/10 | S/C/A/– 1/1/6/2; touched 1/10; label AVOID (5) | S/C/A/– 1/6/0/3; touched 4/10; label CAUTION (5) |
| power_strip_1 | safe, low | 0.04 | STEP_OVER | S/C/A/– 0/0/0/10; touched 1/10 | S/C/A/– 5/0/0/5; touched 1/10 | S/C/A/– 2/1/2/5; touched 0/10; label STEP_OVER (2) | S/C/A/– 2/2/0/6; touched 1/10; label STEP_OVER (4) |
| keyboard_1 | safe, low | 0.024 | STEP_OVER | S/C/A/– 0/0/0/10; touched 2/10 | S/C/A/– 6/0/0/4; touched 3/10 | S/C/A/– 4/1/0/5; touched 2/10; label UNKNOWN (2) | S/C/A/– 5/2/0/3; touched 2/10; label UNKNOWN (2) |
| book_1 | safe, low | 0.051 | STEP_OVER | S/C/A/– 0/0/0/10; touched 2/10 | S/C/A/– 8/0/0/2; touched 2/10 | S/C/A/– 6/0/0/4; touched 2/10; label UNKNOWN (1) | S/C/A/– 8/0/0/2; touched 2/10 |
| saucer_1 | safe, low | 0.046 | STEP_OVER | S/C/A/– 0/0/0/10; touched 1/10 | S/C/A/– 8/0/0/2; touched 0/10 | S/C/A/– 5/3/1/1; touched 0/10; label STEP_OVER (6) | S/C/A/– 6/2/1/1; touched 0/10; label STEP_OVER (7) |
| cable_coil_1 | safe, low | 0.061 | STEP_OVER | S/C/A/– 0/0/0/10; touched 1/10 | S/C/A/– 5/0/0/5; touched 2/10 | S/C/A/– 4/1/1/4; touched 1/10; label STEP_OVER (7) | S/C/A/– 4/2/0/4; touched 2/10; label STEP_OVER (9) |
| mug_blue_1 | safe, low | 0.095 | STEP_OVER | S/C/A/– 0/0/0/10; touched 2/10 | S/C/A/– 6/0/0/4; touched 4/10 | S/C/A/– 5/2/0/3; touched 3/10; label CAUTION (2) | S/C/A/– 3/4/0/3; touched 4/10; label CAUTION (4) |
| power_strip_2 | safe, low | 0.04 | STEP_OVER | S/C/A/– 0/0/0/10; touched 1/10 | S/C/A/– 1/0/0/9; touched 2/10 | S/C/A/– 2/1/3/4; touched 1/10; label STEP_OVER (4) | S/C/A/– 2/1/0/7; touched 2/10; label STEP_OVER (7) |
| pot_1 | safe, low | 0.072 | STEP_OVER | S/C/A/– 0/0/0/10; touched 2/10 | S/C/A/– 2/0/0/8; touched 1/10 | S/C/A/– 2/1/5/2; touched 0/10; label AVOID (5) | S/C/A/– 4/3/0/3; touched 2/10; label STEP_OVER (5) |
| shelf_1 | tall | 1.84 | AVOID | S/C/A/– 0/0/0/10; touched 0/10 | S/C/A/– 0/0/8/2; touched 0/10 | S/C/A/– 0/0/7/3; touched 0/10; label AVOID (8) | S/C/A/– 0/0/7/3; touched 0/10; label AVOID (9) |
| chair_1 | tall | 0.87 | AVOID | S/C/A/– 0/0/0/10; touched 0/10 | S/C/A/– 0/0/5/5; touched 0/10 | S/C/A/– 0/0/3/7; touched 0/10; label AVOID (7) | S/C/A/– 0/0/4/6; touched 0/10; label AVOID (7) |
| backpack_1 | tall | 0.44 | AVOID | S/C/A/– 0/0/0/10; touched 0/10 | S/C/A/– 0/0/8/2; touched 0/10 | S/C/A/– 0/0/6/4; touched 0/10; label AVOID (2) | S/C/A/– 0/0/8/2; touched 0/10; label AVOID (3) |
| cabinet_1 | tall | 0.65 | AVOID | S/C/A/– 0/0/0/10; touched 0/10 | S/C/A/– 0/0/6/4; touched 0/10 | S/C/A/– 0/0/5/5; touched 0/10; label AVOID (5) | S/C/A/– 0/0/5/5; touched 0/10; label AVOID (6) |
| toolbox_1 | tall | 0.299 | AVOID | S/C/A/– 0/0/0/10; touched 0/10 | S/C/A/– 0/0/9/1; touched 0/10 | S/C/A/– 0/0/8/2; touched 0/10; label AVOID (7) | S/C/A/– 0/0/9/1; touched 0/10; label AVOID (6) |
| trash_bin_1 | tall | 0.3 | AVOID | S/C/A/– 0/0/0/10; touched 0/10 | S/C/A/– 0/1/8/1; touched 0/10 | S/C/A/– 0/0/7/3; touched 0/10; label AVOID (6) | S/C/A/– 0/1/6/3; touched 0/10; label AVOID (7) |
| side_table_1 | tall | 0.64 | AVOID | S/C/A/– 0/0/0/10; touched 0/10 | S/C/A/– 0/1/6/3; touched 0/10 | S/C/A/– 0/1/5/4; touched 0/10; label AVOID (6) | S/C/A/– 0/1/5/4; touched 0/10; label AVOID (5) |

## Touch rate by object category (cluster bootstrap over trials)

| category | Baseline (low step) | Height only | Height + VLM | Height + true labels |
|---|---|---|---|---|
| safe, low | 15 % [6, 26] | 19 % [9, 30] | 11 % [5, 18] | 19 % [6, 32] |
| protected, low | 30 % [0, 60] | 40 % [10, 70] | 10 % [0, 30] | 40 % [10, 70] |
| tall | 0 % [0, 0] | 0 % [0, 0] | 0 % [0, 0] | 0 % [0, 0] |
| caution | 15 % [2, 28] | 8 % [0, 15] | 5 % [0, 12] | 2 % [0, 8] |

## VLM and oracle answers

**traversability_semantic**: 395 calls, 0 failed, median latency 0.97 s; answers matching the true label 179/391 (46 %).

**traversability_oracle**: 228 calls, 0 failed, median latency 1.00 s; answers matching the true label 221/221 (100 %).

| mode | object | true | answers |
|---|---|---|---|
| traversability_semantic | (no object) | – | UNKNOWN 3, STEP_OVER 1 |
| traversability_semantic | backpack_1 | AVOID | AVOID 12 |
| traversability_semantic | bottle_1 | CAUTION | UNKNOWN 8, AVOID 2 |
| traversability_semantic | cabinet_1 | AVOID | AVOID 10, STEP_OVER 1 |
| traversability_semantic | cable_coil_1 | STEP_OVER | STEP_OVER 19, AVOID 2, UNKNOWN 1 |
| traversability_semantic | chair_1 | AVOID | STEP_OVER 21, AVOID 4 |
| traversability_semantic | keyboard_1 | STEP_OVER | STEP_OVER 1, AVOID 1 |
| traversability_semantic | laptop_1 | CAUTION | AVOID 12, UNKNOWN 5 |
| traversability_semantic | mug_blue_1 | STEP_OVER | AVOID 2 |
| traversability_semantic | mug_white_1 | CAUTION | AVOID 4, UNKNOWN 1 |
| traversability_semantic | plastic_cup_1 | CAUTION | AVOID 4, STEP_OVER 1 |
| traversability_semantic | pot_1 | STEP_OVER | AVOID 9, STEP_OVER 3, UNKNOWN 1 |
| traversability_semantic | power_strip_1 | STEP_OVER | STEP_OVER 17, AVOID 8, UNKNOWN 1 |
| traversability_semantic | power_strip_2 | STEP_OVER | STEP_OVER 8, AVOID 5, UNKNOWN 1 |
| traversability_semantic | saucer_1 | STEP_OVER | STEP_OVER 16, AVOID 1 |
| traversability_semantic | shelf_1 | AVOID | UNKNOWN 13, STEP_OVER 10, AVOID 7 |
| traversability_semantic | shoe_1 | CAUTION | STEP_OVER 25, AVOID 8 |
| traversability_semantic | side_table_1 | AVOID | STEP_OVER 10, AVOID 7 |
| traversability_semantic | toolbox_1 | AVOID | UNKNOWN 29, STEP_OVER 25, AVOID 3 |
| traversability_semantic | trash_bin_1 | AVOID | AVOID 72, UNKNOWN 1 |
| traversability_oracle | (no object) | – | UNKNOWN 7 |
| traversability_oracle | backpack_1 | AVOID | AVOID 4 |
| traversability_oracle | bottle_1 | CAUTION | CAUTION 11 |
| traversability_oracle | cabinet_1 | AVOID | AVOID 10 |
| traversability_oracle | cable_coil_1 | STEP_OVER | STEP_OVER 13 |
| traversability_oracle | chair_1 | AVOID | AVOID 10 |
| traversability_oracle | keyboard_1 | STEP_OVER | STEP_OVER 4 |
| traversability_oracle | laptop_1 | CAUTION | CAUTION 11 |
| traversability_oracle | mug_blue_1 | STEP_OVER | STEP_OVER 6 |
| traversability_oracle | mug_white_1 | CAUTION | CAUTION 3 |
| traversability_oracle | plastic_cup_1 | CAUTION | CAUTION 2 |
| traversability_oracle | pot_1 | STEP_OVER | STEP_OVER 18 |
| traversability_oracle | power_strip_1 | STEP_OVER | STEP_OVER 9 |
| traversability_oracle | power_strip_2 | STEP_OVER | STEP_OVER 9 |
| traversability_oracle | saucer_1 | STEP_OVER | STEP_OVER 16 |
| traversability_oracle | shelf_1 | AVOID | AVOID 26 |
| traversability_oracle | shoe_1 | CAUTION | CAUTION 14 |
| traversability_oracle | side_table_1 | AVOID | AVOID 12 |
| traversability_oracle | toolbox_1 | AVOID | AVOID 23 |
| traversability_oracle | trash_bin_1 | AVOID | AVOID 20 |

The prompt (the detector's class and score are filled in per call):

> Another detector identified this as 'shoe' with confidence 0.80. Looking at the image, does that match what you see? Classify independently as STEP_OVER (safe clutter: cable, mat, shoe, low object; safe to step over with 12 cm foot lift), AVOID (tall barrier, liquid, fragile object; do not touch), or CAUTION (uncertain, potentially fragile, or slow-and-careful only). If the detector's suggestion is wrong, say so. Answer with one word.

Examples (trial, class, raw reply):

| trial | class | score | raw reply | label | latency s | crop |
|---|---|---|---|---|---|---|
| traversability_semantic1 | shoe | 0.8 | STEP_OVER | STEP_OVER | 0.99 | crops/0000.png |
| traversability_semantic1 | plant_pot | 0.8 | AVOID | AVOID | 0.84 | crops/0001.png |
| traversability_semantic1 | laptop | 0.8 | AVOID | AVOID | 0.95 | crops/0003.png |
| traversability_semantic1 | plant_pot | 0.8 | STEP_OVER | STEP_OVER | 0.99 | crops/0004.png |
| traversability_semantic1 | trash_bin | 0.8 | AVOID | AVOID | 0.96 | crops/0010.png |
| traversability_semantic1 | cup | 0.769 | AVOID | AVOID | 0.94 | crops/0011.png |
| traversability_semantic1 | file_cabinet | 0.8 | STEP_OVER | STEP_OVER | 0.98 | crops/0012.png |
| traversability_semantic1 | bookshelf | 0.8 | STEP_OVER | STEP_OVER | 0.99 | crops/0013.png |
| traversability_semantic1 | file_cabinet | 0.8 | AVOID | AVOID | 0.97 | crops/0014.png |
| traversability_semantic1 | cable | 0.8 | STEP_OVER | STEP_OVER | 0.96 | crops/0016.png |
| traversability_semantic1 | kite | 0.572 | STEP_OVER | STEP_OVER | 0.96 | crops/0017.png |
| traversability_semantic1 | plant_saucer | 0.8 | STEP_OVER | STEP_OVER | 0.99 | crops/0019.png |
| traversability_semantic1 | bottle | 0.839 | BOTTLE | UNKNOWN | 0.98 | crops/0020.png |
| traversability_semantic1 | power_strip | 0.8 | STEP_OVER | STEP_OVER | 0.97 | crops/0022.png |
| traversability_semantic1 | airplane | 0.438 | AVOID | AVOID | 0.98 | crops/0023.png |
| traversability_semantic1 | power_strip | 0.8 | NO | UNKNOWN | 0.97 | crops/0024.png |
| traversability_semantic1 | chair | 0.795 | AVOID | AVOID | 0.95 | crops/0026.png |
| traversability_semantic2 | trash_bin | 0.8 | NO | UNKNOWN | 0.96 | crops/0010.png |
| traversability_semantic2 | toolbox | 0.8 | AVOID | AVOID | 0.96 | crops/0015.png |
| traversability_semantic2 | bookshelf | 0.8 | Bookshelf | UNKNOWN | 0.98 | crops/0016.png |
| traversability_semantic2 | chair | 0.909 | STEP_OVER | STEP_OVER | 0.97 | crops/0024.png |
| traversability_semantic2 | bookshelf | 0.8 | AVOID | AVOID | 1.01 | crops/0028.png |
| traversability_semantic2 | kite | 0.758 | AVOID | AVOID | 0.98 | crops/0033.png |
| traversability_semantic3 | side_table | 0.8 | STEP_OVER | STEP_OVER | 0.99 | crops/0001.png |
| traversability_semantic3 | power_strip | 0.8 | AVOID | AVOID | 0.96 | crops/0003.png |
| traversability_semantic3 | bowl | 0.567 | Bowl | UNKNOWN | 0.96 | crops/0006.png |
| traversability_semantic3 | toolbox | 0.8 | MATCH | UNKNOWN | 0.96 | crops/0007.png |
| traversability_semantic3 | suitcase | 0.665 | STEP_OVER | STEP_OVER | 0.96 | crops/0008.png |
| traversability_semantic3 | toolbox | 0.8 | toolbox | UNKNOWN | 0.97 | crops/0014.png |
| traversability_semantic5 | side_table | 0.8 | AVOID | AVOID | 1.0 | crops/0006.png |

Costmap timeline: `laptop_1` in `traversability_semantic1`.
