# Disease baseline: synthetic lettuce lesions (whiteboard step 3, prep)

[Overview](README.md) · [Plan](PLAN.md) · [Frontier](frontier.md) · [Species](species.md) ·
[Early stop](early_stop.md) · [Mobile base](mobile_base.md) · [Videos](videos.md) ·
[Equations](equations.md) · [Docs index](../README.md)

**What this is.** A first, synthetic disease set-up in Gazebo, so the YOLO detector can be trained
to tell a healthy lettuce from a diseased one: lesions painted on a random subset of a lettuce's
leaves, a rack with healthy and diseased plants, a two-class dataset and a fine-tuned detector.
It is a pipeline proof, not a model of a real disease.

## How the lesions work

![Leaf textures](figures/lesion_textures.jpg)

1. **The lettuce is made of leaves.** Our lettuce
   ([`build_lettuce_model.py`](../../gazebo/worlds/build_lettuce_model.py)) is 22 generated leaves,
   from the outer leaves (0) to the heart (21). Every leaf is its own block of the mesh, and all
   leaves share one leaf texture.
2. **Pick the diseased leaves.** [`build_lesion_lettuce.py`](../../gazebo/worlds/build_lesion_lettuce.py)
   picks a random subset of the 16 outer leaves (with a fixed seed, so it is repeatable). The 6
   heart leaves are left out: they are hidden under the others.
3. **Paint the lesions.** It copies the leaf texture and paints leaf spots on it: a dark brown
   **necrotic** centre (2-6 px on the 512 px texture) inside a yellow **chlorotic halo** about twice
   as wide, with soft edges, scattered over the whole texture.
4. **Only the chosen leaves get it.** The diseased leaves are switched to a second material that
   uses the painted texture; the other leaves keep the healthy one. The shape, the collision
   cylinder and the planning-scene sphere are unchanged.
5. **Ground truth.** It also writes the lesion mask (white = lesion on the texture) and
   `lesion.json`: the seed, which leaves are diseased, the number of spots and the share of the
   plant's leaf area under a lesion.

Three variants:

| Variant | Diseased leaves | Spots | Lesion share of the plant's leaf area |
|---|---|---|---|
| `lettuce_lesion_mild` | 4 of 22 | 70 | 1.5 % |
| `lettuce_lesion_severe` | 8 of 22 | 150 | 6.6 % |
| `lettuce_lesion_severe_b` | 7 of 22 | 140 | 4.3 % |

## The rack

`build_cropking_nft46_world.py --lesion` writes `cropking_nft46_lesion`: the NFT 4-6 with eight
lettuces (five on the front channel, three behind). Three are diseased: front sites 2 (mild) and
4 (severe), and channel 3 site 4 (severe_b). Healthy plants carry Gazebo label 1, diseased plants
label 6, so the simulated bounding-box camera tells them apart. The control world
(`cropking_nft46`) is unchanged.

## The dataset

[`lettuce_dataset.py`](../../scripts/tools/lettuce_dataset.py) with `--classes
1:lettuce_healthy,6:lettuce_diseased` places a camera around the rack (35 % of the frames copy
the claw camera's view from the dog), renders RGB and takes Gazebo's 2-D boxes. Two rules keep
the labels honest:

- **A diseased plant counts as diseased only where its lesions are visible.** In each frame, the
  box of a diseased plant is checked for lesion-coloured pixels (redder than green and well above
  blue: true for both lesion colours, never for leaf or rack). With fewer than 30, the plant is
  labelled healthy in that frame: seen from that side, it looks healthy. 605 of the diseased
  boxes were relabelled this way.
- **Boxes with almost no plant in them are dropped.** Gazebo also reports a box for a plant that
  is mostly out of the frame; such a box can cover a wall and a neighbouring plant. A box is
  dropped when it touches three image edges or less than 15 % of it is leaf or lesion (6 boxes).

Result: 400 frames (350 train, 50 held out), 2,046 healthy and 326 diseased boxes.

## The detector

YOLO11s fine-tuned from our lettuce detector for 30 epochs (weights:
`~/.cache/go2-yolo/lettuce_lesion_yolo11s.pt`, not in git). On the 50 held-out frames:

| Class | Precision | Recall | mAP50 | mAP50-95 |
|---|---|---|---|---|
| healthy | 0.945 | 0.804 | 0.894 | 0.731 |
| diseased | 0.899 | 0.872 | 0.926 | 0.811 |
| all | 0.922 | 0.838 | 0.910 | 0.771 |

![Detections on held-out frames](figures/lesion_detections.jpg)

## Limits

- **Synthetic lesions.** Painted spots on a static mesh, one disease look (leaf spot), no real
  pathology, no growth over time. Real images are needed before any claim about real disease.
- **Same plants in training and evaluation.** The held-out frames are every 8th frame, so they show
  the same eight plants from new angles. The numbers measure the pipeline, not generalisation to
  new plants; a held-out-plant split (new seeds, new sites) is the next step.
- **Lesion visibility by colour.** The visibility rule works because the lesion colours never occur
  on the healthy lettuce or the rack in this world; a real scene would need the mask instead.
- **Crowded rack.** Neighbouring lettuces touch, so healthy and diseased boxes overlap.

## Reproduce

```bash
python3 gazebo/worlds/build_lesion_lettuce.py                    # the three diseased variants
(cd gazebo/worlds && python3 build_cropking_nft46_world.py --lesion)
python3 scripts/tools/lettuce_dataset.py --world cropking_nft46_lesion \
    --classes 1:lettuce_healthy,6:lettuce_diseased --class-name lettuce_lesion --frames 400 --seed 61 \
    --out ~/.cache/go2-yolo/lettuce_lesion_dataset
python3 scripts/tools/lettuce_dataset.py --train-only --classes 1:lettuce_healthy,6:lettuce_diseased \
    --class-name lettuce_lesion --epochs 30 --from-weights ~/.cache/go2-yolo/lettuce_yolo11s.pt \
    --out ~/.cache/go2-yolo/lettuce_lesion_dataset
```
