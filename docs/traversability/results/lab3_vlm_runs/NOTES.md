# lab3 real-mesh VLM runs (2026-12-01, simulation only)

World `traversability_lab3` (gazebo/worlds/build_lab3_world.py): real textured meshes for cable coil,
book, keyboard, toolbox; laptop and power strip built from parts; mat is a plain box. Ubuntu VM, sim
runs at about 0.5x-0.85x real time. Height from the depth camera, node output not connected to Nav2.
VLM: qwen2.5vl:latest through Ollama on a Mac. Detection here means the VLM names the object itself.

| Run | What changed | Result |
|---|---|---|
| F | first lab3 run, Ollama URL wrong | no VLM answers, not valid for the VLM |
| F2 | original prompt, wide crops | most objects named "cable"; 1 of 9 matched names right (mat) |
| F3 | revised prompt (name first, generic categories), wide crops | 1 of 13 matched names right (mat); every label step_over; laptop and keyboard ended caution; toolbox avoid only by the 8 cm height rule |
| F4 | tighter crop (0.8x object, min 24 px) and 1.3 m distance gate, extra route goal | cable named right; laptop and keyboard ended traversable (wrong); never avoid or fragile. Partial: the robot got stuck on the laptop (solid collision model, below the 0.15 m costmap limit) |
| crop tests | saved crops re-asked offline with neutral prompts | the same crop gave different names under different wording (laptop: "tape", "floor", "Laptop"); cable coil recognised each time; keyboard close-up read as "cable", "floor", "Shoe" |

Findings: the 7B VLM does not reliably name 2-10 cm objects from this camera, depends strongly on prompt
wording, and gave avoid or fragile once in 52 answers (F2, wrongly, on the mat), so the operator-list rule never protected a laptop or keyboard. Accuracy over F2 to F4: names right 3 of 28 (11 %), verdicts right 14 of 28 (50 %, same as always answering step over); script: acc.py. Not
tried: a different vision model, higher camera resolution, voting over several views.
Run settings: see the commit that changed the prompt and crop (separate commit, can be reverted).
