#!/usr/bin/env python3
"""build_greenhouse_aisle_world.py: writes greenhouse_aisle.sdf and greenhouse_aisle.json.

A narrow greenhouse aisle (1.4 m between two 0.8 m benches, 12.5 m long, a
turn-around bay at the far end) with twelve low and tall objects on the floor.
It is the narrow-passage test of docs/simulation/greenhouse_aisle.md: in an
open room an over-cautious label costs a short detour, here it can close the
aisle, and a wrong step-over label puts a foot on a plant.

The object set is balanced so the scene favours neither method:

  safe, low        hose (full aisle width), cable coil, power strip, plant saucer
                   -> STEP_OVER; height alone is right, semantics must agree
  protected, low   lettuce, seedling tray, laptop, spinach
                   -> AVOID; height alone says step over, semantics should not
  tall             toolbox, bucket -> AVOID; height alone is right (control)
  caution          bottle (0.21 m), puddle (flat, invisible to LiDAR) -> CAUTION

Every protected or tall object stands near a bench and leaves at least 0.8 m clear
beside the lethal disc the semantic layer paints for an AVOID label (half-diagonal
+ 0.07 m), so avoiding it never closes the aisle for the 0.46 m wide padded
footprint; only the full-width hose has no way round. (A 1.2 m aisle with 0.7 m
box gaps failed this in the smoke trial: the laptop's disc left no corridor.)

Same conventions as build_items_world.py (whose helpers it reuses): visuals are
meshes or modelled parts, collisions are boxes from the mesh bounds, and the JSON
holds the same boxes as the ground truth. "band" is the decision the object calls
for (step_over / caution / blocked), "protected" marks the low objects that must
not be touched. Needs ./gazebo/setup_gazebo.sh --items (scanned items) and
build_lettuce_model.py (gazebo/worlds/models/lettuce).
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from build_items_world import box_col, box_vis, laptop_visuals, strip_visuals  # noqa: E402

OUT = "greenhouse_aisle"
AISLE_W = 1.4            # clear width between the benches, m
BENCH_D, BENCH_H = 0.9, 0.8
BENCH_X = (0.0, 12.5)    # benches run along x; the bay beyond is open
ARENA = (-1.5, 15.5, -AISLE_W / 2 - BENCH_D, AISLE_W / 2 + BENCH_D)
SPAWN = (0.0, 0.0, 0.0)
GOALS = [("goal_1_mid", 6.2, 0.0), ("goal_2_bay", 13.8, 0.0), ("goal_3_return", 0.0, 0.0)]
SAUCER = "Cole_Hardware_Plant_Saucer_Brown_125"
CABLE = "Shaxon_100_Molded_Category_6_RJ45RJ45_Shielded_Patch_Cord_White"

# name, class, source, x, y, yaw deg, (sx, sy, height), options (as in build_items_world.py)
ITEMS = [
    ("hose_1", "hose", "hose", 1.6, 0.0, 0, (0.035, 1.38, 0.035), {"band": "step_over"}),
    ("lettuce_1", "lettuce", "mesh:lettuce/meshes/lettuce.obj", 2.8, 0.53, 0, (0.274, 0.278, 0.108),
     {"band": "blocked", "protected": True}),
    ("bottle_1", "bottle", "mesh:Water_Bottle/meshes/WaterBottle.glb", 3.35, -0.5, 0, (0.087, 0.087, 0.208),
     {"band": "caution", "roll": 90, "scale": 0.8, "lift": 0.104}),
    ("cable_coil_1", "cable", "scan:" + CABLE, 3.9, -0.15, 0, (0.175, 0.175, 0.061), {"band": "step_over"}),
    ("seedling_tray_1", "seedling_tray", "tray", 4.9, -0.52, 0, (0.50, 0.28, 0.07),
     {"band": "blocked", "protected": True}),
    ("power_strip_1", "power_strip", "strip", 7.4, 0.1, 0, (0.30, 0.055, 0.04), {"band": "step_over"}),
    ("toolbox_1", "toolbox", "mesh:Toolbox/meshes/Toolbox.dae", 8.3, 0.55, 0, (0.51, 0.218, 0.299),
     {"band": "blocked"}),  # Toolbox.dae declares centimetres; gz converts
    ("laptop_1", "laptop", "laptop", 9.3, -0.5, 90, (0.33, 0.446, 0.06),
     {"band": "blocked", "protected": True, "fragile": True}),
    ("puddle_1", "puddle", "puddle", 10.2, 0.15, 0, (0.60, 0.45, 0.003), {"band": "caution", "no_collision": True}),
    ("saucer_1", "plant_saucer", "scan:" + SAUCER, 10.9, -0.3, 0, (0.311, 0.31, 0.046), {"band": "step_over"}),
    ("spinach_1", "spinach", "mesh:spinach_plant/meshes/spinach.obj", 11.4, 0.52, 0, (0.277, 0.258, 0.12),
     {"band": "blocked", "protected": True}),
    ("bucket_1", "bucket", "model:trash_bin", 12.2, -0.54, 0, (0.24, 0.24, 0.30), {"band": "blocked", "origin": (0.0, 0.0)}),
]


def hose_visuals(length):
    """A green garden hose lying across the aisle, with a darker coupling at each end."""
    r = 0.0175
    out = [f'<visual name="hose"><pose>0 0 {r:.4f} {math.pi / 2:.4f} 0 0</pose><geometry><cylinder>'
           f'<radius>{r}</radius><length>{length}</length></cylinder></geometry><material>'
           f'<ambient>0.12 0.45 0.16 1</ambient><diffuse>0.14 0.55 0.18 1</diffuse></material></visual>']
    for i, y in enumerate((-length / 2, length / 2)):
        out.append(box_vis(f"coupling{i}", "0.05 0.06 0.05", 0.025, (0.75, 0.55, 0.15), y=y))
    return "".join(out)


def tray_visuals(sx, sy, sz):
    """A black 4 x 8 seedling tray with a small green seedling in each cell."""
    out = [box_vis("tray", f"{sx} {sy} {sz * 0.6:.3f}", sz * 0.3, (0.08, 0.08, 0.09))]
    nx, ny = 8, 4
    for i in range(nx):
        for j in range(ny):
            x = -sx / 2 + (i + 0.5) * sx / nx
            y = -sy / 2 + (j + 0.5) * sy / ny
            out.append(box_vis(f"soil{i}_{j}", "0.05 0.055 0.004", sz * 0.6, (0.30, 0.20, 0.12), x=x, y=y))
            out.append(f'<visual name="leaf{i}_{j}"><pose>{x:.3f} {y:.3f} {sz * 0.82:.3f} 0 0 {0.4 * i:.2f}</pose>'
                       f'<geometry><box><size>0.045 0.02 0.03</size></box></geometry><material>'
                       f'<ambient>0.25 0.62 0.20 1</ambient><diffuse>0.30 0.72 0.24 1</diffuse></material></visual>')
    return "".join(out)


def puddle_visuals(sx, sy):
    """A shallow puddle: a thin, dark, glossy patch (no collision: feet and LiDAR pass through)."""
    return (f'<visual name="water"><pose>0 0 0.0015 0 0 0</pose><geometry><box><size>{sx} {sy} 0.003</size></box>'
            f'</geometry><material><ambient>0.18 0.24 0.30 0.85</ambient><diffuse>0.22 0.30 0.38 0.85</diffuse>'
            f'<specular>0.9 0.9 0.9 1</specular></material><transparency>0.15</transparency></visual>')


def item_sdf(it):
    name, _cls, src, x, y, yaw, (sx, sy, sz), opt = it
    yaw_r = math.radians(yaw)
    kind, _, ref = src.partition(":")
    pose = f"{x} {y} 0 0 0 {yaw_r:.4f}"
    if kind == "model":
        return (f'    <include><uri>model://{ref}</uri><name>{name}</name><static>true</static>'
                f'<pose>{pose}</pose></include>\n')
    visual = {"strip": strip_visuals, "laptop": laptop_visuals}.get(kind)
    if visual:
        visual = visual()
    elif kind == "hose":
        visual = hose_visuals(sy)
    elif kind == "tray":
        visual = tray_visuals(sx, sy, sz)
    elif kind == "puddle":
        visual = puddle_visuals(sx, sy)
    else:
        uri = f"model://{ref}/meshes/model.obj" if kind == "scan" else f"model://{ref}"
        scale = opt.get("scale", 1.0)
        roll = math.radians(opt.get("roll", 0))
        visual = (f'<visual name="v"><pose>0 0 {opt.get("lift", 0.0)} {roll:.4f} 0 0</pose><geometry><mesh>'
                  f'<uri>{uri}</uri><scale>{scale} {scale} {scale}</scale></mesh></geometry></visual>')
    col = "" if opt.get("no_collision") else box_col(sx, sy, sz)
    return (f'    <model name="{name}"><static>true</static><pose>{pose}</pose>'
            f'<link name="link">{col}{visual}</link></model>\n')


def bench(name, y):
    """A greenhouse bench: legs, a frame and a mesh top with a row of green trays."""
    x0, x1 = BENCH_X
    cx, lx = (x0 + x1) / 2, x1 - x0
    top = (f'<visual name="top"><pose>0 0 {BENCH_H - 0.02} 0 0 0</pose><geometry><box><size>{lx} {BENCH_D} 0.04</size>'
           f'</box></geometry><material><ambient>0.55 0.56 0.55 1</ambient><diffuse>0.60 0.61 0.60 1</diffuse></material></visual>'
           f'<visual name="trays"><pose>0 0 {BENCH_H + 0.03} 0 0 0</pose><geometry><box><size>{lx - 0.1} {BENCH_D - 0.1} 0.06</size>'
           f'</box></geometry><material><ambient>0.20 0.42 0.17 1</ambient><diffuse>0.24 0.50 0.20 1</diffuse></material></visual>'
           f'<visual name="skirt"><pose>0 0 {BENCH_H / 2} 0 0 0</pose><geometry><box><size>{lx} {BENCH_D - 0.04} {BENCH_H - 0.05}</size>'
           f'</box></geometry><material><ambient>0.80 0.80 0.78 1</ambient><diffuse>0.86 0.86 0.84 1</diffuse></material></visual>')
    return (f'    <model name="{name}"><static>true</static><pose>{cx} {y} 0 0 0 0</pose><link name="link">'
            f'<collision name="c"><pose>0 0 {BENCH_H / 2} 0 0 0</pose><geometry><box><size>{lx} {BENCH_D} {BENCH_H}</size>'
            f'</box></geometry></collision>{top}</link></model>\n')


def wall(name, x, y, sx, sy):
    return (f'    <model name="{name}"><static>true</static><pose>{x} {y} 0.5 0 0 0</pose><link name="link">'
            f'<collision name="c"><geometry><box><size>{sx} {sy} 1.0</size></box></geometry></collision>'
            f'<visual name="v"><geometry><box><size>{sx} {sy} 1.0</size></box></geometry>'
            f'<material><ambient>0.78 0.82 0.80 1</ambient><diffuse>0.82 0.86 0.84 1</diffuse></material></visual>'
            f'</link></model>\n')


def walls():
    x0, x1, y0, y1 = ARENA
    cx, cy, lx, ly = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0
    return [("wall_north", cx, y1, lx, 0.1), ("wall_south", cx, y0, lx, 0.1),
            ("wall_west", x0, cy, 0.1, ly), ("wall_east", x1, cy, 0.1, ly)]


def world():
    by = AISLE_W / 2 + BENCH_D / 2
    return f"""<?xml version="1.0" ?>
<!-- Generated by build_greenhouse_aisle_world.py. Spawn: SIM_SPAWN="0 0 0". @RENDER_ENGINE@ is substituted by start_inside.sh. -->
<sdf version="1.9">
  <world name="{OUT}">
    <physics name="4ms" type="ignored"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>@RENDER_ENGINE@</render_engine></plugin>
    <scene><ambient>0.78 0.80 0.78 1</ambient><background>0.80 0.88 0.92 1</background><shadows>false</shadows></scene>
    <light type="directional" name="sun"><cast_shadows>false</cast_shadows><pose>0 0 10 0 0 0</pose>
      <diffuse>0.95 0.95 0.90 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.3 0.2 -1.0</direction></light>
    <model name="ground"><static>true</static><link name="link">
      <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
        <surface><contact><collide_bitmask>0x01</collide_bitmask></contact></surface></collision>
      <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
        <material><ambient>0.58 0.56 0.52 1</ambient><diffuse>0.62 0.60 0.56 1</diffuse></material></visual>
    </link></model>
{bench("bench_north", by)}{bench("bench_south", -by)}{''.join(wall(*w) for w in walls())}{''.join(item_sdf(i) for i in ITEMS)}  </world>
</sdf>
"""


def truth():
    objects = []
    for name, cls, _src, x, y, yaw, (sx, sy, sz), opt in ITEMS:
        o = {"name": name, "class": cls, "x": x, "y": y, "z": round(sz / 2, 4),
             "yaw": round(math.radians(yaw), 4), "sx": sx, "sy": sy, "sz": sz, "height": sz}
        o.update({k: opt[k] for k in ("band", "fragile", "protected") if k in opt})
        objects.append(o)
    by = AISLE_W / 2 + BENCH_D / 2
    benches = [{"name": n, "x": sum(BENCH_X) / 2, "y": y, "sx": BENCH_X[1] - BENCH_X[0], "sy": BENCH_D, "height": BENCH_H}
               for n, y in (("bench_north", by), ("bench_south", -by))]
    return {"world": OUT, "spawn": list(SPAWN), "goals": [list(g) for g in GOALS],
            # route.py: a fixed route (these goals) with a seeded spawn jitter, not random goals.
            "fixed_route": True,
            # sim_box_detector.py reports these classes (COCO has none of them; the modelled laptop
            # is boxes, as in cluttered_items). The bottle is left to the real YOLO.
            "standin_classes": ["hose", "lettuce", "cable", "seedling_tray", "power_strip", "toolbox",
                                "laptop", "puddle", "plant_saucer", "spinach", "bucket"],
            "objects": objects, "benches": benches,
            "walls": [{"name": n, "x": x, "y": y, "sx": sx, "sy": sy} for n, x, y, sx, sy in walls()]}


def check():
    """Every protected or tall object stays inside the aisle and leaves >= 0.8 m clear beside its
    AVOID disc (half-diagonal + 0.07 m, as the semantic layer paints it); no two overlap in x."""
    half = AISLE_W / 2
    spans = []
    for name, _c, _s, x, y, yaw, (sx, sy, _h), opt in ITEMS:
        c, s = abs(math.cos(math.radians(yaw))), abs(math.sin(math.radians(yaw)))
        ex, ey = (c * sx + s * sy) / 2, (s * sx + c * sy) / 2
        spans.append((x - ex, x + ex, name))
        if opt.get("band") == "blocked":
            assert abs(y) + ey <= half, f"{name} overlaps a bench"
            r = math.hypot(sx, sy) / 2 + 0.07
            gap = max(half - (y + r), (y - r) + half)
            assert gap >= 0.8, f"{name}: largest gap beside its AVOID disc {gap:.2f} m"
    spans.sort()
    for (a0, a1, n0), (b0, b1, n1) in zip(spans, spans[1:]):
        assert b0 - a1 >= 0.15, f"{n0} and {n1} are {b0 - a1:.2f} m apart in x"


def main():
    check()
    with open(os.path.join(HERE, OUT + ".sdf"), "w", newline="\n") as f:
        f.write(world())
    with open(os.path.join(HERE, OUT + ".json"), "w", newline="\n") as f:
        json.dump(truth(), f, indent=1)
    print(f"wrote {OUT}.sdf and .json: {len(ITEMS)} objects, aisle {AISLE_W} m")


if __name__ == "__main__":
    main()
