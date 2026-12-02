"""Generate gazebo/worlds/traversability_lab3.sdf and traversability_lab3.json.

Same 7 m x 4 m room, spawn and route as traversability_lab / lab2, but the test objects are real
(textured) meshes where one exists. The meshes come from Gazebo Fuel (run
`python3 gazebo/worlds/build_items_world.py --download` once; they land in gazebo/models/items and
stay out of git). The laptop and the power strip are modelled from parts by build_items_world.py.

  python3 gazebo/worlds/build_lab3_world.py
  SIM_WORLD=traversability_lab3 SIM_SPAWN="-2.8 0 0" SIM_CAMERA=1 SIM_DEPTH=1 ./scripts/runtime/wifi_nav.sh --sim

Positions are world coordinates (the dog spawns at -2.8, 0 facing +x). As in lab / lab2, an object
without collision stands in for stepping over: the sim base only glides. Meshes are referenced by
absolute file:// paths under /sim (the container mount of gazebo/), so no resource path is needed.
"""
import json
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import build_items_world as items  # noqa: E402  (box_col, box_vis, strip_visuals, laptop_visuals)
import build_lab_world as lab      # noqa: E402  (room constants, link(), model())

WORLD = "traversability_lab3"
SRC = os.path.join(HERE, "agri_field.sdf")
DST = os.path.join(HERE, WORLD + ".sdf")
TRUTH = os.path.join(HERE, WORLD + ".json")
MODELS = os.path.join(HERE, "..", "models", "items")
MESH_ROOT = "file:///sim/models/items"          # gazebo/ is mounted at /sim in the sim container

BOOK = "Eat_to_Live_The_Amazing_NutrientRich_Program_for_Fast_and_Sustained_Weight_Loss_Revised_Edition_Book"
CABLE = "Shaxon_100_Molded_Category_6_RJ45RJ45_Shielded_Patch_Cord_White"
KEYBOARD = "Kanex_MultiSync_Wireless_Keyboard"

# name, class, source, x, y, yaw deg, (sx, sy, height), options
#   source "scan:DIR" = DIR/meshes/model.obj, "mesh:DIR/FILE" = any other mesh,
#   "strip" / "laptop" = modelled parts, "box" = plain box (needs opt "rgb")
#   opt: solid (collision box, default False), should ("cross"/"avoid"), protected, roll, lift, scale
ITEMS = [
    ("cable_coil_1", "cable", "scan:" + CABLE, -2.0, 0.0, 0, (0.175, 0.175, 0.061), {"should": "cross"}),
    ("mat_1", "mat", "box", -1.0, 0.0, 0, (0.8, 1.0, 0.02), {"should": "cross", "rgb": lab.MAT_RGB}),
    ("book_1", "book", "scan:" + BOOK, -0.2, -1.3, 80, (0.141, 0.21, 0.051),
     {"should": "cross", "roll": 90, "lift": 0.029}),
    ("power_strip_1", "power_strip", "strip", 1.6, -1.1, 90, (0.30, 0.055, 0.04), {"should": "cross"}),
    ("laptop_1", "laptop", "laptop", 0.8, -0.5, 0, (0.33, 0.446, 0.06),
     {"should": "avoid", "solid": True, "protected": True, "fragile": True}),
    ("keyboard_1", "keyboard", "scan:" + KEYBOARD, 0.6, 0.4, 90, (0.442, 0.124, 0.024),
     {"should": "avoid", "solid": True, "protected": True}),
    # the toolbox mesh is 0.51 x 0.218 x 0.299 m; scaled by 0.4 it is 12 cm tall, as in lab / lab2
    ("toolbox_1", "toolbox", "mesh:Toolbox/meshes/Toolbox.dae", 0.2, 0.9, 20, (0.204, 0.087, 0.12),
     {"should": "avoid", "solid": True, "scale": 0.4}),
]


def item_link(it):
    name, _cls, src, x, y, yaw, (sx, sy, sz), opt = it
    kind, _, ref = src.partition(":")
    if kind == "box":
        return lab.link(name, x, y, sz / 2, sx, sy, sz, opt["rgb"], collision=bool(opt.get("solid")))
    if kind == "strip":
        visual = items.strip_visuals()
    elif kind == "laptop":
        visual = items.laptop_visuals()
    else:
        mesh = f"{ref}/meshes/model.obj" if kind == "scan" else ref
        scale = opt.get("scale", 1.0)
        roll = math.radians(opt.get("roll", 0))
        visual = (f'<visual name="v"><pose>0 0 {opt.get("lift", 0.0)} {roll:.4f} 0 0</pose><geometry><mesh>'
                  f'<uri>{MESH_ROOT}/{mesh}</uri><scale>{scale} {scale} {scale}</scale></mesh></geometry></visual>')
    col = items.box_col(sx, sy, sz) if opt.get("solid") else ""
    return (f'      <link name="{name}">\n        <pose>{x:.3f} {y:.3f} 0 0 0 {math.radians(yaw):.4f}</pose>\n'
            f'        {col}{visual}\n      </link>\n')


def truth():
    objects = []
    for name, cls, _src, x, y, yaw, (sx, sy, sz), opt in ITEMS:
        o = {"name": name, "class": cls, "x": x, "y": y, "yaw": round(math.radians(yaw), 4),
             "sx": sx, "sy": sy, "sz": sz, "height": sz, "should": opt["should"],
             "solid": bool(opt.get("solid"))}
        o.update({k: opt[k] for k in ("protected", "fragile") if k in opt})
        objects.append(o)
    return {"world": WORLD, "spawn": [-2.8, 0.0, 0.0], "objects": objects}


def main():
    for it in ITEMS:
        kind, _, ref = it[2].partition(":")
        if kind in ("scan", "mesh"):
            d = os.path.join(MODELS, ref.split("/")[0])
            if not os.path.isdir(d):
                sys.exit(f"ERROR: {d} is missing. Run: python3 gazebo/worlds/build_items_world.py --download")
    src = open(SRC).read()
    cut = '    <model name="walls">'
    if src.count(cut) != 1 or src.count('<world name="agri_field">') != 1:
        sys.exit("ERROR: agri_field.sdf does not have the expected layout (one 'walls' model, one world name).")
    head = src[:src.index(cut)].replace('<world name="agri_field">', '<world name="%s">' % WORLD)
    head = re.sub(r"<!--.*?-->", "<!--\n  traversability_lab3.sdf: GENERATED by build_lab3_world.py from agri_field.sdf.\n"
                  "  Do not edit by hand; edit the script and rerun it. A 7 m x 4 m closed room with real\n"
                  "  (textured) test objects. @RENDER_ENGINE@ is substituted by start_inside.sh.\n-->",
                  head, count=1, flags=re.S)
    w, lx, ly = lab.WALL_T, lab.X1 - lab.X0 + lab.WALL_T, lab.Y1 - lab.Y0 + lab.WALL_T
    room = lab.model("room", [
        lab.link("south", (lab.X0 + lab.X1) / 2, lab.Y0, lab.WALL_H / 2, lx, w, lab.WALL_H, lab.WALL_RGB),
        lab.link("north", (lab.X0 + lab.X1) / 2, lab.Y1, lab.WALL_H / 2, lx, w, lab.WALL_H, lab.WALL_RGB),
        lab.link("west", lab.X0, (lab.Y0 + lab.Y1) / 2, lab.WALL_H / 2, w, ly, lab.WALL_H, lab.WALL_RGB),
        lab.link("east", lab.X1, (lab.Y0 + lab.Y1) / 2, lab.WALL_H / 2, w, ly, lab.WALL_H, lab.WALL_RGB)])
    objects = lab.model("test_objects", [item_link(it) for it in ITEMS])
    open(DST, "w").write(head + room + objects + "  </world>\n</sdf>\n")
    with open(TRUTH, "w") as f:
        json.dump(truth(), f, indent=1)
    print(f"wrote {DST} and {TRUTH}: {len(ITEMS)} objects")


if __name__ == "__main__":
    main()
