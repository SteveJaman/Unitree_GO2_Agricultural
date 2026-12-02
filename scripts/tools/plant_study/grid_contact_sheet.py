#!/usr/bin/env python3
"""
grid_contact_sheet.py: every image of the dense grid capture on one labelled sheet, plus a table of
each view's camera position and orientation.

  python3 scripts/tools/plant_study/grid_contact_sheet.py
  python3 scripts/tools/plant_study/grid_contact_sheet.py --species basil    # the basil rack's grid
      -> docs/plant_inspection/figures/grid_capture_all_views_basil.jpg, table marker
         <!-- grid-views-table:basil -->
      -> docs/plant_inspection/figures/grid_capture_all_views.jpg
         the per-view table, written into docs/simulation/arm_image_capture_report.md between the
         markers <!-- grid-views-table --> and <!-- /grid-views-table --> (or to --table FILE)

Layout: one block per height z (top block = highest), inside a block one row per x (towards the
plant) and one column per y (-0.20 ... +0.20 m), the same order as the reachability map in
data/grid_capture_baseline/README.md. Points without an image are grey tiles with their status.

Orientation is the measured one: camera_link's world quaternion from metadata.csv, rotated into the
arm-base frame (the arm frame's yaw in the world is dog_yaw + pi: the dog parks tail-first).
  yaw   = heading of the optical axis about z, 0 = straight along x (towards the plant), + = to the left
  tilt  = elevation of the optical axis, + = looking up
  roll  = rotation about the optical axis (as commanded: 0, or +/-30 when roll 0 had no IK solution)
The aim error is the angle between the optical axis and the line from the camera to the plant
centroid (Gazebo ground truth): how well the camera actually points at the plant.
"""
import argparse
import csv
import math
import os

import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))
XS, YS, ZS = ("0.35", "0.40", "0.45"), ("-0.20", "-0.10", "0.00", "0.10", "0.20"), ("0.65", "0.75", "0.85", "0.95")
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
FONT_B = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"


def font(path, size):
    try:
        return ImageFont.truetype(path, size)
    except OSError:
        return ImageFont.load_default()


def deg(v):
    """Whole degrees with a sign, never "-0"."""
    return f"{int(round(v)) + 0:+d}"


def quat_to_R(qx, qy, qz, qw):
    return np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]])


def orientation(r):
    """(yaw, tilt, roll, aim error) in degrees, in the arm frame, from the measured world pose."""
    R_w = quat_to_R(*(float(r[f"cam_world_q{k}"]) for k in "xyzw"))
    a = float(r["dog_yaw"]) + math.pi
    c, s = math.cos(-a), math.sin(-a)
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ R_w        # camera_link in the arm frame
    fwd, left = R[:, 0], R[:, 1]                                    # x out of the lens, y to the left
    yaw = math.degrees(math.atan2(fwd[1], fwd[0]))
    tilt = math.degrees(math.asin(max(-1.0, min(1.0, fwd[2]))))
    # roll: the angle of the camera's left axis from the horizontal "left" of a roll-0 camera
    h_left = np.cross([0, 0, 1], fwd)
    h_left /= np.linalg.norm(h_left)
    roll = math.degrees(math.atan2(np.dot(np.cross(h_left, left), fwd), np.dot(h_left, left)))
    cam = np.array([float(r[f"achieved_{k}"]) for k in "xyz"])
    to_plant = np.array([float(r[f"plant_{k}"]) for k in "xyz"]) - cam
    aim = math.degrees(math.acos(max(-1.0, min(1.0, np.dot(fwd, to_plant) / np.linalg.norm(to_plant)))))
    return yaw, tilt, roll, aim


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--species", help="a species grid: data/grid_capture_baseline/species/<species>/")
    ap.add_argument("--data")
    ap.add_argument("--out")
    ap.add_argument("--report", default=os.path.join(REPO, "docs", "simulation", "arm_image_capture_report.md"))
    ap.add_argument("--table", help="write the table to this file instead of into the report")
    ap.add_argument("--tile", type=int, default=224, help="tile width in px (4:3)")
    ap.add_argument("--quality", type=int, default=80)
    a = ap.parse_args()
    base = os.path.join(REPO, "data", "grid_capture_baseline")
    fig_dir = os.path.join(REPO, "docs", "plant_inspection", "figures")
    a.data = a.data or (os.path.join(base, "species", a.species) if a.species else base)
    a.out = a.out or os.path.join(fig_dir, f"grid_capture_all_views{'_' + a.species if a.species else ''}.jpg")
    marker = "grid-views-table" + (f":{a.species}" if a.species else "")

    rows = {(r["x"], r["y"], r["z"]): r for r in csv.DictReader(open(os.path.join(a.data, "metadata.csv")))}
    tw, th = a.tile, a.tile * 3 // 4
    cap_h, pad, left_w, head_h, block_gap = 30, 6, 74, 34, 40
    cell_w, cell_h = tw + pad, th + cap_h + pad
    W = left_w + len(YS) * cell_w + pad
    H = head_h + len(ZS) * (block_gap + len(XS) * cell_h) + pad
    sheet = Image.new("RGB", (W, H), "white")
    d = ImageDraw.Draw(sheet)
    f_lab, f_cap, f_big, f_hd = font(FONT, 12), font(FONT, 11), font(FONT_B, 15), font(FONT_B, 13)

    if a.species:
        d.text((pad, 10), a.species, fill="black", font=f_big)
    for j, y in enumerate(YS):
        d.text((left_w + j * cell_w + tw // 2, 10), f"y = {float(y):+.2f} m", fill="black", font=f_hd, anchor="mt")

    table = []
    top = head_h
    for z in reversed(ZS):                                           # highest block first
        d.text((pad, top + 10), f"z = {z} m", fill="black", font=f_big)
        top += block_gap - 6
        for i, x in enumerate(XS):
            y0 = top + i * cell_h
            d.text((pad, y0 + th // 2), f"x = {x}", fill="black", font=f_lab, anchor="lm")
            for j, y in enumerate(YS):
                r = rows[(x, y, z)]
                x0 = left_w + j * cell_w
                png = os.path.join(a.data, r["image_name"] + "_rgb.png")
                if r["status"] == "CAPTURED" and os.path.exists(png):
                    im = Image.open(png).convert("RGB").resize((tw, th), Image.LANCZOS)
                    sheet.paste(im, (x0, y0))
                    yaw, tilt, roll, aim = orientation(r)
                    cap = f"yaw {deg(yaw)}°  tilt {deg(tilt)}°  roll {deg(roll)}°"
                    d.text((x0 + 2, y0 + th + 2), cap, fill="black", font=f_cap)
                    d.text((x0 + 2, y0 + th + 15), f"d {float(r['distance_to_plant_centroid']):.2f} m", fill="#444",
                           font=f_cap)
                    table.append((x, y, z, yaw, tilt, roll, aim, r))
                else:
                    d.rectangle((x0, y0, x0 + tw - 1, y0 + th - 1), fill="#d9d9d9")
                    st = r["status"] if r["status"] != "CAPTURED" else "NO IMAGE"
                    d.text((x0 + tw // 2, y0 + th // 2), st, fill="#555", font=f_lab, anchor="mm")
        top += len(XS) * cell_h
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    sheet.save(a.out, quality=a.quality, optimize=True)
    print(f"{a.out}: {len(table)} images, {W} x {H} px, {os.path.getsize(a.out) / 1024:.0f} KB")

    lines = ["| # | Image | x | y | z (m) | yaw (°) | tilt (°) | roll (°) | aim error (°) | distance (m) | "
             "quaternion world (qx, qy, qz, qw) |",
             "|---|---|---|---|---|---|---|---|---|---|---|"]
    for n, (x, y, z, yaw, tilt, roll, aim, r) in enumerate(sorted(table, key=lambda t: (t[2], t[0], float(t[1]))), 1):
        q = ", ".join(f"{float(r[f'cam_world_q{k}']):.3f}" for k in "xyzw")
        lines.append(f"| {n} | `{r['image_name']}` | {x} | {float(y):+.2f} | {z} | {round(yaw, 1) + 0:+.1f} | {round(tilt, 1) + 0:+.1f} | "
                     f"{round(roll, 1) + 0:+.1f} | {aim:.1f} | {float(r['distance_to_plant_centroid']):.3f} | {q} |")
    if a.table:
        with open(a.table, "w", newline="\n") as f:
            f.write("\n".join(lines) + "\n")
    else:
        start, end = f"<!-- {marker} -->", f"<!-- /{marker} -->"
        text = open(a.report).read()
        if start not in text or end not in text:
            raise SystemExit(f"{a.report}: markers {start} ... {end} not found")
        head, rest = text.split(start, 1)
        text = head + start + "\n" + "\n".join(lines) + "\n" + end + rest.split(end, 1)[1]
        with open(a.report, "w", newline="\n") as f:
            f.write(text)
    aims = [t[6] for t in table]
    print(f"{a.table or a.report}: table of {len(table)} rows; aim error mean {np.mean(aims):.1f}°, max {np.max(aims):.1f}°; "
          f"roll values {sorted({round(t[5]) for t in table})}")


if __name__ == "__main__":
    main()
