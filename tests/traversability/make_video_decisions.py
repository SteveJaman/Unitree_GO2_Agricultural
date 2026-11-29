#!/usr/bin/env python3
"""The report's decision video: chase camera + live costmap + published labels, per mode.

  make_video_decisions.py VIDEO_DIR WORLD_JSON [--fps 12] [--speed 2]

VIDEO_DIR is run_video.sh's output (<mode>1/ trial folders with chase/ frames).
For every chase frame (timed by its file's modification time, the wall clock the
trial logs use) the frame shows:
  left   the chase camera
  right  the local costmap at that moment (save_costmap.py), the robot, and the true
         object outlines (green step over, amber caution, red avoid; black edge: protected)
  bottom the gait and the published label of every object within 2.5 m
Writes VIDEO_DIR/<mode>.mp4 and, with two or more modes, side_by_side.mp4 (stacked),
plus a still per mode at the moment it is closest to the first protected object.
Needs ffmpeg and Pillow (host).
"""
import argparse
import glob
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile

import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from object_costs import footprint_dist  # noqa: E402

NAME = {"traversability": "Height only", "traversability_semantic": "Height + VLM (qwen2.5vl)",
        "traversability_oracle": "Height + true labels", "baseline": "Baseline"}
BAND = {"step_over": (12, 163, 12), "caution": (250, 178, 25), "blocked": (208, 59, 59)}
LAB = {"STEP_OVER": (12, 163, 12), "CAUTION": (250, 178, 25), "AVOID": (208, 59, 59), "UNKNOWN": (137, 135, 129)}
W, H = 1280, 480


def font(size):
    for f in ("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", "/usr/share/fonts/dejavu/DejaVuSans.ttf"):
        if os.path.exists(f):
            return ImageFont.truetype(f, size)
    return ImageFont.load_default()


def load_jsonl(p):
    return [json.loads(l) for l in open(p) if l.strip()] if os.path.exists(p) else []


def band(o):
    return o.get("band") or ("step_over" if o["height"] <= 0.12 else "caution" if o["height"] < 0.22 else "blocked")


def costmap_image(s, pose, objects, size=440, span=4.0):
    g, res, org = s["grid"], float(s["resolution"]), s["origin"]
    v = np.where(g == 255, 0, g).astype(float) / 254.0
    rgb = np.stack([1 - 0.25 * v, 1 - 0.85 * v, 1 - 0.75 * v], -1)
    img = Image.fromarray((np.flipud(rgb) * 255).astype(np.uint8)).resize((g.shape[1] * 4, g.shape[0] * 4), Image.NEAREST)
    px = img.width / (g.shape[1] * res)

    def to_px(x, y):
        return ((x - org[0]) * px, img.height - (y - org[1]) * px)

    d = ImageDraw.Draw(img)
    for o in objects:
        c, s_ = math.cos(o["yaw"]), math.sin(o["yaw"])
        pts = [to_px(o["x"] + c * a - s_ * b, o["y"] + s_ * a + c * b)
               for a, b in ((o["sx"] / 2, o["sy"] / 2), (o["sx"] / 2, -o["sy"] / 2),
                            (-o["sx"] / 2, -o["sy"] / 2), (-o["sx"] / 2, o["sy"] / 2))]
        d.polygon(pts, outline=BAND[band(o)], width=3)
        if o.get("protected") or o.get("fragile"):
            d.polygon(pts, outline=(0, 0, 0), width=1)
    x, y, yaw = pose
    p0 = to_px(x, y)
    p1 = to_px(x + 0.4 * math.cos(yaw), y + 0.4 * math.sin(yaw))
    d.line([p0, p1], fill=(42, 120, 214), width=5)
    d.ellipse([p0[0] - 6, p0[1] - 6, p0[0] + 6, p0[1] + 6], fill=(42, 120, 214))
    cx, cy = p0
    half = span / 2 * px
    img = img.crop((int(cx - half), int(cy - half), int(cx + half), int(cy + half)))
    return img.resize((size, size))


def compose(mode, d, objects, out_dir, fps, speed):
    frames = sorted(glob.glob(os.path.join(d, "chase", "*.png")),
                    key=lambda p: int(re.search(r"(\d+)\.png$", p).group(1)))
    if not frames:
        return None
    times = [os.path.getmtime(f) for f in frames]
    traj = np.genfromtxt(os.path.join(d, "trajectory.csv"), delimiter=",", names=True)
    # The trajectory's t counts from the first goal (goal_nav.log "Goal received", wall clock).
    m = re.search(r"\[(\d+\.\d+)\] \[go2_goal_pose_nav\]: Goal received", open(os.path.join(d, "goal_nav.log")).read())
    epoch0 = float(m.group(1)) if m else 0.0
    tt = traj["t"] + epoch0
    snaps = sorted(glob.glob(os.path.join(d, "costmap", "*.npz")))
    snap_t = [float(np.load(f)["t"]) for f in snaps]
    sem = load_jsonl(os.path.join(d, "semantic.jsonl"))
    sem_t = [m["t"] for m in sem]
    gait = [(e["t"] + epoch0, json.loads(e["data"])["gait"]) for e in load_jsonl(os.path.join(d, "events.jsonl"))
            if e.get("kind") == "gait"]
    gait_t = [g[0] for g in gait]
    t_start, t_end = tt[0], tt[-1]
    keep = [(f, t) for f, t in zip(frames, times) if t_start <= t <= t_end][::max(1, int(speed))]
    tmp = tempfile.mkdtemp()
    f_big, f_small = font(22), font(16)
    prot = next((o for o in objects if o.get("protected") or o.get("fragile")), None)
    best = (1e9, None)
    cache = {}
    for k, (f, ts) in enumerate(keep):
        i = int(np.clip(np.searchsorted(tt, ts), 0, len(traj) - 1))
        pose = (float(traj["x"][i]), float(traj["y"][i]), float(traj["yaw"][i]))
        canvas = Image.new("RGB", (W, H), (252, 252, 251))
        cam = Image.open(f).convert("RGB")
        cam = cam.resize((int(cam.width * 410 / cam.height), 410))
        canvas.paste(cam.crop((0, 0, min(cam.width, 800), 410)), (0, 34))
        if snaps:
            j = int(np.clip(np.searchsorted(snap_t, ts) - 1, 0, len(snaps) - 1))
            if j not in cache:
                cache = {j: np.load(snaps[j])}
            canvas.paste(costmap_image(cache[j], pose, objects, 440), (820, 34))
        dr = ImageDraw.Draw(canvas)
        dr.rectangle([0, 0, W, 32], fill=(30, 30, 30))
        g = gait[int(np.clip(np.searchsorted(gait_t, ts) - 1, 0, len(gait) - 1))][1] if gait else "–"
        dr.text((10, 4), f"{NAME.get(mode, mode)}   t = {ts - t_start:5.1f} s   gait {g}", fill=(255, 255, 255), font=f_big)
        dr.text((830, 6), "local costmap (dark = high cost)", fill=(220, 220, 220), font=f_small)
        labels = []
        if sem:
            m = sem[int(np.clip(np.searchsorted(sem_t, ts) - 1, 0, len(sem) - 1))]
            for ob in m.get("obstacles", []):
                if math.hypot(ob["x"] - pose[0], ob["y"] - pose[1]) > 2.5:
                    continue
                near = min(objects, key=lambda o: footprint_dist(o, ob["x"], ob["y"]))
                if footprint_dist(near, ob["x"], ob["y"]) < 0.35:
                    labels.append((near["name"], str(ob.get("label")), ob.get("vlm") or ""))
        x = 10
        dr.rectangle([0, 446, W, H], fill=(240, 240, 238))
        if not sem:
            dr.text((x, 452), "labels: LiDAR height only (no semantic labels)", fill=(82, 81, 78), font=f_small)
        for name, lab, vlm in sorted(set(labels))[:5]:
            txt = f"{name}: {lab}" + (f" (VLM {vlm})" if vlm else "")
            dr.rectangle([x, 452, x + 12, 464], fill=LAB.get(lab, (137, 135, 129)))
            dr.text((x + 18, 449), txt, fill=(11, 11, 11), font=f_small)
            x += int(dr.textlength(txt, font=f_small)) + 40
        canvas.save(os.path.join(tmp, f"{k:06d}.png"))
        if prot is not None:
            dist = math.hypot(pose[0] - prot["x"], pose[1] - prot["y"])
            if dist < best[0]:
                best = (dist, k)
    mp4 = os.path.join(out_dir, f"{mode}.mp4")
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(fps), "-i", os.path.join(tmp, "%06d.png"),
                    "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "23", mp4], check=True)
    if best[1] is not None:
        shutil.copy(os.path.join(tmp, f"{best[1]:06d}.png"), os.path.join(out_dir, f"still_{mode}.png"))
    shutil.rmtree(tmp)
    return mp4


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("video_dir")
    ap.add_argument("world")
    ap.add_argument("--fps", type=int, default=12)
    ap.add_argument("--speed", type=int, default=2, help="keep every Nth frame (2: twice real time)")
    a = ap.parse_args()
    objects = json.load(open(a.world))["objects"]
    made = []
    for d in sorted(glob.glob(os.path.join(a.video_dir, "*1"))):
        mode = re.sub(r"\d+$", "", os.path.basename(d))
        mp4 = compose(mode, d, objects, a.video_dir, a.fps, a.speed)
        if mp4:
            made.append(mp4)
            print("wrote", mp4)
    if len(made) >= 2:
        out = os.path.join(a.video_dir, "side_by_side.mp4")
        inputs = sum((["-i", m] for m in made), [])
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", *inputs, "-filter_complex",
                        f"{''.join(f'[{i}:v]' for i in range(len(made)))}vstack=inputs={len(made)}:shortest=0[v]",
                        "-map", "[v]", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "24", out], check=True)
        print("wrote", out)


if __name__ == "__main__":
    main()
