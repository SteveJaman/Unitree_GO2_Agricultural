#!/usr/bin/env python3
"""
cday_stepover_demo.py: the smallest step-over demo, runnable from a laptop in WSL with the
dog on a phone hotspot (no lab router, no workstation).

Three subcommands, run in order:

  check   Can this machine see the dog? Pings the robot, then lists the robot's ROS 2 topics
          (ROS 2 discovery is multicast, so a hotspot that blocks multicast shows up here).
  detect  Run YOLO11s on one camera frame, turn each detection into a 3D box in the camera
          frame using the depth image, estimate its height above the floor, and save every
          box to a coords JSON. Input is a live ROS 2 topic or saved files (for tests).
  decide  Read the coords JSON and give each object a step-over or avoid decision. Protected
          classes (scripts/config/protected_classes.yaml) are always avoid.

Examples (from the repo root, inside WSL):

  python3 scripts/tools/cday_stepover_demo.py check --robot-ip 192.168.43.10
  python3 scripts/tools/cday_stepover_demo.py detect --live --camera-height 0.30 --out demo_coords.json
  python3 scripts/tools/cday_stepover_demo.py detect --image f.png --depth d.png --intrinsics 462.8 462.8 320 240 \
      --camera-height 0.30 --out demo_coords.json
  python3 scripts/tools/cday_stepover_demo.py decide --coords demo_coords.json

Geometry (the stated assumption, checked in the sim before it is trusted on the robot):
  The camera looks level and sits --camera-height metres above the floor, the floor is flat.
  A pixel (u, v) with depth z is at camera-frame x = (u - cx) z / fx, y = (v - cy) z / fy
  (y points down), z forward. Its height above the floor is camera_height - y. The box height
  is the height of its top edge, taken from the median depth of the top rows of the box.
  If the camera tilts, or the floor is not flat, the height is wrong: check it with a tape
  measure before the showcase.

Robot setup (WSL on Windows, hotspot on the laptop), once:
  1. Windows: Settings > Network > Mobile hotspot, on. Connect the Go2 to it, or set the
     robot's Wi-Fi to the hotspot (the Go2 gets its address from the hotspot).
  2. WSL: %UserProfile%\\.wslconfig must contain
         [wsl2]
         networkingMode=mirrored
     then run `wsl --shutdown` from Windows. Mirrored networking lets DDS multicast reach
     WSL. NAT mode does not, and `check` will show zero topics.
  3. In WSL: export ROS_DOMAIN_ID=64 (the camera's domain), RMW_IMPLEMENTATION=rmw_cyclonedds_cpp,
     ROS_LOCALHOST_ONLY=0, and source /opt/ros/humble/setup.bash.

Dependencies (only the ones a subcommand needs are imported):
  check   stdlib; `ros2 topic list` if the ROS 2 CLI is on PATH
  detect  numpy, pillow; ultralytics (YOLO11s) for a live or image run; rclpy for --live
  decide  stdlib (PyYAML optional for the protected list)

Status: the geometry (--selftest) and detect/decide are tested offline on a synthetic scene.
The live path and the hotspot link have NOT yet been run on the dog. Run `check` first.
"""

import argparse
import json
import math
import os
import shutil
import subprocess
import sys
import time

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
STEP_OVER_MAX_M = 0.12  # the foot-lift ceiling (docs/hardware/traversability_handoff.md)
PROTECTED_DEFAULT = ["potted plant", "vase", "laptop", "cell phone", "tv", "person", "cat", "dog", "wine glass"]
CAMERA_TOPIC = "/camera/image_raw"
DEPTH_TOPIC = "/camera/depth/image_raw"


def norm(name):
    """Class names match case-insensitively and with "_" or " " alike (as the robot's node does)."""
    return str(name).strip().lower().replace("_", " ")


def protected_classes():
    """The operator's list, read from scripts/config/protected_classes.yaml (a ROS parameter file:
    vlm_heuristic_node > ros__parameters > protected_classes). Falls back to the built-in list."""
    path = os.path.join(REPO, "scripts/config/protected_classes.yaml")
    try:
        import yaml  # optional

        data = yaml.safe_load(open(path))
        items = data["vlm_heuristic_node"]["ros__parameters"]["protected_classes"]
        return [norm(x) for x in items]
    except Exception:
        return [norm(x) for x in PROTECTED_DEFAULT]


# ---------------------------------------------------------------- check
def cmd_check(a):
    ok = True
    ping = subprocess.run(["ping", "-c", "3", "-W", "2", a.robot_ip], capture_output=True, text=True)
    reach = ping.returncode == 0
    print(f"[check] ping {a.robot_ip}: {'OK' if reach else 'NO REPLY'}")
    if not reach:
        ok = False
        print("        the robot is not on this network. Check the hotspot and the robot's Wi-Fi.")
    if shutil.which("ros2") is None:
        print("[check] ros2 not on PATH: source /opt/ros/humble/setup.bash and retry")
        return 1 if not ok else 2
    env = dict(os.environ, ROS_DOMAIN_ID=os.environ.get("ROS_DOMAIN_ID", "64"), ROS_LOCALHOST_ONLY="0")
    out = ""
    for _ in range(a.tries):
        r = subprocess.run(["ros2", "topic", "list"], capture_output=True, text=True, env=env, timeout=20)
        out = r.stdout
        if any(t.startswith("/") for t in out.split()):
            break
        time.sleep(2)
    topics = [t for t in out.split() if t.startswith("/")]
    print(f"[check] ROS 2 domain {env['ROS_DOMAIN_ID']}: {len(topics)} topics")
    need = [CAMERA_TOPIC, "/lidar3d/obstacle_points"]
    for t in need:
        print(f"        {t}: {'OK' if t in topics else 'MISSING'}")
    if not topics:
        ok = False
        print("        no topics: the robot is not publishing, or multicast is blocked. Check the robot is on, then WSL networkingMode=mirrored (see the header).")
    return 0 if ok and all(t in topics for t in need) else 1


# ---------------------------------------------------------------- detect
def read_depth(path):
    from PIL import Image
    import numpy as np

    d = np.asarray(Image.open(path)).astype(np.float32)
    return d / 1000.0 if d.max() > 100 else d  # 16-bit mm or float metres


def read_rgb(path):
    from PIL import Image
    import numpy as np

    return np.asarray(Image.open(path).convert("RGB"))


def run_yolo(rgb, conf):
    from ultralytics import YOLO

    model = YOLO(os.path.join(REPO, "weights", "yolo11s.pt")) if os.path.exists(
        os.path.join(REPO, "weights", "yolo11s.pt")) else YOLO("yolo11s.pt")
    r = model.predict(rgb, conf=conf, imgsz=640, verbose=False)[0]
    return [{"class": model.names[int(c)], "score": round(float(s), 3), "bbox": [float(v) for v in b]}
            for c, s, b in zip(r.boxes.cls, r.boxes.conf, r.boxes.xyxy)]


def box3d(bbox, depth, fx, fy, cx, cy, camera_height):
    """3D box of one detection from its pixel box and the depth image (camera frame, metres).

    Returns dict with the min/max corners and the height above the floor, or None if the box has
    no valid depth. Height = camera_height - y, y taken at the top rows of the box, which is the
    height of the object's top edge (the floor-flat, level-camera assumption in the header)."""
    import numpy as np

    u0, v0, u1, v1 = [int(round(x)) for x in bbox]
    h, w = depth.shape
    u0, v0, u1, v1 = max(0, u0), max(0, v0), min(w - 1, u1), min(h - 1, v1)
    patch = depth[v0:v1 + 1, u0:u1 + 1]
    valid = np.isfinite(patch) & (patch > 0.05) & (patch < 10.0)
    # the floor behind an object is at the depth the flat floor would have on that row:
    # z_floor = fy * camera_height / (v - cy), for rows below the horizon. A pixel that is
    # clearly nearer than that is the object, not the floor (the floor shows around every object).
    rows = np.arange(v0, v1 + 1, dtype=np.float32)[:, None] - cy
    with np.errstate(divide="ignore"):
        z_floor = np.where(rows > 0, fy * camera_height / np.maximum(rows, 1e-6), np.inf)
    obj = valid & (patch < 0.9 * z_floor)
    z = patch[obj]
    if z.size < 20:
        return None
    z_med = float(np.median(z))
    vv, uu = np.nonzero(obj)
    zz = patch[vv, uu]
    xs = (uu + u0 - cx) * zz / fx
    ys = (vv + v0 - cy) * zz / fy
    # height of the top edge: the highest valid pixels of the box (smallest v), their median depth
    v_min = int(vv.min())
    span = max(1, int(vv.max()) - v_min)
    sel = vv <= v_min + max(1, int(0.1 * span))
    z_top = float(np.median(zz[sel]))
    y_top = (v_min + v0 - cy) * z_top / fy
    height = camera_height - y_top
    return {
        "min_m": [round(float(xs.min()), 3), round(float(ys.min()), 3), round(float(zz.min()), 3)],
        "max_m": [round(float(xs.max()), 3), round(float(ys.max()), 3), round(float(zz.max()), 3)],
        "centre_m": [round(float(np.median(xs)), 3), round(float(np.median(ys)), 3), round(z_med, 3)],
        "height_m": round(max(0.0, float(height)), 3),
        "valid_depth_px": int(z.size),
    }


def cmd_detect(a):
    import numpy as np

    if a.live:
        rgb, depth, fx, fy, cx, cy = grab_live(a.timeout)
    else:
        if not (a.image and a.depth and a.intrinsics):
            sys.exit("detect: give --image, --depth and --intrinsics fx fy cx cy, or --live")
        rgb = read_rgb(a.image)
        depth = read_depth(a.depth)
        fx, fy, cx, cy = a.intrinsics
    if a.dets:  # detections from a file, for tests without YOLO
        dets = json.load(open(a.dets))
    else:
        dets = run_yolo(rgb, a.conf)
    prot = set(protected_classes())
    objects = []
    for d in dets:
        box = box3d(d["bbox"], depth, fx, fy, cx, cy, a.camera_height)
        o = {"class": d["class"], "score": d["score"], "bbox_px": d["bbox"],
             "protected": norm(d["class"]) in prot}
        o.update(box if box else {"height_m": None, "note": "no valid depth in the box"})
        objects.append(o)
    out = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "camera_height_m": a.camera_height,
           "intrinsics": [fx, fy, cx, cy], "image_shape": list(rgb.shape[:2]), "objects": objects}
    json.dump(out, open(a.out, "w"), indent=2)
    for o in objects:
        print(f"  {o['class']:<14} score {o['score']:.2f}  height {o.get('height_m')}  "
              f"centre {o.get('centre_m')}  protected {o['protected']}")
    print(f"[detect] {len(objects)} objects -> {a.out}")
    return 0


def grab_live(timeout):
    """One RGB frame, one depth frame and the camera intrinsics, from the robot's ROS 2 topics."""
    import numpy as np
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import CameraInfo, Image

    rclpy.init()
    node = Node("cday_stepover_grab")
    got = {}

    def img(key):
        def cb(msg):
            if key not in got:
                got[key] = msg
        return cb

    node.create_subscription(Image, CAMERA_TOPIC, img("rgb"), 1)
    node.create_subscription(Image, DEPTH_TOPIC, img("depth"), 1)
    node.create_subscription(CameraInfo, "/camera/camera_info", img("info"), 1)
    t0 = time.time()
    while time.time() - t0 < timeout and not ("rgb" in got and "depth" in got and "info" in got):
        rclpy.spin_once(node, timeout_sec=0.2)
    if not ("rgb" in got and "depth" in got and "info" in got):
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(f"detect --live: no frame in {timeout:.0f} s. Run check first.")
    m = got["rgb"]
    rgb = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)[:, : m.width * 3]
    rgb = rgb.reshape(m.height, m.width, 3)
    if m.encoding.lower() == "bgr8":
        rgb = rgb[..., ::-1]
    dm = got["depth"]
    if dm.encoding.lower() in ("16uc1", "mono16"):
        depth = np.frombuffer(bytes(dm.data), np.uint16).reshape(dm.height, dm.width).astype(np.float32) / 1000.0
    else:
        depth = np.frombuffer(bytes(dm.data), np.float32).reshape(dm.height, dm.width)
    K = got["info"].k
    node.destroy_node()
    rclpy.shutdown()
    return np.ascontiguousarray(rgb), depth, K[0], K[4], K[2], K[5]


# ---------------------------------------------------------------- decide
def cmd_decide(a):
    data = json.load(open(a.coords))
    prot = set(protected_classes())
    rows = []
    for o in data["objects"]:
        h = o.get("height_m")
        if o.get("protected") or norm(o["class"]) in prot:
            decision, why = "AVOID", "protected class"
        elif h is None:
            decision, why = "AVOID", "no height (not measured): treated as unsafe"
        elif h < STEP_OVER_MAX_M:
            decision, why = "STEP_OVER", f"height {h:.3f} m < {STEP_OVER_MAX_M} m"
        else:
            decision, why = "AVOID", f"height {h:.3f} m >= {STEP_OVER_MAX_M} m"
        o["decision"], o["reason"] = decision, why
        rows.append(o)
    json.dump(data, open(a.coords, "w"), indent=2)
    for o in rows:
        print(f"  {o['class']:<14} {o['decision']:<10} {o['reason']}")
    print(f"[decide] {len(rows)} objects written to {a.coords}")
    return 0


# ---------------------------------------------------------------- selftest
def selftest():
    """A synthetic scene: a 0.05 m object on the floor at 1.0 m, camera 0.30 m up, level."""
    import numpy as np

    fx = fy = 462.76
    cx, cy = 320.0, 240.0
    H = 0.30
    depth = np.full((480, 640), np.nan, np.float32)
    # the floor: y_cam = H along the optical axis at depth z gives v = cy + fy * H / z
    for v in range(480):
        if v > cy:
            depth[v, :] = fy * H / (v - cy)
    # an object of height 0.05 m standing at z = 1.0 m: its top is at y = H - 0.05
    z_obj = 1.0
    v_top = cy + fy * (H - 0.05) / z_obj
    v_bot = cy + fy * H / z_obj
    u0, u1 = 300, 340
    depth[int(v_top):int(v_bot), u0:u1] = z_obj
    box = box3d([u0, v_top, u1, v_bot], depth, fx, fy, cx, cy, H)
    print("selftest box:", box)
    assert box is not None and abs(box["height_m"] - 0.05) < 0.01, box
    # a 0.20 m object at the same place: its top is higher, so the height is 0.20 m
    v_top2 = cy + fy * (H - 0.20) / z_obj
    depth2 = depth.copy()
    depth2[int(v_top2):int(v_top), u0:u1] = z_obj
    box2 = box3d([u0, v_top2, u1, v_bot], depth2, fx, fy, cx, cy, H)
    print("selftest tall box:", box2)
    assert box2 is not None and abs(box2["height_m"] - 0.20) < 0.01, box2
    print("selftest OK")
    return 0


def main():
    if "--selftest" in sys.argv:
        return selftest()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("check")
    c.add_argument("--robot-ip", required=True)
    c.add_argument("--tries", type=int, default=5)
    c.set_defaults(fn=cmd_check)
    d = sub.add_parser("detect")
    d.add_argument("--live", action="store_true", help="take one frame from the robot's ROS 2 topics")
    d.add_argument("--image")
    d.add_argument("--depth")
    d.add_argument("--intrinsics", type=float, nargs=4, metavar=("FX", "FY", "CX", "CY"))
    d.add_argument("--dets", help="detections JSON instead of running YOLO (tests)")
    d.add_argument("--camera-height", type=float, required=True, help="camera height above the floor, metres")
    d.add_argument("--conf", type=float, default=0.4)
    d.add_argument("--timeout", type=float, default=20.0)
    d.add_argument("--out", default="demo_coords.json")
    d.set_defaults(fn=cmd_detect)
    e = sub.add_parser("decide")
    e.add_argument("--coords", required=True)
    e.set_defaults(fn=cmd_decide)
    a = ap.parse_args()
    return a.fn(a)


if __name__ == "__main__":
    sys.exit(main())
