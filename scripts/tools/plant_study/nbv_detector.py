#!/usr/bin/env python3
"""
nbv_detector.py: YOLO for semantic_nbv_node.py, on the host (go2-sim has no ultralytics).

  python3 scripts/tools/plant_study/nbv_detector.py --model ~/.cache/go2-yolo/lettuce_yolo11s.pt

With --container go2-sim (as run_semantic_nbv.sh runs it): polls the container's /tmp/nbv_io for
<tag>.jpg files without a <tag>.json, copies each out (docker cp; the container's mounts are
read-only), runs the detector and copies the reply in. Without --container it watches --io on the
host. For every frame it runs the detector (conf >= 0.25) and writes
{"boxes": [{"xyxy": [x0, y0, x1, y1], "cls": name, "conf": c}, ...], "ms": inference time}.
Stops on SIGINT/SIGTERM or when --stop-file appears.
"""
import argparse
import glob
import json
import os
import signal
import subprocess
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))


def pull(a):
    """Copy the container's unanswered frames to --io; their local paths."""
    r = subprocess.run(["docker", "exec", a.container, "sh", "-c",
                        f'cd {a.cio} 2>/dev/null && for f in *.jpg; do [ -f "$f" ] && [ ! -f "${{f%.jpg}}.json" ] '
                        f'&& echo "$f"; done'], capture_output=True, text=True)
    out = []
    for f in r.stdout.split():
        local = os.path.join(a.io, f)
        if os.path.exists(local[:-4] + ".json"):
            continue
        if subprocess.run(["docker", "cp", f"{a.container}:{a.cio}/{f}", local], capture_output=True).returncode == 0:
            out.append(local)
    return out


def push(a, local_json):
    name = os.path.basename(local_json)
    subprocess.run(["docker", "cp", local_json, f"{a.container}:{a.cio}/{name}.part"], capture_output=True)
    subprocess.run(["docker", "exec", a.container, "mv", f"{a.cio}/{name}.part", f"{a.cio}/{name}"],
                   capture_output=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model", required=True)
    ap.add_argument("--io", default=os.path.join(REPO, "log", "nbv_io"))
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--stop-file", default="")
    ap.add_argument("--container", default="", help="poll this container's --cio instead of --io")
    ap.add_argument("--cio", default="/tmp/nbv_io")
    a = ap.parse_args()
    from ultralytics import YOLO

    os.makedirs(a.io, exist_ok=True)
    os.chmod(a.io, 0o777)  # the container writes as root, this process as the user
    model = YOLO(os.path.expanduser(a.model))
    running = [True]
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: running.__setitem__(0, False))
    print(f"[detector] {a.model} watching {a.io}", flush=True)
    n = 0
    while running[0] and not (a.stop_file and os.path.exists(a.stop_file)):
        if a.container:
            todo = pull(a)
        else:
            todo = [p for p in sorted(glob.glob(os.path.join(a.io, "*.jpg"))) if not os.path.exists(p[:-4] + ".json")]
        for p in todo:
            t0 = time.monotonic()
            try:
                r = model(p, conf=a.conf, verbose=False)[0]
            except Exception as e:  # a half-written file: try again next round
                print(f"[detector] {os.path.basename(p)}: {e}", flush=True)
                continue
            boxes = [{"xyxy": b, "cls": r.names[int(c)], "conf": float(s)}
                     for b, c, s in zip(r.boxes.xyxy.tolist(), r.boxes.cls.tolist(), r.boxes.conf.tolist())]
            tmp = p[:-4] + ".json.part"
            with open(tmp, "w") as f:
                json.dump({"boxes": boxes, "ms": round((time.monotonic() - t0) * 1000, 1)}, f)
            os.replace(tmp, p[:-4] + ".json")
            if a.container:
                push(a, p[:-4] + ".json")
            n += 1
        time.sleep(0.05 if not a.container else 0.2)
    print(f"[detector] stopped after {n} frames", flush=True)


if __name__ == "__main__":
    main()
