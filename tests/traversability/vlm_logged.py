#!/usr/bin/env python3
"""vlm_heuristic_node with every VLM call logged, or with an oracle in place of the VLM.

  vlm_logged.py [--oracle WORLD_JSON] --ros-args ...   (same parameters as vlm_heuristic_node.py)

Runs scripts/nodes/vlm_heuristic_node.py unchanged except for its worker, the one
method that answers a crop. Everything else (track scheduling, which crop is sent,
the fusion with LiDAR height, the two-signal rule, the published labels and the
semantic costmap obstacles) is the node's own code.

VLM (default): the same request as semantic_labeler.ask_ollama, and for every call
it writes, under $VLM_LOG_DIR (default /tmp/trav_out/vlm):
  calls.jsonl   one line per call: time, track id and position, detector class and score,
                the exact prompt, the model's raw reply, the parsed label, latency, error
  crops/NNNN.png  the image the model saw (after the node's upscale)

Oracle (--oracle): the answer is the true label of the nearest object in the world's
truth JSON (band: step_over -> STEP_OVER, caution -> CAUTION, blocked -> AVOID;
UNKNOWN if no object's footprint is within MATCH_M), returned after ORACLE_LATENCY_S
(default 2.1 s, the VLM's median latency in the phase-4 trials) so the oracle differs
from the VLM in accuracy only. It still needs a detection and a crop, like the VLM, so
the detector gates both the same way. The calls are logged the same way.
"""
import base64
import json
import math
import os
import sys
import time
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
for p in (HERE, os.path.join(HERE, "..", "..", "scripts", "nodes"), "/tmp/trav"):
    if os.path.isdir(p):
        sys.path.insert(0, p)

import rclpy  # noqa: E402
import semantic_labeler as sl  # noqa: E402
import vlm_heuristic_node as vhn  # noqa: E402

MATCH_M = 0.35
BAND_LABEL = {"step_over": "STEP_OVER", "caution": "CAUTION", "blocked": "AVOID"}


def footprint_distance(x, y, o):
    c, s = math.cos(o["yaw"]), math.sin(o["yaw"])
    dx, dy = x - o["x"], y - o["y"]
    ex = max(0.0, abs(c * dx + s * dy) - o["sx"] / 2)
    ey = max(0.0, abs(-s * dx + c * dy) - o["sy"] / 2)
    return math.hypot(ex, ey)


def true_label(o, step_max=0.12, lethal_min=0.22):
    band = o.get("band") or ("step_over" if o["height"] <= step_max else
                             "caution" if o["height"] < lethal_min else "blocked")
    return BAND_LABEL[band]


def ask_raw(url, model, rgb, prompt, timeout_s):
    """semantic_labeler.ask_ollama's request, returning the raw reply text too."""
    png = sl.png_bytes(sl.upscale(rgb))
    body = {"model": model, "stream": False, "keep_alive": "30m", "options": {"temperature": 0},
            "messages": [{"role": "user", "content": prompt, "images": [base64.b64encode(png).decode()]}]}
    if sl.PROMPT_ID != "verify_oneword":
        body["format"] = "json"
    req = urllib.request.Request(url.rstrip("/") + "/api/chat", data=json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json"})
    t0 = time.time()
    with urllib.request.urlopen(req, timeout=timeout_s) as r:
        text = json.loads(r.read())["message"]["content"]
    return text, time.time() - t0, png


class LoggedNode(vhn.VlmHeuristicNode):
    def __init__(self, oracle_objects=None):
        self.oracle = oracle_objects
        self.log_dir = os.environ.get("VLM_LOG_DIR", "/tmp/trav_out/vlm")
        os.makedirs(os.path.join(self.log_dir, "crops"), exist_ok=True)
        self.log = open(os.path.join(self.log_dir, "calls.jsonl"), "a", buffering=1)
        self.n_call = 0
        self.oracle_latency = float(os.environ.get("ORACLE_LATENCY_S", "2.1"))
        super().__init__()
        self.get_logger().info(f"vlm_logged: {'ORACLE (true labels)' if self.oracle is not None else 'VLM'}, "
                               f"calls logged to {self.log_dir}")

    def answer(self, tid, cls, score, crop, track):
        """(label, conf, reason, latency, prompt, raw, png) for one crop."""
        if self.oracle is not None:
            x, y = track.get("x"), track.get("y")
            best = min(self.oracle, key=lambda o: footprint_distance(x, y, o)) if x is not None else None
            time.sleep(self.oracle_latency)
            if best is None or footprint_distance(x, y, best) > MATCH_M:
                return "UNKNOWN", 0.0, "oracle: no true object here", self.oracle_latency, None, None, sl.png_bytes(crop)
            label = true_label(best, self.step, self.lethal)
            return label, 1.0, f"oracle: {best['name']}", self.oracle_latency, None, label, sl.png_bytes(crop)
        prompt = sl.PROMPTS[sl.PROMPT_ID].format(cls=cls, score=float(score))
        raw, lat, png = ask_raw(self.url, self.model, crop, prompt, self.timeout_s)
        label, conf, reason = sl.parse_answer(raw)
        return label, conf, reason, lat, prompt, raw, png

    def worker(self):
        while True:
            tid, cls, score, crop = self.jobs.get()
            with self.lock:
                track = dict(self.tracks.get(tid, {}))
            ans = {"t": time.time(), "error": None}
            rec = {"t": ans["t"], "call": self.n_call, "track_id": tid, "class": cls, "score": round(float(score), 3),
                   "x": track.get("x"), "y": track.get("y"), "height": track.get("height"),
                   "model": "oracle" if self.oracle is not None else self.model, "prompt_id": sl.PROMPT_ID}
            try:
                label, conf, reason, lat, prompt, raw, png = self.answer(tid, cls, score, crop, track)
                ans.update(label=label, conf=conf, reason=reason, latency_s=round(lat, 2))
                rec.update(prompt=prompt, raw=raw, label=label, conf=conf, reason=reason, latency_s=round(lat, 2))
                self.get_logger().info(f"track {tid} {cls}: {label} {conf:.2f} ({reason}) {lat:.2f}s")
            except Exception as ex:  # noqa: BLE001 - timeout/connection: fallback, logged
                self.n_failed += 1
                png = sl.png_bytes(crop)
                ans.update(label="UNKNOWN", conf=0.0, reason="", latency_s=None, error=str(ex))
                rec.update(label="UNKNOWN", error=str(ex))
                self.get_logger().warn(f"track {tid} {cls}: VLM failed ({ex}); fallback={self.fallback}",
                                       throttle_duration_sec=5.0)
            crop_name = f"{self.n_call:04d}.png"
            with open(os.path.join(self.log_dir, "crops", crop_name), "wb") as f:
                f.write(png)
            rec["crop"] = "crops/" + crop_name
            self.log.write(json.dumps(rec) + "\n")
            self.n_call += 1
            self.n_asked += 1
            with self.lock:
                if tid in self.tracks:
                    self.answers[tid] = ans
            self.busy = False


def main():
    argv = sys.argv[1:]
    oracle = None
    if "--oracle" in argv:
        i = argv.index("--oracle")
        oracle = json.load(open(argv[i + 1]))["objects"]
        argv = argv[:i] + argv[i + 2:]
    rclpy.init(args=[sys.argv[0]] + argv)
    node = LoggedNode(oracle)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
