import re, math
OBJ = [("cable", -2.0, 0.0, 0, .175, .175, "cross"), ("mat", -1.0, 0.0, 0, .8, 1.0, "cross"),
       ("book", -0.2, -1.3, 80, .141, .21, "cross"), ("power_strip", 1.6, -1.1, 90, .30, .055, "cross"),
       ("laptop", 0.8, -0.5, 0, .33, .446, "avoid"), ("keyboard", 0.6, 0.4, 90, .442, .124, "avoid"),
       ("toolbox", 0.2, 0.9, 20, .204, .087, "avoid")]
OK = {"cable": ["cable", "rope", "cord", "wire", "coil"], "mat": ["mat", "rug", "carpet"],
      "book": ["book", "notebook"], "power_strip": ["power strip", "power bar", "surge", "extension"],
      "laptop": ["laptop", "computer"], "keyboard": ["keyboard"], "toolbox": ["toolbox", "tool box"]}
def dist(x, y, o):
    n, ox, oy, yaw, sx, sy, _ = o
    a = math.radians(yaw); dx, dy = x - ox, y - oy
    u = dx * math.cos(a) + dy * math.sin(a); v = -dx * math.sin(a) + dy * math.cos(a)
    return math.hypot(max(abs(u) - sx / 2, 0), max(abs(v) - sy / 2, 0))
pat = re.compile(r"track (\d+) \(([\d.]+) cm at (-?[\d.]+),(-?[\d.]+)\): (\w+) fragile=(\w+) name='(.*?)'")
tot = dict(n=0, m=0, nm=0, vr=0, unsafe=0, av=0)
for run in ("F2", "F3", "F4"):
    rows = [pat.findall(l) for l in open(f"/home/ysalimi/node_{run}.log") if "name=" in l]
    rows = [r[0] for r in rows if r]
    m = nm = vr = unsafe = av = 0
    print(f"===== {run}: {len(rows)} answers")
    for t, h, x, y, lab, fr, name in rows:
        o = min(OBJ, key=lambda o: dist(float(x), float(y), o))
        if lab == "avoid" or fr == "True": av += 1
        if dist(float(x), float(y), o) > 0.3: continue
        m += 1
        right = any(k in name.lower() for k in OK[o[0]])
        good = (lab == "step_over") if o[6] == "cross" else (lab == "avoid")
        nm += right; vr += good; unsafe += (o[6] == "avoid" and lab == "step_over")
        print(f"  {o[0]:12s} said '{name}' -> {lab}  name {'OK' if right else 'wrong'}, verdict {'OK' if good else 'wrong'}")
    print(f"  matched {m}/{len(rows)}; names right {nm}/{m}; verdicts right {vr}/{m}; step_over on avoid objects {unsafe}; avoid or fragile answers {av}")
    for k, v in zip(("n", "m", "nm", "vr", "unsafe", "av"), (len(rows), m, nm, vr, unsafe, av)): tot[k] += v
print("ALL RUNS", tot)
