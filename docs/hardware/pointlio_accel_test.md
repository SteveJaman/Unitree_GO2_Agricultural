# Point-LIO accelerometer test on the Go2 (about 30 min)

[← README](../../README.md) · [Docs index](../README.md) · [Height drift](z_drift.md) ·
[Verification checklist](../verification_checklist.md)

**Goal:** check whether turning on Point-LIO's accelerometer and gravity stops the robot's height
drifting while it walks. We run the same walk twice, first with the normal settings (A) and then
with the accelerometer on (B), and compare. Background on the drift and the levelling fix:
[z_drift.md](z_drift.md).

**You need:** the Go2 charged, the remote, about 5 m of clear flat floor, and the lab workstation
(NCSL-X).

**Status:** not run yet. It needs the real robot.

---

## 1. Run A: normal settings

1. Mark a start spot on the floor with tape. The robot faces the same way in both runs.
2. Start the session with recording on:

   ```bash
   cd ~/files/Unitree_GO2_Agricultural
   GO2_RECORD=1 ./scripts/runtime/wifi_3d_nav.sh --ai
   ```

   Don't touch the robot until it prints **"3D twin READY"**.
3. In a **second terminal**, start the height monitor:

   ```bash
   cd ~/files/Unitree_GO2_Agricultural
   docker cp scripts/tools/z_drift_monitor.py go2-lidar3d:/tmp/
   docker exec -it go2-lidar3d bash -c "source /opt/ros/humble/setup.bash && python3 /tmp/z_drift_monitor.py"
   ```

   It prints one line a second with `raw z`, `level z` and `base z`.
4. Walk the robot with the remote:
   - stand still **60 s**;
   - walk slowly **3–5 m** forward and back to the tape;
   - walk the same route **faster** once;
   - stop **on the tape**, facing the start direction, and stand still **10 s**.
5. Before stopping, copy the monitor's **first line** and **last line** into the report.
6. Press **Ctrl-C** in both terminals. Note the run folder name printed at the end.

## 2. Switch on the accelerometer

```bash
cd ~/files/go2-nav2-wifi/go2_nav2/config
cp pointlio_go2.yaml pointlio_go2.yaml.gyro-only
```

Open `pointlio_go2.yaml` and change **only** these four lines (line 41 and lines 62–64):

| Line | Change from | Change to |
|---|---|---|
| `use_acceleration:` | `false` | `true` |
| `gravity_align:` | `false` | `true` |
| `gravity:` | `[0.0, 0.0, 0.0]` | `[0.0, 0.0, -9.81]` |
| `gravity_init:` | `[0.0, 0.0, 0.0]` | `[0.0, 0.0, -9.81]` |

Leave everything else as it is.

## 3. Run B: accelerometer on

Repeat **all of step 1** exactly the same way: same start spot, same walk.

During run B:

- Keep the robot **completely still for the first 10 s** after starting; it measures which way is
  down then.
- If the map in RViz or the web page suddenly tilts, spins or flies away, **stop the robot with
  the remote** and press Ctrl-C. Write down what happened; that's a result too.

## 4. Put the original settings back (important)

```bash
cd ~/files/go2-nav2-wifi
git checkout -- go2_nav2/config/pointlio_go2.yaml
git status -s go2_nav2/config/pointlio_go2.yaml
```

The `git status` line should print **nothing**. That means the file is back to normal. If you skip
this step, every later session runs with the test settings.

(`pointlio_go2.yaml.gyro-only`, from step 2, is an untracked copy of the normal settings; delete
it once the file is restored.)

---

## Report (copy, fill in, send back)

```text
Date / time:
Floor / room:

RUN A (normal)
  run folder:
  monitor FIRST line:
  monitor LAST line:
  robot ended on the tape? (yes / no, about __ cm off)
  anything odd (map tilt, jumps, robot sinking in RViz):

RUN B (accelerometer on)
  run folder:
  monitor FIRST line:
  monitor LAST line:
  robot ended on the tape? (yes / no, about __ cm off)
  did the map tilt / spin / jump? (no / yes: when?)
  anything odd:

Settings restored (git status printed nothing)? yes / no
Screenshot of RViz or the web map at the end of each run: attached? yes / no
```

**What to look for:** in run A, `raw z` usually drifts by several cm or more. In run B, ideally
`raw z` stays within about 2 cm of where it started. `level z` should stay flat in both runs.

Message the author before changing anything else.
