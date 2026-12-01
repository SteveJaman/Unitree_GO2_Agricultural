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

The switch and the checks are scripted (`scripts/tools/pointlio_accel_ab.sh`):

| Command | Does |
|---|---|
| `pointlio_accel_ab.sh status` | which settings the next session gets |
| `pointlio_accel_ab.sh on` | run B settings: changes exactly the 4 lines below, refuses if the file is already edited |
| `pointlio_accel_ab.sh restore` | back to git's file (normal settings) |
| `pointlio_accel_ab.sh check [RUN]` | which settings a run **actually loaded** (newest run by default) |

`mapping.sh` copies `go2_nav2` to the robot at every start, and each run folder keeps the config
it loaded (`pointlio.yaml`, `input.json`), so `check` shows whether run B really ran with the
accelerometer on.

---

## 1. Run A: normal settings

1. Mark a start spot on the floor with tape. The robot faces the same way in both runs.
2. Check that the settings are normal, then start the session with recording on:

   ```bash
   cd ~/files/Unitree_GO2_Agricultural
   ./scripts/tools/pointlio_accel_ab.sh status     # must say "gyro-only" and "matches git"
   GO2_RECORD=1 ./scripts/runtime/wifi_3d_nav.sh --no-explore --no-ai
   ```

   `--no-explore --no-ai`: without them the session starts the **unattended survey** and the dog
   walks off by itself (`--ai` no longer turns anything off). Don't touch the robot until it
   prints **"3D twin READY"**.
3. In a **second terminal**, start the height monitor:

   ```bash
   cd ~/files/Unitree_GO2_Agricultural
   docker cp scripts/tools/z_drift_monitor.py go2-lidar3d:/tmp/
   docker exec -it go2-lidar3d bash -c "source /opt/ros/humble/setup.bash && python3 /tmp/z_drift_monitor.py" \
     | tee ~/zdrift_A.txt          # run B: ~/zdrift_B.txt
   ```

   It prints one line a second with `raw z`, `level z` and `base z`, and keeps them in
   `~/zdrift_A.txt`.
4. Walk the robot with the remote:
   - stand still **60 s**;
   - walk slowly **3–5 m** forward and back to the tape;
   - walk the same route **faster** once;
   - stop **on the tape**, facing the start direction, and stand still **10 s**.
5. Press **Ctrl-C** in both terminals. Note the run folder name printed at the end.
6. Check what the run used, and take the monitor's first and last line for the report:

   ```bash
   ./scripts/tools/pointlio_accel_ab.sh check      # run A: "gyro-only", "imu_acceleration_used": false
   head -1 ~/zdrift_A.txt; tail -1 ~/zdrift_A.txt
   ```

## 2. Switch on the accelerometer

```bash
cd ~/files/Unitree_GO2_Agricultural
./scripts/tools/pointlio_accel_ab.sh on
```

It keeps a copy (`pointlio_go2.yaml.gyro-only`), changes **only** these four lines in
`go2-nav2-wifi/go2_nav2/config/pointlio_go2.yaml` and prints them:

| Line | Change from | Change to |
|---|---|---|
| `use_acceleration:` | `false` | `true` |
| `gravity_align:` | `false` | `true` |
| `gravity:` | `[0.0, 0.0, 0.0]` | `[0.0, 0.0, -9.81]` |
| `gravity_init:` | `[0.0, 0.0, 0.0]` | `[0.0, 0.0, -9.81]` |

Nothing else changes. Doing it by hand instead: edit just those four lines (line 41 and lines
62–64).

## 3. Run B: accelerometer on

Repeat **all of step 1** exactly the same way (same start spot, same walk), with three
differences: `status` must now say **"accel"**, the monitor writes `~/zdrift_B.txt`, and `check`
must say **"accel"** and `"imu_acceleration_used": true`. If `check` says gyro-only, run B didn't
test anything: write that down and stop.

During run B:

- Keep the robot **completely still for the first 10 s** after starting; it measures which way is
  down then.
- If the map in RViz or the web page suddenly tilts, spins or flies away, **stop the robot with
  the remote** and press Ctrl-C. Write down what happened; that's a result too.

## 4. Put the original settings back (important)

```bash
cd ~/files/Unitree_GO2_Agricultural
./scripts/tools/pointlio_accel_ab.sh restore
```

It should print **"Restored: gyro-only, file matches git."** It also removes the
`.gyro-only` copy. If you skip this step, every later session runs with the test settings.

---

## Report (copy, fill in, send back)

```text
Date / time:
Floor / room:

RUN A (normal)
  run folder:
  check said (gyro-only / accel):
  monitor FIRST line:
  monitor LAST line:
  robot ended on the tape? (yes / no, about __ cm off)
  anything odd (map tilt, jumps, robot sinking in RViz):

RUN B (accelerometer on)
  run folder:
  check said (gyro-only / accel):
  monitor FIRST line:
  monitor LAST line:
  robot ended on the tape? (yes / no, about __ cm off)
  did the map tilt / spin / jump? (no / yes: when?)
  anything odd:

Settings restored ("Restored: gyro-only, file matches git")? yes / no
Monitor logs ~/zdrift_A.txt and ~/zdrift_B.txt: attached? yes / no
Screenshot of RViz or the web map at the end of each run: attached? yes / no
```

**What to look for:** in run A, `raw z` usually drifts by several cm or more. In run B, ideally
`raw z` stays within about 2 cm of where it started. `level z` should stay flat in both runs.

Message the author before changing anything else.
