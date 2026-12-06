# HW5: coverage demo, how to run

Branch `HW5`.
One run covers the 3 m × 3 m arena like a roomba: 22 boustrophedon lanes along x, then up to
2 rounds of patching the holes left in the coverage map. Behaviors (subsumption, top wins):
Stop > Fence > Localize > Sweep > Patch, with stop-look-correct and the known-map EKF (12 tags).
It stops when the estimated coverage reaches 98 % (`target`), at 25 min, or when patching is done.

| File | What |
|---|---|
| `robot_control/config/hw5/world.yaml` | arena, robot size, `tag_offset`, **start**, 12 tag poses |
| `robot_control/config/hw5/nav.yaml` | levels, look, control (`drive_gain`), EKF noise, `cover:` and `behaviors:` |
| `robot_control/config/hw5/apriltag.yaml` | apriltag node (ids 0–11, size 0.156) |
| `robot_control/launch/hw5_launch.py` | perception + `motor_control` + `hw5_cover` |
| `HW5/logs/run_<time>/` | logs per run |
| `HW5/plot_cover.py` | lane plan figure, and run figures + `report.md` (Mac) |
| `HW5/animate_cover.py` | replay video of a run from its logs (Mac) |
| `HW5/sim_cover.py` | Monte Carlo, 30 simulated runs (Mac, extra credit) |

## 0. Deploy (E1)

Robot:
```bash
cd ~/ros2_ws/src/CSE276A && git fetch && git checkout HW5 && git pull
cd ~/ros2_ws && colcon build --packages-select robot_control
source ~/ros2_ws/install/setup.bash        # in every new terminal
```

Rebuild after every pull, and after editing `apriltag.yaml` or launch files.
`world.yaml`, `nav.yaml`, calibration and logs are read from / written to the source folder
(no rebuild). Calibration: `study_wood2_hw2_ext` (same as HW2–HW4, not measured again).

Before every launch:
```bash
pgrep -af robot_vision_camera_node         # if a PID shows: kill -9 <pid>
```

## 1. Field setup (E2)

Arena 3 m × 3 m, origin = bottom-left corner, x along the bottom edge, y along the left edge.
Tape the four edges on the floor. No obstacles.
Tags stand **0.15 m outside** the edges, 3 per edge at 0.5 / 1.5 / 2.5 m, numbered
counterclockwise from the bottom edge. Tag centers at camera height (~12.5 cm), faces pointing
into the arena.

| tag | (x, y) m | faces | | tag | (x, y) m | faces |
|---|---|---|---|---|---|---|
| 0 | (0.5, −0.15) | +y | | 6 | (2.5, 3.15) | −y |
| 1 | (1.5, −0.15) | +y | | 7 | (1.5, 3.15) | −y |
| 2 | (2.5, −0.15) | +y | | 8 | (0.5, 3.15) | −y |
| 3 | (3.15, 0.5) | −x | | 9 | (−0.15, 2.5) | +x |
| 4 | (3.15, 1.5) | −x | | 10 | (−0.15, 1.5) | +x |
| 5 | (3.15, 2.5) | −x | | 11 | (−0.15, 0.5) | +x |

Start S: robot center (base_link) at (0.097, 0.084), facing +x, so the body sits in the
bottom-left corner with its edges on the arena edges. Mark S with tape (center + heading line).

Measure everything from the same corner and write it into `world.yaml`:
- `landmarks:` every tag (`x, y, yaw_deg`, yaw = direction the face points)
- `robot: extra:` anything that sticks out past 194 × 168 mm (camera mount: 0)
- `start:` the measured S (`x, y, theta_deg`), **before every run**

Draw a top-view sketch of the setup with the measured numbers (report item 1).

Check the file on the Mac:
```bash
cd robot_control
/opt/anaconda3/bin/python -c "
import yaml
from robot_control.world import load_world
from robot_control.coverage import check_geom, geom_from, lane_positions
w = load_world('config/hw5/world.yaml')
g = geom_from(w, yaml.safe_load(open('config/hw5/nav.yaml'))['cover'])
check_geom(g)
v = lane_positions(g)
print(f'{len(v)} lanes, spacing {v[1] - v[0]:.4f} m, start {w.start}')
print('margins', {k: round(m, 3) for k, m in g.margins().items()})"
cd ..
```
Expected with the defaults: 22 lanes, spacing 0.1349 m, margins straight 0.15, lane_end 0.15,
corner_spin 0.106, worst 0.052 (body clearance to the tag line before localization error).

## 2. Plan figure (Mac, no robot)

```bash
/opt/anaconda3/bin/python HW5/plot_cover.py
```
Output: `HW5/figures/plan.png` (arena, tags, fence, lanes, waypoints, start).
Re-run after changing `world.yaml` or `cover:`.

## 3. Perception check (E3, no motion)

T1:
```bash
ros2 launch robot_control hw2_perception_launch.py \
  apriltag_config:=$HOME/ros2_ws/install/robot_control/share/robot_control/config/hw5/apriltag.yaml
```

T2:
```bash
ros2 topic hz /detections
ros2 run tf2_ros tf2_echo base_link tag_3
```
From S facing +x expect tags 2 (2.4 m) and 3 (3.1 m), maybe 4 (3.4 m).

**Long range:** HW5 accepts tags up to 3.5 m (`look: max_dist`, was 3.0). Put the robot about
3.3 m from one tag and watch `tf2_echo` for ~10 s. If the distance jumps by more than a few cm
or the tag drops out often, set `max_dist: 3.0` in `nav.yaml`.

Stop T1 before step 4.

## 4. Dry run (E3, never moves)

Robot on S.
```bash
ros2 launch robot_control hw5_launch.py dry_run:=true
```
Expect:
- the startup lines: calibration, world, nav config, start, `max_lanes: all  drive_gain: 1.08`
- `=== 22 lanes along x, ... m, ... waypoints; margins ...`
- 3 lines `estimate (x, y, θ) sigma (...), tags [...] -> sweep: drive ... pass 0 (#0)`, with
  the estimate within a few cm / a few deg of `start`

If the estimate is far off: check `tag_z_sign` (`tag_z_sign:=-1`), then the tag poses in
`world.yaml`.

Foxglove: `ws://<robot-ip>:8765`, 3D panel, fixed frame `world`, topic `/hw5/pose`,
image `/camera/image_raw/compressed`. (The lane plan is not published. Use `plan.png`.)

## 5. Short test (E4)

Three lanes only (no patching), about 3 min:
```bash
ros2 launch robot_control hw5_launch.py max_lanes:=3
```
Watch:
- lane changes at both ends: spin, short drive, spin, and the body stays inside the tape
- how close the body gets to the tags (should never touch)
- `localize` lines: only after long drives or when few tags are seen, not after every step
- `fence` lines: a drive that would leave the fence is shortened (`drive 0.800 -> 0.512`)
- `settle_s` 0.5 (was 1.0): if looks often reject tags as `unstable`, or the estimate jumps
  after spins, the robot is still moving when the look starts. Go back with `settle_s:=1.0`.
  Count them on the Mac: `grep -c unstable HW5/logs/run_<time>/console.txt` (first run: 1)

**Check `drive_gain` (1.08).** The robot drives about 8 % farther than commanded on this floor,
so a planned 0.8 m drive is sent as 0.741 m. Two ways to check it:
1. Tape: on the first lane, mark the robot center before and after the first drive.
   The real distance should be close to the planned 0.8 m.
2. Logs (Mac, after step 8): driven / planned for every drive ≥ 0.3 m that ended with a look
   that saw tags:
   ```bash
   /opt/anaconda3/bin/python -c "
   import csv, math, sys
   import numpy as np
   rows = list(csv.DictReader(open(sys.argv[1] + '/behaviors.csv')))
   r = [math.dist((float(a['x']), float(a['y'])), (float(b['x']), float(b['y']))) / float(a['value'])
        for a, b in zip(rows, rows[1:])
        if a['move'] == 'drive' and float(a['value']) >= 0.3 and b['tags']]
   print(len(r), 'drives, driven / planned median', round(float(np.median(r)), 3))" \
     HW5/logs/run_<time>
   ```
   About 1.0 means the gain is right (simulation: 0.999). The EKF blends the prediction with
   the tags, so this number is pulled toward 1. Trust the tape when the two disagree.

If the real distance is off, set `control: drive_gain` in `nav.yaml` to
1.08 × (real / planned) and repeat the short test.

## 6. Full run (E5)

Charge the battery first. A full run takes about 17 min. The first run (11-30) took 21 min
with `settle_s` 1.0 and `drive_gain` 1.2. Robot time ≈ simulated time + 0.7 s per step
(`settle_s` plus slower looks).
```bash
ros2 launch robot_control hw5_launch.py
```
It prints the plan, counts down 3 s, sweeps the lanes, then patches. Everything shuts down
at the end. Ctrl-C stops the motors.

Launch arguments (defaults):

| argument | default |
|---|---|
| `dry_run` | `false` |
| `max_lanes` | `0` (0 = all lanes + patching, k > 0 = only k lanes, no patching) |
| `floor` | `study_wood2_hw2_ext` |
| `tag_z_sign` | `1` |
| `settle_s` | `0.5` (wait after each motion before the look, was 1.0) |

Separate terminals instead (restart only the runner):
```bash
# T1
ros2 launch robot_control hw2_perception_launch.py \
  apriltag_config:=$HOME/ros2_ws/install/robot_control/share/robot_control/config/hw5/apriltag.yaml
# T2
ros2 run robot_control motor_control
# T3
ros2 run robot_control hw5_cover --ros-args -p max_lanes:=3
```

What the output means:

| line | meaning |
|---|---|
| `=== 22 lanes along x, ...; margins ...` | the lane plan |
| `look: 18 frames, latency 0.21 s, extended x1, tags [3@1.07m], rejected {...}` | one look: frames received, median detection latency, window extended by `extend_s` (tags short of frames), tags used, tags rejected and why |
| `[k] sweep: drive 0.800 pass 3 (#41) \| est ... cov 23.4 % tags [...]` | step k: winning behavior, its move, the goal (`pass` = along the lane, `end` = lane end, then turn to the next lane), estimate, coverage, tags used |
| `[k] patch: ...` | driving a patch segment over a hole (after the lanes) |
| `[k] localize: spin ... search tag 7` | σ too large or no tags for 3 looks: turn toward a tag and look |
| `[k] fence: sweep: drive 0.800 -> 0.512` | the drive (counted 25 % long, ±6° heading) would leave the fence: shortened |
| `[k] fence: ... -> recover` / `outside fence at (x, y)` | estimate outside the fence: drive back inside |
| `=== target after ... steps, ... s, ... m: coverage 98.1 % (overlap ...)` | summary (also in `summary.yaml`) |
| `HALT: ...` | stopped for safety (e.g. two looks rejected by the gate: check perception / `world.yaml`) |

Stop reasons: `target` (estimated coverage ≥ `target`), `time` (25 min), `no holes` or
`patch rounds used` (patching done), `lanes done` (`max_lanes` run), `max_steps`, `halt`.

Tunables in `nav.yaml`:

| key | default | what |
|---|---|---|
| `control: drive_gain` | `1.08` | real / commanded drive distance (step 5) |
| `cover: target` / `stop_at_target` | `0.98` / `true` | stop at this **estimated** coverage (sim: true ≥ 95 % in 30/30 runs) |
| `cover: time_limit_s` | `1500` | 25 min |
| `cover: lane_spacing_max` | `0.14` m | lane spacing ≤ this (body width 0.168) |
| `cover: wp_spacing` | `0.8` m | waypoint spacing along a lane |
| `cover: fence` | `0.03` m | robot center stays in [f, 3 − f]² |
| `cover: patch_rounds` / `min_hole_area` | `2` / `0.01` m² | patching |
| `cover: exec: lane_pos` / `lane_ang_deg` | `0.05` m / `8` | tolerance at lane ends |
| `cover: exec: pass_ang_deg` | `15` | heading tolerance along a lane |
| `cover: exec: guard_overshoot` / `guard_angle_deg` | `0.25` / `6` | fence check margin |
| `behaviors: localize` | enter 0.08 m / 8°, exit 0.05 m / 5° | when Localize starts / stops |
| `look: max_dist` | `3.5` m | farthest tag used (step 3) |
| `look: extend_s` / `max_extends` / `want_tags` | `0.5` s / `1` / `2` | wait longer when fewer than `want_tags` tags were accepted and frames are missing |

The terminal output of `hw5_cover` is also saved to `HW5/logs/run_<time>/console.txt`.

## 7. Demo run with video (E6)

1. Charge the battery. Robot on S. Measure it and write `start:` in `world.yaml`.
2. Phone above the arena (top view, all four edges in the frame). Start the video, then:
   ```bash
   ros2 launch robot_control hw5_launch.py
   ```
3. Keep recording until `===` summary and the shutdown.

The log replay video (coverage map growing step by step) comes from the logs in step 8.

## 8. Copy logs to the Mac, figures and video (E7)

```bash
rsync -av ubuntu@<robot-ip>:~/ros2_ws/src/CSE276A/HW5/logs/ HW5/logs/
```

Per run: `config.yaml` (world + nav used), `plan.yaml` (lanes, waypoints, patch rounds),
`trajectory.csv`, `steps.csv`, `observations.csv`, `behaviors.csv` (every step: behavior,
move, estimate, coverage), `coverage.csv` (after every drive), `coverage.npz` (coverage map),
`summary.yaml`, `console.txt`.

Run figures:
```bash
/opt/anaconda3/bin/python HW5/plot_cover.py --run HW5/logs/run_<time>
```
Outputs in `run_<time>/figures/`: `trajectory.png` (estimated path by behavior),
`heatmap.png` (times each cell was swept), `coverage.png` (coverage over time),
`behaviors.png` (time per behavior), `report.md` (table for the report).

Replay video:
```bash
/opt/anaconda3/bin/python HW5/animate_cover.py HW5/logs/run_<time> --every 2 --fps 8
```
Output: `run_<time>/figures/replay.gif` (MP4 if ffmpeg is installed).
`--every k` keeps one frame per k steps (smaller file).

Then commit the logs and figures (the agent does not commit).

## 9. Simulation (optional, Mac)

Closed loop with HW3-size motion errors (drives +20 %, veer 5°/m, spins −14 %):
```bash
cd robot_control && /opt/anaconda3/bin/python -m pytest -q test/test_hw5_sim.py && cd ..
/opt/anaconda3/bin/python HW5/sim_cover.py                # 30 seeds, ~a few min
```
`sim_cover.py` writes `HW5/figures/montecarlo/`: `montecarlo.md` (coverage, time, safety,
lateral error, theorems 1–4 vs simulation), `montecarlo.csv`, `mc_coverage.png`,
`mc_safety.png`, `mc_lateral.png`.
