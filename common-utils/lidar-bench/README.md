# LiDAR bench: constants from a bare C1, the Nano and a field

Two programs measure the LiDAR constants, first on a bare sensor and then with it mounted on the robot:

- **`lidar_record`** runs on the Nano with the sensor plugged in. It saves every sweep, the driver's health counters and a note of the setup (taped distance, pose…) to a run folder.
- **`lidar_bench`** runs on the desktop, or on the Nano for timing. It reads run folders and prints the constants with their current values in `lidarConstants.hpp`.

They use the LiDAR branch's own code: `LidarDriver`, `StaticLayer`, `Icp`, the field map, and the same voxel and covariance math as `LidarPipeline`. That makes the numbers match what the robot code will do.

Clear the field of game objects first if you can. Only the walls and fixed elements in the field map should be there.

## What you get, and what still needs the robot

| Test | Constants |
|---|---|
| `lidar_record --info`, `which` (on the robot) | which C1 is which: its port and its serial for `--expected-serial` |
| 1. `health` | `LIDAR_SWEEP_US`, `LIDAR_STALE_SWEEPS`, `LIDAR_MAX_SCAN_SAMPLES`, `LIDAR_SYNC_RESYNC_US` check, `LidarConfig::minPoints`, `timeoutUs`, `startupGraceUs` |
| 2. `range` | `SIM_LIDAR_RANGE_NOISE_IN`, `LIDAR_R_MIN_IN`, `LIDAR_R_MAX`, checks on `LIDAR_VOXEL_IN` and `LIDAR_TAU_MIN`, and whether the walls return at all |
| 3. `bearing` | the C1's bearing zero, its part of `LIDAR_0_PSI_RAD` / `LIDAR_1_PSI_RAD`, and bearing direction |
| 4. `icp` | `LIDAR_COV_FLOOR_XY_IN`, `LIDAR_COV_FLOOR_RAD`, the ICP covariance scale, `LIDAR_GATE_MIN_STATIC`, `LIDAR_DEGENERATE_EIGEN_RATIO`, venue wall offsets |
| 5. `converge` | `LIDAR_GATE_MAX_CORRECTION_IN` / `_RAD`, `LIDAR_RELOC_STEP_IN` / `_RAD`, `LIDAR_TAU_0` |
| 6. `timing` (on the Nano) | `LIDAR_RELOC_ENABLED`, `LIDAR_ICP_MAX_ITERS`, frame time against the sweep |
| 7. `voxel` | a first pick of `LIDAR_VOXEL_IN`, `LIDAR_VOXEL_ALPHA`, `LIDAR_VOXEL_BETA` (redo on motion logs) |
| 8. `mount` (on the robot) | `LIDAR_n_X_IN`, `LIDAR_n_Y_IN`, `LIDAR_n_PSI_RAD` from runs taped at robot poses |
| `spin` (on the robot, with an EKF log) | the same three from a step-turn spin, no tape |
| 9. `cross` (on the robot) | checks both sensors put the robot in the same place, a steady gap means a mount is off |
| 10. `height` | checks `LIDAR_n_HEIGHT_IN` and that the C1 is level: which map slice the scans land closest to the tape on |
| 11. `mask` (on the robot) | `blockedBearings` per sensor, a check on `LIDAR_FOOTPRINT_*`, `LIDAR_R_MIN_IN` |
| 12. `latency` (on the robot, with an EKF log) | `LidarConfig::latencyUs` |
| 13. `replay` (on the robot, with an EKF log) | the pipeline on moving scans: `LIDAR_VOXEL_*`, `LIDAR_TAU_0`, `LIDAR_THRESHOLD_DECAY`, `LIDAR_DYN_*`, `LIDAR_GATE_MAX_CORRECTION_*`, `LIDAR_WIDE_RETRY_*`, `LIDAR_RELOC_*` |

**Still needs more than the bench:**
- An EKF log for tests 12 and 13. See "Recording with an EKF log" for what's missing on `dev/integration`.
- The NIS of LiDAR updates in the real `main_ekf_` (the floors and `FULL_EKF_ICP_MIN_*`), which comes after the pipeline is integrated into `MPCController`.

## Setup

### 1. Build

The bench lives in `common-utils/lidar-bench` and builds against the checkout it's in, which has to be on a LiDAR branch (`dev/LiDAR` or a branch off it). Pass `-DROBOTCORE_DIR=<path>` to build against another checkout. From the repo root, on the desktop (the bench only, no SDK needed):

```
git submodule update --init --recursive
cmake -S common-utils/lidar-bench -B common-utils/lidar-bench/build -DLIDAR_BENCH_RECORDER=OFF
cmake --build common-utils/lidar-bench/build -j8
```

On the Nano (recorder and bench). Use `-j2`, since the 2 GB Nano runs out of memory with more:

```
cmake -S common-utils/lidar-bench -B common-utils/lidar-bench/build
cmake --build common-utils/lidar-bench/build -j2
```

The programs end up in `build/lidar_record` and `build/lidar_bench`.

### The UI

A web page does everything below without typing commands. It only needs Python 3 (no packages), so it runs on the Nano as is:

```
python3 common-utils/lidar-bench/ui/server.py                  # desktop, open http://localhost:8765
python3 common-utils/lidar-bench/ui/server.py --host 0.0.0.0   # Nano, open http://<nano-ip>:8765 from the desktop
```

It records to and reads from `~/runs` (change with `--runs`) and finds the programs in `build/` (change with `--bench`, `--record`). `--host 0.0.0.0` lets anyone on the network start recordings, so use it on a trusted network only. The map, venue and EKF log paths the page sends must be inside the runs folder or the Robot-Core checkout, add other folders with `--allow-dir <folder>`.

- **Record:** pick the test, and the page asks for that test's setup keys, fills in a run name and the right length, and lists the serial ports. Stop works like Ctrl-C, so the files still get written. This needs `lidar_record`, so on the desktop the tab says recording is off.
- **Analyze:** tick runs (the Wall, Pose and Health buttons select by kind), pick a subcommand, fill in its flags, and Run. The output streams in, and the suggested constants come up as a table. After `bearing`, one click saves the C1 zero offset as psi for the other subcommands and View.
- **View:** loads one run and draws each sweep. Pose runs show the field map, the scan placed at the taped pose (blue) and at the ICP pose (orange), with a per-sweep error table. Other runs show the sensor frame with range rings. Play steps through the sweeps. Hovering a point gives its range and bearing. For runs with the sensor on the robot it also draws the footprint plus margin (dashed), the robot origin, the masks typed in the Masks box (shaded, sensor frame only), and the returns the self-filter drops in gray.

The page runs the same `lidar_bench` subcommands and a `lidar_bench view <run>` that prints a run as JSON.

### 3. Mount the sensor

- Put the C1 on a box so the scan plane is at the robot's scan height, `LIDAR_0_HEIGHT_IN` (1.5 in). Measure to the middle of the C1's window, and keep it level.
- Mark the sensor's center (its spin axis) on the tape, and its forward direction (bearing 0). The `bearing` test checks how accurate that forward mark is.
- Find the port with `ls -l /dev/serial/by-path/`, or run `lidar_record --info` to list every C1 plugged in (see "On the robot: which C1 is which"). The driver refuses `/dev/ttyUSB*` and `/dev/ttyACM*` names, which can swap on a reboot, unless `--expected-serial <the C1's 32 hex digits>` is given. The recorder prints `C1 serial=…` when it starts. With two C1s, keep each in its own USB port so its by-path name stays the same.

### Frames, so the setup numbers are right

- **Sensor bearings:** 0 is forward, clockwise is positive, so −90° is straight left and +90° straight right.
- **Field frame** (the map's): the origin is the field center, +x points away from the red driver station, +y is to the left of +x. The walls are at ±70.2 in.
- **Heading:** 0 points along +y, clockwise is positive, so 90° faces +x (away from red).

### Setup keys (`--set key=value`)

| Key | Used by | Meaning |
|---|---|---|
| `label` | all | short name in the tables |
| `wall_in` | range, bearing | taped perpendicular distance, sensor center to the wall face (in) |
| `wall_bearing_deg` | range, bearing | bearing where the wall is square to the sensor (0 for straight ahead, −90 for left) |
| `aim_deg` | range | center of the bearing window, defaults to `wall_bearing_deg`. Set it off square to measure noise at a slant |
| `wall2_bearing_deg` | bearing | a second wall, e.g. in a corner, to average and to check the 90° corner |
| `x_in`, `y_in`, `theta_deg` | icp, converge, timing, voxel | taped field pose of the sensor |
| `height_in` | icp… | scan height if it isn't `LIDAR_0_HEIGHT_IN` (sensor A) or `LIDAR_1_HEIGHT_IN` (sensor B) |
| `sensor` | mount, cross, mask | which sensor, `A` or `B`, picks `LIDAR_0_*` or `LIDAR_1_*` (the recorder's `--sensor` sets it). Runs recorded before the letters say 0 or 1, read as A or B |
| `latency_us` | latency | the `LidarConfig::latencyUs` the recorder already took out of the stamps, written by the recorder |
| `expected_serial` | (record only) | the `--expected-serial` the recorder was given, if any |
| `c1_serial` | which | the C1's own serial, written by the recorder |
| `robot_pose` | mount, cross, icp… | 1 if `x_in`, `y_in`, `theta_deg` are the robot's EKF origin, not the sensor |
| `on_robot` | mask, View | 1 if the sensor is on the robot but no pose was taped |

## The tests, in order

Copy the run folders to the desktop afterwards, e.g. `rsync -a nano:~/runs/ ~/runs/`.

**Less typing:**
- `--out` is optional. Without it the recorder makes `~/runs/<label>_<A|B>_<date>_<time>` (`run` if there's no `label`, `--runs` changes `~/runs`). If a folder already exists, `_2`, `_3` and so on is added and the recorder prints the folder it used.
- `--dev` is optional on the robot. Without it the recorder records the ports in `~/runs/sensors.txt`, which `which` saves, or every C1 plugged in before that (the Silicon Labs CP210x ports in `/dev/serial/by-id/`, other USB serial ports such as the brain's are never opened).
- `lidar_bench` with no run folders uses the last recording: each sensor's last run folder is in `~/runs/last_lidar_A.txt` and `last_lidar_B.txt`. Both are used if the two recordings overlapped in time, so two recorders started one per sensor (as the UI does) still pair up. Otherwise only the newer one is used.
- `--label <name>` is `--set label=<name>` and `--on-robot` is `--set on_robot=1`.

So on the robot a test is two short commands, e.g. `lidar_record --label self --on-robot` then `lidar_bench mask`.

### 1. Health (5–10 min)

The sensor sits anywhere, still.

```
lidar_record --dev /dev/serial/by-path/<port> --out ~/runs/health --seconds 600 --health-only --set label=health
lidar_bench health ~/runs/health
```

Any dropped sweeps, read, sync or UART errors, or restarts means a cable, baud or USB adapter problem. Fix that before the other tests. Also power-cycle the sensor a few times and record a short run each time, so `startupGraceUs` covers a cold start.

### 2. Range noise (one run per distance)

Square the sensor to a wall face. The perimeter wall is the real case. Tape the perpendicular distance from the sensor center. Record 30 s at about 6, 12, 24, 48, 96 and 130 in:

```
lidar_record --dev /dev/serial/by-path/<port> --out ~/runs/wall_24 --seconds 30 --set wall_in=24 --set wall_bearing_deg=0 --set label=wall_24
```

For slants, keep the sensor square and move the window instead, e.g. `--set aim_deg=30` and `--set aim_deg=60` with the same wall. Then:

```
lidar_bench range ~/runs/wall_*
```

- **`bias`** is the fitted distance minus the tape.
- **`pt sd`** is the spread of points about the line, which is the range noise.
- **`time sd`** is the spread of one bearing across sweeps.
- **`valid`** is the share of returns that came back.

> **Check the polycarbonate first.** If `valid` is low, the beam is going through the clear wall panels or over the wall. Then the static map approach needs rethinking before anything else.

### 3. Bearing zero

Square the sensor's forward mark to the field. Put a wall straight on its left, and ideally a second wall in front, in a corner:

```
lidar_record --dev /dev/serial/by-path/<port> --out ~/runs/bearing --seconds 30 --set wall_bearing_deg=-90 --set wall_in=24 --set wall2_bearing_deg=0 --set label=bearing
lidar_bench bearing ~/runs/bearing
```

It prints the C1's zero offset. `LIDAR_n_PSI_RAD` = mount yaw on the robot + this offset. Pass `--psi-deg <offset>` to every later subcommand. A warning that the wall fits better on the mirrored side means the bearings run counterclockwise, or the wall is on the other side.

### 4. ICP at taped poses (about 10 poses, 10 s each)

Tape poses across the field and measure them from two walls. Include:

- the field center;
- near each corner;
- the middle of a long wall, about 8 in off it, facing along it (the weak, degenerate case);
- next to a fixed goal;
- a couple of odd headings.

```
lidar_record --dev /dev/serial/by-path/<port> --out ~/runs/pose_center --seconds 10 --set x_in=0 --set y_in=0 --set theta_deg=90 --set label=pose_center
lidar_bench icp --psi-deg <offset> --csv ~/runs/icp.csv ~/runs/pose_*
```

- **`bias`** is ICP minus the tape. It's the same across sweeps, so it's tape, map or venue error.
- **`sd`** is ICP's noise.
- **`pred`** is the σ ICP's own covariance predicts.
- **`stat`** is the static matches, **`eig min`** the weakest direction, and **`NIS`** is against the covariance the EKF would get.

If every pose leans the same way, recheck the tape, then the venue wall offsets (`--venue config/field_overrides/<venue>.yaml`).

### 5. Convergence (no new recording)

```
lidar_bench converge --psi-deg <offset> --sweeps-per-run 3 ~/runs/pose_*
```

This starts ICP from guesses up to 18 in and 30° off each pose, both as a plain first frame and the way the warm-up does it (wide, then refine). The bracketed numbers are fits that converged to the wrong pose, which are the dangerous ones. It's slow, about 10 s per sweep on the desktop, so keep `--sweeps-per-run` small. Flags: `--max-in`, `--max-deg`, `--tol-in`, `--tol-deg`.

### 6. Timing (run it on the Nano)

```
lidar_bench timing --psi-deg <offset> ~/runs/pose_*
```

This prints the time per frame for each step and the peak memory. The seed search runs 52 ICPs with no LiDAR frames in the meantime. If it takes more than about 3 sweeps, leave `LIDAR_RELOC_ENABLED` off or shrink the seed grid.

### 7. Voxel settings

```
lidar_bench voxel --psi-deg <offset> ~/runs/pose_*
```

This ranks a grid of `v`, `alpha` and `beta` by failures, then error, then time, and marks the current constants. Static scans only, so treat the pick as a starting point.

### On the robot: which C1 is which (`--info`, `which`)

Check that both C1s answer:

```
lidar_record --info
```

For every C1 in `/dev/serial/by-id/` (or each `--dev` given) it prints the port it points to, the C1's serial, model, firmware, hardware and health, and stops the C1. A C1 is a port with a Silicon Labs CP210x USB-UART bridge, the C1's own adapter. Other USB serial ports, such as the V5 brain's when the link is over USB, are listed but never opened, a C1 query sent into the brain link would corrupt it while `MPCController` runs. A port that fails says why. "the port didn't open" is the USB serial chip refusing the port (`cp210x_open - Unable to enable UART` in `dmesg`): unplug that C1's USB cable for 5 s and plug it back in.

Then tell them apart. Hold a box or a book 10 to 20 in from the C1 that should be sensor A, level with its window, and record both at once:

```
lidar_record --label which --on-robot --seconds 10
lidar_bench which
```

With no `--dev` and no `sensors.txt` yet the recorder records every C1 plugged in. With them on other ports give both, `--dev <port 1> --dev <port 2>`.

With two sensors a `label` gets `_A` or `_B` added. For each run, `which` finds the widest group of bearings with a return between `--min-in` (8 in) and `--near-in` (24 in) in at least `--min-share` (50%) of sweeps, in `--bin-deg` (5°) bins. The run with a group at least `--min-width-deg` (15°) wide is the one the object was held at. It prints that run's port and C1 serial, and with two runs on different ports saves `~/runs/sensors.txt`: the held one as sensor A (`--held B` for B), the other as the other letter, each with its C1 serial. From then on the recorder records those two with no `--dev`, and the driver refuses any other C1 on either port. If both runs see something, a robot part is in that range: run it again with nothing held to see which.

### 8. Mount, with the sensor on the robot (about 8 poses, 10 s each)

No tape: `spin` (after "Recording with an EKF log") gets the same three numbers from a step-turn spin.

Tape the robot instead of the sensor: the EKF origin's field x and y, and the robot's heading, squared to the walls. Use poses across the field at 2 or more headings, and one along a wall. Record each with `robot_pose=1` and the sensor, A or B (the UI's "Robot pose" preset and Sensor box do both):

```
lidar_record --dev /dev/serial/by-path/<port A> --sensor A --out ~/runs/robot_m48_m48_A --seconds 10 \
    --set robot_pose=1 --set x_in=-48 --set y_in=-48 --set theta_deg=0 --set label=robot_m48_m48_A
lidar_bench mount ~/runs/robot_*
```

For each pose ICP finds the sensor's field pose, and the mount is what moves the taped robot pose there. Each run gives the median over its sweeps, and the answer is the mean over runs, done twice so the second pass starts from the first's answer. It starts from `LIDAR_0_*` for sensor A or `LIDAR_1_*` for B, or `--mount-x`, `--mount-y` and `--mount-psi-deg` if given. A start a few inches and degrees off is fine. Runs for both sensors can go in one call, each sensor gets its own answer.

- **`dx`, `dy`, `dpsi`** are each run's mount minus the mean. A run far off the rest has bad tape.
- **`spread`** is the run to run standard deviation, and **`standard error`** is how well the mean is known.
- psi is the whole `LIDAR_n_PSI_RAD`: mount yaw plus the C1's zero offset, so `--psi-deg` isn't used for these runs.

`icp`, `converge`, `timing`, `voxel` and View take robot-pose runs too. They place the sensor at the taped robot pose moved by the mount (the same flags or constants), and their errors are the sensor's.

Runs with the sensor on the robot (`robot_pose=1` or `on_robot=1`) go through the robot's self-filter before ICP, like `LidarTransform` does: returns inside the footprint plus margin and returns at masked bearings are dropped. The footprint is `LIDAR_FOOTPRINT_*` unless `--footprint front,rear,left,right` and `--footprint-margin` are given, and the masks are `--masks-deg start:end,start:end` (none by default, since `lidarMounts()` has none yet), with `--masks-deg-1` for sensor B if its masks differ. If the run's sensor is mounted upside down (`LIDAR_0_INVERTED` or `LIDAR_1_INVERTED`), its bearings are reflected first, like `LidarTransform`, so masks are given and printed in that reflected frame. Do test 11 before this one so the robot's own returns don't reach ICP.

### 9. Both sensors agree (cross)

At 3 or more taped robot poses, record a robot-pose run from each sensor without moving the robot, with the pose typed the same for both. Then:

```
lidar_bench cross ~/runs/robot_*
```

For each pose, each sensor's ICP pose is moved back by its mount to a robot pose, the median over its sweeps. The table gives each sensor's robot pose against the tape, and the gap, sensor B's robot pose seen from sensor A's, all in the robot frame (x right, y forward). A gap that's the same at every pose is a mount error. It warns if the mean gap is past `LIDAR_COV_FLOOR_XY_IN` or `LIDAR_COV_FLOOR_RAD` and names the sensor further from the tape. Fix that one with `mount`. The mount flags apply to both sensors, so leave them off here unless both share a value.

### 10. Scan height and level (height)

No new recording. Run it on pose runs or robot-pose runs:

```
lidar_bench height --psi-deg <offset> ~/runs/pose_*
lidar_bench height ~/runs/robot_*
```

It loads every map slice between `--from` and `--to` (0.25 to 11.25 in, every `--step` 0.5 in) and fits every run against each one from its taped pose. The row marked as the runs' scan height should have the smallest `rms xy` (error against the tape). A wrong slice can match as many points and still land inches off, so go by `rms xy`, not `score`. If another slice lands closer, the height is wrong or the C1 is tilted. The map's own warnings about a height close to a slice edge show up too.

### 11. Self-filter: masks, footprint and min range (mask)

1. Measure the footprint first: origin to the outermost point at scan height on each side, into `LIDAR_FOOTPRINT_*` (or `--footprint` to try values first).
2. Put the robot in open space, nothing within 3 ft of either C1 but the robot. Record 30 s per sensor with `on_robot=1` (the UI's "Self-filter" preset). Move every mechanism through its full range while it records.
3. Run it:

```
lidar_bench mask ~/runs/self*
```

Returns closer than `--near-in` (30 in) count as the robot. Those inside the footprint are already dropped. For the rest, every bearing bin (`--bin-deg` 1°) that has them in at least `--min-share` (5%) of sweeps is part of a mask, widened by `--margin-deg` (2°) each side. It prints:

- **Each mask** with its nearest return, the share of sweeps, and the robot-frame box of its returns. A box just outside the footprint is a part sticking out: grow the footprint to cover it, or keep the mask.
- **The masks** as a `--masks-deg` value, to check in View and pass to the other subcommands, and as `blockedBearings` lines in radians for that sensor in `lidarMounts()`.
- **Wedges with no returns** in 90% of sweeps. Nothing to drop there, but the robot can't see the field through them.
- **`LIDAR_R_MIN_IN`**: the distance from each sensor to the nearest footprint edge, the smaller one. Anything closer is inside the footprint anyway.

Pass masks you already have with `--masks-deg`, and it lists only the ones still needed. Bearings are the C1's own, before psi, the same as the masks in `LidarTransform`.

### Recording with an EKF log (tests 12 and 13)

With the EKF logger (`feat/ekf-replay`, PR #256), `MPCController` writes an EKF log folder each time it runs, `logs/ekf/ekf_<date>_<time>/` under the folder it runs from. Its `odom.csv` has `odom_ekf_`'s pose on the Nano's `steady_clock`, the same clock `lidar_record` stamps with. Start `MPCController`, record with `lidar_record` (robot pose preset) while it runs, then copy the EKF log folder off the Nano with the runs and pass it as `--ekf-log`.

Two things on `dev/integration` stop this working yet:
- **No logger.** `feat/ekf-replay` isn't merged into `dev/integration`, so `MPCController` there writes no log.
- **No odometry in driver control.** In `opcontrol()` the brain turns Nano control off, and then `SerialLink::linkQuiet()` stops sending STATE. With no samples the Nano's `odom_ekf_` doesn't step and the log has nothing to write. While the brain is disabled STATE is sent but the log pauses. So odometry and the log only run during autonomous.

Until the brain keeps sending STATE in driver control (it already ignores the Nano's motor commands then), record these tests during an autonomous run with the Nano driving.

### Mount from a spin, no tape (spin, about 1 min)

Do test 11 first so the robot's own returns don't reach ICP.

1. Put the robot in an open part of the field with its heading squared to a wall, so the start heading is known. The start x and y only need to be within a few inches, tile seams are close enough.
2. Start `MPCController` with an auton routine that stops at 8 or more headings over a full turn: turn 45°, wait 2 s, and so on. Record both sensors while it runs, from before it moves (robot pose preset):

```
lidar_record --label spin --seconds 40 --set robot_pose=1 --set x_in=-36 --set y_in=12 --set theta_deg=90
lidar_bench spin --ekf-log ~/logs/ekf/ekf_20261212_101500
```

Each sweep where odometry shows the robot still (moved under `--still-in` 0.1 in and turned under `--still-deg` 0.2°, from `--still-margin-ms` 50 ms before the sweep to 50 ms after) is fitted against the map. Each fit says sensor = odometry's place in the field ∘ odometry ∘ mount. With the heading fixed by the start heading, that's linear in the mount's x and y and odometry's x and y in the field, so a least squares fit over every still sweep gives the mount without measuring anything. psi is the mean of the sensor's heading minus the robot's. It's the whole `LIDAR_n_PSI_RAD`, like `mount`.

- **Start:** `x_in`, `y_in`, `theta_deg` from the run, or `--start x,y,deg`. A start heading off by 1° puts psi off by 1°, so square the robot well. A wrong x and y only move the guesses, the fit finds the real start and prints it next to the one given.
- **First guess:** the first still sweep is searched around the mount (`--mount-a x,y,deg` or `--mount-b` per sensor, else the `--mount-*` flags or `LIDAR_n_*`) over `--search-in` (6 in) every `--search-step-in` (3 in), and every psi every `--search-step-deg` (15°). The best scoring fit wins. Each later sweep starts from the last fit moved by odometry, then from the solution once the headings spread over 30°. A fit more than `--max-jump-in` (6 in) or `--max-jump-deg` (10°) from its guess is dropped. The self-filter places the footprint with the first guess, so give a rough `--mount-a` and `--mount-b` if `LIDAR_n_*` are far off.
- **Second pass:** every still sweep is fitted again from the first answer, sweeps more than 3 rms from the fit are dropped, and it's solved again.
- **Output:** per run, the mount with its standard error (counted per stop, since the sweeps in one stop aren't independent), the rms of the sweeps from the fit, how much of a turn the headings cover, and the start it found. With runs from both sensors it prints how far apart their starts are. Both fit odometry's place in the field on their own, so more than 0.5 in means one is off.

It warns if the headings cover less than 270°, there are fewer than 6 stops, or the sweeps are more than 0.5 in or 0.5° from the fit. A synthetic spin with the C1 mounts 11 in and 50° off the first guess comes back within 0.01 in and 0.02°.

### 12. Latency (a spin in place, about 30 s)

Tape the robot's pose in an open part of the field. Record one robot-pose run: still for 1 s, spin one way at more than 60°/s, stop, spin the other way, stop.

```
lidar_bench latency --ekf-log ~/logs/ekf/ekf_20261212_101500 ~/runs/robot_spin
```

It tracks every sweep with ICP from the taped pose, then for each shift from `--range-ms` back to forward (100 ms, every `--step-ms` 5) it deskews each sweep with odometry read at the stamps minus the shift, fits it again, and compares ICP's heading with odometry's, less one heading offset for the whole log. The table gives the rms heading error at each shift, and the best shift is its low point. The suggested `LidarConfig::latencyUs` is the best shift plus the `latency_us` the runs were recorded with (0 for the recorder today, and for runs from before it wrote the key).

- A positive best shift is how late the LiDAR stamps are: put it in `LidarConfig::latencyUs` (us), which the driver subtracts from every stamp.
- A negative one means odometry's stamps are late instead. `latencyUs` can't go below 0, so give the number to the EKF team.
- It warns if the best shift is at the edge of the search, or if the rms barely changes with the shift (the turns were too slow to show a few ms).

### 13. Replay (a drive, 1–2 min)

Drive a match-like path with game objects out and people moving nearby, with both sensors recording (two robot-pose runs) and the EKF log running. Tape the start pose, and the end pose if you can.

```
lidar_bench replay --ekf-log ~/logs/ekf/ekf_20261212_103000 --start -48,-48,90 --end 24,10,180 \
    --latency-us 12000 --csv replay.csv ~/runs/drive_sA ~/runs/drive_sB
```

Every sweep goes through the robot's own `LidarPipeline` in time order: `ScanMerger` and deskew, both voxel passes, the adaptive threshold, the local map, ICP, every gate, the heading check, the wide retry and relocalization. Each frame runs `--frame-delay-us` (0) after its sweep's end, with odometry fed in only up to then, so deskew and the guess get what the robot would have and extrapolate at most `LIDAR_POSE_EXTRAPOLATE_US` past it. Raise it to how long the robot takes from a sweep's end to the frame, once that's known. `--latency-us` is subtracted from the LiDAR stamps like `LidarConfig::latencyUs`, on top of the `latency_us` the runs were recorded with.

`main_ekf_` is stood in for: odometry moved to the start pose (`--start`, or the last pose reset in the log's `reset.csv`), and each published measurement pulls it `--gain` (0.5) of the way to itself. Resets in `reset.csv` during the drive are applied at their time. It isn't `FullEkf`, so it checks the LiDAR side, not the filter's tuning.

It prints how many frames ended in each outcome, the correction size on passing frames, the longest stretch without a passing frame, wide retries, frame time on the machine it runs on, and the end pose against `--end`. `--csv` writes one row per frame for plotting (`outcome` is the `FrameOutcome` number). The pipeline's constants are compiled in, so to try a value change `lidarConstants.hpp`, rebuild the bench and replay again.

Give sensor A's masks with `--masks-deg` and sensor B's with `--masks-deg-1`. Without `--masks-deg-1`, sensor B uses `--masks-deg` too.

## Writing the results down

Put every number in `shared/include/config/constants/lidarConstants.hpp` on the LiDAR branch. Note the run folders in the PR so the numbers can be traced. The `range` noise goes to the simulator as `SIM_LIDAR_RANGE_NOISE_IN`.

## Troubleshooting

- **The recorder crashes with a segfault in `setMotorSpeed` / `shutdownConnection`.** The driver crashes when a port opens but the sensor doesn't answer: wrong port, wrong baud or no power. The recorder checks the port exists, but not that a C1 is on it. This is a bug in `LidarDriver::shutdownConnection()` on the LiDAR branch.
- **`SCHED_FIFO priority 70 unavailable`.** Harmless. Run with `sudo` or `sudo setcap cap_sys_nice+ep build/lidar_record` for the real-time read thread.
- **`no wall found in the window`.** Check `wall_bearing_deg` and `aim_deg`, or widen `--window-deg` (range defaults to 10°, bearing to 20°).
- **`couldn't load the map`.** Pass `--map <path to field_3d_2026_2027.yaml>`. The default is the checkout's `jetson-nano/config/`.
- **Run folder files.** `meta.txt` (setup), `sweeps.csv` (`sweep,tStartUs,tEndUs,stampUs,rangeIn,bearingRad,quality`, one row per return), `health.csv` (the driver's `LidarHealth` after every sweep, `standardErrors` last. Runs recorded before that column was added still read, with it 0).
