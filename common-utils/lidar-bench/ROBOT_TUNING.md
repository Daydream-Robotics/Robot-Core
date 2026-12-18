# LiDAR and EKF tuning on the 15 in bot

How to run each test, first on the practice tiles with no field and then on a full field. The full detail of every test is in [README.md](README.md). This file is the order and the exact commands for this robot.

Put every result in `shared/include/config/constants/`, cross build and copy to the Nano, then go to the next test.

## Checklist

Already done:
- [x] C1 health runs (`health*`), `LIDAR_SWEEP_US`, `LIDAR_STALE_SWEEPS`, `LIDAR_MAX_SCAN_SAMPLES`
- [x] Which C1 is which (`lidar_bench which`, `~/runs/sensors.txt`)
- [x] Bearing runs (`bearing*`) and taped pose runs (`pose_*`) recorded
- [x] Masks `LIDAR_0_MASKS_DEG` and `LIDAR_1_MASKS_DEG` (Dec 12 self runs)
- [x] Scan height `LIDAR_0_HEIGHT_IN` and `LIDAR_1_HEIGHT_IN` measured (5.55 in, fixed)
- [x] Ports `LIDAR_0_DEVICE` and `LIDAR_1_DEVICE` (by-id) and serials `LIDAR_0_SERIAL` and `LIDAR_1_SERIAL`
- [x] Footprint `LIDAR_FOOTPRINT_*` measured (10.5 front, 7.5 rear, 6.5 left, 6.5 right)
- [x] `ROBOTCORE_LIDAR_OFF` switch so `lidar_record` can record during a run
- [x] Setup 1, bench built from `~/Robot-Core-ekf`
- [x] Tiles 1, drivers start with the right serials
- [x] Odometry: `tune turns`, `tune wheels`, EKF tuned in #315, `MPC_COMMAND_DELAY` kept at 0.10

On the tiles:
- [x] 2. Self-filter (mask) with the new footprint, no new masks needed (`self_*_20261215_160622`). Redone with the spin mounts: sensor A got `{-6, 3}` (a robot part behind it), sensor B needs none. `LIDAR_R_MIN_IN` kept at 2.5 (the data says 2 is enough)
- [x] 3.1 Bearing zero offset +2.327 deg (bearing_3 to 5), use `--psi-deg 2.327`
- [x] 3.2 ICP: `LIDAR_DEGENERATE_*` fine. `LIDAR_COV_FLOOR_XY_IN` and `LIDAR_COV_FLOOR_RAD` were 0.55 and 0.02 from the bench, now 0.35 and 0.012 from the field NIS (step 5). `LIDAR_GATE_MIN_STATIC` kept at 30 until replay (bench says 66 on a bare C1)
- [x] 3.3 Convergence: `LIDAR_GATE_MAX_CORRECTION_IN` 8, `_RAD` kept, `LIDAR_RELOC_STEP_IN` 11.3, `LIDAR_RELOC_STEP_RAD` 0.35, `LIDAR_TAU_0` kept. `LIDAR_RELOC_AMBIGUOUS_IN` / `_RAD` stay at the old 8.0 in / 0.26 rad step, so widening the grid didn't loosen the ambiguity check
- [x] 3.4 Timing: normal frames 14.7 ms, `LIDAR_ICP_MAX_ITERS` 32. Seed search with the 11.3 in grid is 224 ms at worst (about 2 sweeps), `LIDAR_RELOC_ENABLED` is on
- [x] 3.5 Voxel: kept, every setting is within 0.01 in and the current one is fastest
- [x] 3.6 Height: not checkable from these runs (C1 at about 1 in, walls fit at every slice), done on the robot in field step 2

Leave out `pose_0_48_90` and `pose_m48_p48_0` (bad first tries): `R=$(ls -d ~/runs/pose_* | grep -vE 'pose_0_48_90$|pose_m48_p48_0$')`.
- [ ] 4. Tilt. The C1s look flat but there's no measurement, `LIDAR_STATIC_TILT_WARN_DEG` kept at 0.5
- [x] 5. IMU noise `ODOM_EKF_IMU_*`, fit from a 718 s `imu_still` run on the BNO085 (2026-12-14). The out-of-date #193 TODO above them is removed

On the full field (2026-12-15):
- [x] 1. Mounts from a spin. A is back-left facing backwards (-5.0, -5.16, -176.9 deg), B is front-right facing forwards (5.08, 5.87, +1.2 deg). Fit error 0.03 in and 0.12 deg, the two start estimates were 0.12 in apart. Mask redone (tiles step 2)
- [x] 2. Cross: the sensors are 0.17 in apart at (-24, -24, 0) and 0.44 in at (48, 0, 270). Only 2 poses, a goal blocks the others. Height: the 5.55 in slice fits best
- [x] 3. Latency: both sensors fit together at 5900 us (rms 0.42 deg), in `LIDAR_0_LATENCY_US` and `LIDAR_1_LATENCY_US`. It was run as 3 `turnBy(120)` each way because `turnBy(360)` wobbled in place. That's fixed now
- [ ] 4. Replay: not done. A drive from (-24, 24, 90) gave `HEADING_WRONG` on 97% of frames, most likely because the robot was placed off that start pose (the fit at the start was about 3 in off in y). Recheck with a careful placement. Needs a drive recording from (-24, -24, 0) (`path.field_s_left`), where every frame passes
- [ ] 5. LiDAR on for real, partly done. `field_s_left` from (-24, -24, 0): about 100% `PUBLISHED`. Run 1: 187/187 accepted, ICP NIS 1.05, so the floors went down to 0.35 in and 0.012 rad. Run 2: NIS 2.02 (consistent band 2.63 to 3.39), slightly underconfident, left as is. From (-24, 24, 90) no ICP update was accepted. `FULL_EKF_ICP_MIN_*` and `FULL_EKF_Q_EXTRA_*` kept. Still to do: the odometry-only comparison, and starts away from (-24, -24)
- [ ] 6. Recovery, partly done. The robot was lifted and moved 3 times while disabled and LiDAR came back each time, once with `CORRECTION_TOO_LARGE` frames for about 20 s. Nothing is logged while disabled, so there are no numbers. The mid-run push is still to do
- [ ] 7. Venue walls `LIDAR_STATIC_VENUE_FILE`

Found on the field, still open:
- The robot ends paths 0.5 to 1 in low on x. The LiDAR pose agrees, so it's the MPC's settle at the path end
- Each auton start resets the pose to the path start pose, which throws away what LiDAR knew between runs

## Setup, once

Run everything on the Nano (`ssh jetson-wifi`).

1. Build the bench from `~/Robot-Core-ekf`, so it reads the same `constants/` as `MPCController`. The build in `~/Robot-Core` is an older branch with placeholder footprint and ports.

   ```
   cd ~/Robot-Core-ekf
   CC=gcc-8 CXX=g++-8 cmake -S common-utils/lidar-bench -B common-utils/lidar-bench/build -DCMAKE_BUILD_TYPE=Release \
       -DSLAMTEC_SDK_ROOT=$HOME/Robot-Core/jetson-nano/external/rplidar_sdk
   cmake --build common-utils/lidar-bench/build -j2
   ln -sf ~/Robot-Core-ekf/common-utils/lidar-bench/build/lidar_bench ~/Robot-Core-ekf/common-utils/lidar-bench/build/lidar_record ~/.local/bin/
   ```

   gcc 7 (the Nano's default) has no `<filesystem>`, so it builds with gcc 8. The SDK in `~/Robot-Core-ekf` has a broken git link, so it uses `~/Robot-Core`'s copy. `jetson-nano/external/yaml-cpp` was copied in from `~/Robot-Core`.

2. `lidar_record` with no `--dev` records both C1s from `~/runs/sensors.txt` (A = adapter 121c191d, C1 EC95…, B = adapter 9e24d300, C1 57B2…). These match `LIDAR_0_*` and `LIDAR_1_*`.
3. `lidar_record` and `MPCController` can't open the same C1. When a test records while the robot drives, start `MPCController` with LiDAR off: `ROBOTCORE_LIDAR_OFF=1 tune run`.
4. Driver control sends no odometry to the Nano. Record the driving tests during autonomous.
5. With both sensors the recorder writes two folders, `~/runs/<label>_A_<stamp>` and `~/runs/<label>_B_<stamp>`, and prints them. `<stamp>` below is that date and time.
6. The newest EKF log is `ls -td ~/Robot-Core-ekf/jetson-nano/logs/ekf/ekf_* | head -1`.
7. `SCHED_FIFO priority 70 unavailable` at startup is harmless.

## On the 8 tiles, no field

### 1. Drivers start

1. `tune run` with the robot still for about 10 s.
2. Both sensors print `scan started`, `first SDK batch` and `first revolution sync observed`, with the right C1 serial each.
3. There are no `unexpected sensor serial`, resync or stale warnings after that.

ICP rejects every frame with no walls around. That is expected, `main_ekf_` runs on odometry.

### 2. Self-filter (mask)

Checks that the footprint and masks drop the robot's own returns and nothing past it. The footprint is in the robot frame, so this check is only exact after the mounts come from the spin (field step 1). Run it now to catch big problems and again after the spin.

1. Put the robot in the middle of the tiles, nothing within 3 ft of either C1.
2. Record both sensors for 30 s and move every mechanism through its full range while it records:

   ```
   lidar_record --label self --on-robot --seconds 30
   ```

3. Run it with the masks already in `lidarConstants.hpp`, so it lists only the ones still missing:

   ```
   lidar_bench mask --masks-deg -135:-96,-91:-78,173:-161,-6:3 --masks-deg-1 -122:-117,-107:-95,-89:-80,-70:-62,170:-166 ~/runs/self_A_<stamp> ~/runs/self_B_<stamp>
   ```

4. A new mask goes into `LIDAR_0_MASKS_DEG` or `LIDAR_1_MASKS_DEG`. A box of returns just outside the footprint is a robot part, grow `LIDAR_FOOTPRINT_*` instead.
5. `LIDAR_R_MIN_IN`'s suggested value comes from the mount, so only change it after the spin.

### 3. Bench tests from the pose runs already in `~/runs`

These use the taped pose runs recorded earlier (`pose_*`, `bearing*`), no new recording.

1. **Bearing zero:** `lidar_bench bearing ~/runs/bearing_5` (the newest bearing run, use whichever one was set up right) gives the C1's zero offset. Use it as `<offset>` below.
2. **ICP:** `lidar_bench icp --psi-deg <offset> --csv ~/runs/icp.csv ~/runs/pose_*` gives `LIDAR_COV_FLOOR_XY_IN`, `LIDAR_COV_FLOOR_RAD`, `LIDAR_GATE_MIN_STATIC` and the `LIDAR_DEGENERATE_*` check.
3. **Convergence:** `lidar_bench converge --psi-deg <offset> --sweeps-per-run 3 ~/runs/pose_*` gives `LIDAR_GATE_MAX_CORRECTION_IN`/`_RAD`, `LIDAR_RELOC_STEP_IN`/`_RAD` and `LIDAR_TAU_0`.
4. **Timing (on the Nano):** `lidar_bench timing --psi-deg <offset> ~/runs/pose_*` gives frame time against the 100 ms sweep and the relocalization search time. If the search fits, set `LIDAR_RELOC_ENABLED` true.
5. **Voxel:** `lidar_bench voxel --psi-deg <offset> ~/runs/pose_*` gives a first pick of `LIDAR_VOXEL_IN`, `LIDAR_VOXEL_ALPHA` and `LIDAR_VOXEL_BETA`. Replay on the field redoes it on motion.
6. **Height:** `lidar_bench height --psi-deg <offset> ~/runs/pose_*` checks the 5.55 in slice gives the smallest `rms xy`.

### 4. Tilt

Put a level or a phone angle app on each C1's top plate. Keep `LIDAR_STATIC_TILT_WARN_DEG` at 0.5 unless both read well under it.

### 5. IMU noise (BNO085)

Done: `ODOM_EKF_IMU_NOISE_DENSITY` and `ODOM_EKF_IMU_BIAS_SIGMA` were fit on the BNO085 from a long still run (`imu_still`, 2026-12-14). Redo that fit only if the IMU or its mount changes. `ekf_replay`'s consistency report only covers ICP updates in `main_ekf_`, not the IMU.

### 6. Odometry re-check

Only if the robot or wheels changed: `tune turns` and `tune wheels`. Run `tune fit` over recent runs and change the `EKF` constants only if the fitted ime_slip, latency or motor_step moved.

## With the full field

Clear the game objects. Each step uses the results of the one before.

### 1. Mounts from a spin (spin)

Gives `LIDAR_n_X_IN`, `LIDAR_n_Y_IN` and `LIDAR_n_PSI_RAD` for both sensors, and settles which C1 is front-right.

1. Set the auton routine in `jetson-nano/src/autonomous/routine.cpp` to 8 rounds of `step::turnBy(45)` then `step::wait(2000)`, cross build and copy.
2. Put the robot in an open part of the field, heading squared to a wall, and note its x, y and heading.
3. In one terminal start the recorder, before the robot moves:

   ```
   lidar_record --label spin --seconds 40 --set robot_pose=1 --set x_in=<x> --set y_in=<y> --set theta_deg=<heading>
   ```

4. In another terminal run `ROBOTCORE_LIDAR_OFF=1 tune run` and start autonomous.
5. Run `lidar_bench spin --ekf-log <newest EKF log>` and put each sensor's mount into `lidarConstants.hpp`.
6. It warns if the turn covers under 270°, there are fewer than 6 stops, or the fit rms is over 0.5 in or 0.5°. Redo the run if it warns.
7. Redo tiles step 2 (mask) now that the mounts are real, and set `LIDAR_R_MIN_IN` from it.

### 2. Both sensors agree (cross)

1. At 3 or more taped robot poses, record 10 s without moving:

   ```
   lidar_record --label robot_<x>_<y> --seconds 10 --set robot_pose=1 --set x_in=<x> --set y_in=<y> --set theta_deg=<heading>
   ```

2. Run `lidar_bench cross ~/runs/robot_*`. A gap that stays the same at every pose means a mount is off, redo the spin.
3. Run `lidar_bench height ~/runs/robot_*` on the same runs to check the slice on the robot.

### 3. Latency

Gives `LIDAR_0_LATENCY_US` and `LIDAR_1_LATENCY_US`.

1. Set the routine to: still 1 s (`step::wait(1000)`), `step::turnBy(360)`, `step::wait(1000)`, `step::turnBy(-360)`.
2. Tape the start pose, start `lidar_record --label robot_spin --seconds 30 --set robot_pose=1 --set x_in=<x> --set y_in=<y> --set theta_deg=<heading>`, then `ROBOTCORE_LIDAR_OFF=1 tune run` and start autonomous.
3. Run `lidar_bench latency --ekf-log <newest EKF log> ~/runs/robot_spin_A_<stamp> ~/runs/robot_spin_B_<stamp>`.
4. A positive best shift goes into that sensor's latency (us). A negative one means odometry is late, it stays 0 and the odometry stamps need a look.

### 4. Replay (a match-like drive)

Gives `LIDAR_VOXEL_*`, `LIDAR_TAU_0`, `LIDAR_THRESHOLD_DECAY`, `LIDAR_THRESHOLD_WIDEN`, `LIDAR_DYN_*`, `LIDAR_GATE_*` (including `LIDAR_GATE_MIN_INLIER_RATIO`), `LIDAR_WIDE_RETRY_*`, `LIDAR_RELOC_*`, `LIDAR_RECOVERY_*` and `LIDAR_AMBIGUITY_*`.

1. Use a 1 to 2 min auton (an empty routine runs every path in the path file) with people walking near the field.
2. Tape the start pose and, if you can, the end pose.
3. Start `lidar_record --label drive --seconds 120 --set robot_pose=1 --set x_in=<x> --set y_in=<y> --set theta_deg=<heading>`, then `ROBOTCORE_LIDAR_OFF=1 tune run` and start autonomous.
4. Run:

   ```
   lidar_bench replay --ekf-log <newest EKF log> --start <x>,<y>,<heading> --end <x>,<y>,<heading> --latency-us <latency> \
       --masks-deg <A masks> --masks-deg-1 <B masks> --csv ~/runs/replay.csv ~/runs/drive_A_<stamp> ~/runs/drive_B_<stamp>
   ```

5. Read the outcome counts, the correction size on passing frames and the longest stretch with no passing frame. Change one constant group at a time and replay again, no new recording needed.

### 5. LiDAR on for real

1. With mounts, masks and latency set, run the tight and overfit paths with plain `tune run`. The startup prints `LiDAR localization is on`.
2. Run `ekf_replay`'s consistency report on those logs. The ICP NIS sets `LIDAR_COV_FLOOR_*`, `FULL_EKF_ICP_MIN_*` and `FULL_EKF_Q_EXTRA_*`.
3. Compare the path results against odometry only (`ROBOTCORE_LIDAR_OFF=1 tune run`), ends and rms off path.

### 6. Recovery

Push the robot a few inches or turn it by hand mid-run. It should come back within about a second. Tune `FULL_EKF_RECOVERY_*` and `LIDAR_RECOVERY_*` if it doesn't, or if it jumps without a push.

### 7. Venue walls

At an event field, record 3 or more taped robot poses as in step 2 and run `lidar_bench icp` on them. Its wall offsets go into `config/field_overrides/<venue>.yaml` and `LIDAR_STATIC_VENUE_FILE`.
