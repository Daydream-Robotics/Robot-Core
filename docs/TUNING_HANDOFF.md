# Tuning handoff: the 15 in bot and the 24 in bot

Part 1 is what's left on the 15 in bot. Part 2 is the full tuning order for the 24 in bot, from a robot with no tuned values to LiDAR on. Read "How a run works" first, every step uses it.

More detail on the LiDAR tests is in [ROBOT_TUNING.md](../common-utils/lidar-bench/ROBOT_TUNING.md) and [lidar-bench/README.md](../common-utils/lidar-bench/README.md). The MPC weights are explained in [MPC_DOCS.md](MPC_DOCS.md) and the field frame in [FIELD_FRAME.md](FIELD_FRAME.md).

## Where things are

| What | Where |
|---|---|
| Constants | `shared/include/config/constants/` in the repo |
| Nano checkout that runs | `~/Robot-Core-ekf` on the Nano (`ssh jetson-wifi`) |
| Program the robot runs | `~/Robot-Core-ekf/jetson-nano/build/MPCController` |
| Path file it follows | `~/Robot-Core-ekf/jetson-nano/path.jerryio.txt`, if it's there the auton runs every path in it. remove it to run the match routine on `shared/26-27-paths/<Bot>Path.txt` |
| Auton routine | `jetson-nano/src/autonomous/routine.cpp`, the match routine, skipped while `path.jerryio.txt` is there |
| EKF logs | `~/Robot-Core-ekf/jetson-nano/logs/ekf/ekf_<date>_<time>/` |
| What `tune run` printed | `~/Robot-Core-ekf/jetson-nano/logs/run_<time>.txt` |
| LiDAR recordings | `~/runs/<label>_A_<stamp>` and `~/runs/<label>_B_<stamp>` on the Nano |
| `tune`, `lidar_bench`, `lidar_record` | in `~/.local/bin` on the Nano, they work from any folder |

`tune` commands:

| Command | Does |
|---|---|
| `tune run` | starts `MPCController` and saves its output to `logs/run_<time>.txt` |
| `tune build MPCController` | builds the program on the Nano (slow, several minutes) |
| `tune build` | builds `MPCController`, `ekf_calib`, `imu_turns` and `wheel_check` |
| `tune fit <routine>` | fits the newest EKF log for a tuning routine |
| `tune turns` | IMU heading scale check by hand |
| `tune wheels` | shows each wheel's travel while you push the robot |

The newest EKF log, for any command that wants one:

```
L=$(ls -td ~/Robot-Core-ekf/jetson-nano/logs/ekf/ekf_* | head -1); echo $L
```

## How a run works

### After changing code or constants

1. On a laptop, change `constants/` (or `routine.cpp`) and push the branch.
2. On the Nano:

   ```
   ssh jetson-wifi
   cd ~/Robot-Core-ekf
   git pull
   tune build MPCController
   ```

3. Only if `v5-brain/` changed: upload the brain program from the laptop with the PROS toolchain, `cd v5-brain && pros mu`. It builds for the robot of the last `pros make ROBOT=` (see "0. Per-robot constants" in Part 2), the 15 in bot if none was given.

### Running autonomous

The Nano drives the robot during autonomous. In driver control the brain drives and the Nano logs nothing.

1. Plug in the competition switch. Set it to **disabled** and **autonomous**. Use the switch rather than field control, so you start and stop each run by hand. Nothing blocks field control, but every disabled or driver period it passes through disarms a tuning routine (see below).
2. Turn on the brain and start its program.
3. Put the robot on its start pose (see "Start poses" below).
4. On the Nano:

   ```
   ssh jetson-wifi
   cd ~/Robot-Core-ekf/jetson-nano
   tune run
   ```

5. Wait until it prints that the IMU is up and, with LiDAR on, `scan started` for both C1s. `SCHED_FIFO priority 70 unavailable` is harmless.
6. Flip the switch to **enabled** and leave it there until the robot is done. Flipping it back stops the run.
7. When the robot is done, flip it to **disabled**.
8. Press Ctrl+C in the `tune run` terminal.

### Running a tuning routine

Same as above, plus arming it on the brain:

1. With the switch on **disabled**, pick the routine on the brain's screen: the left and right screen buttons step through them, the center button arms it. The screen shows `Tune: <name> ARMED`.
2. Start `tune run`, then flip to **enabled**. The Nano prints `Tuning: <name> started`.
3. When it prints `Tuning: <name> done` and `braking until the robot is disabled`, flip to **disabled**. That disarms it, so the next autonomous runs the paths again.
4. Ctrl+C, then run the `tune fit` command it printed.

Don't flip to driver control between arming and the run, driver control disarms it too.

### Recording LiDAR during a run

`lidar_record` and `MPCController` can't both open the C1s, so the program starts with LiDAR off. One terminal is enough:

```
cd ~/Robot-Core-ekf/jetson-nano
lidar_record --label spin --seconds 40 --set robot_pose=1 --set x_in=-24 --set y_in=-24 --set theta_deg=0 < /dev/null > ~/runs/record.log 2>&1 &
ROBOTCORE_LIDAR_OFF=1 tune run
```

1. Start both with the switch on **disabled**. The C1s take about 2 s to start, so wait 3 s before enabling.
2. Flip to **enabled**, let the robot finish, flip to **disabled**, Ctrl+C.
3. Run `wait` until the recording ends (`--seconds` from when it started), or `kill -INT %1` to stop it early. `cat ~/runs/record.log` shows the folders it wrote.

The `x_in`, `y_in` and `theta_deg` are the robot's start pose. Set `--seconds` longer than the run.

### Start poses

- Field frame: origin at the field center, +x away from red, +y to the left of +x, walls at ±70.2 in.
- Heading: 0 faces +y, clockwise positive, 90 faces +x.
- Put the tracking center on a tile seam crossing (x and y of 0, ±24 or ±48), with no goal in the way. Goals stand at (0, 0), (±47, ±23.5) and (±23.5, ±47).
- Square the robot to the seams. A start pose a few inches or degrees off makes LiDAR reject every frame.
- The path file's first point sets the start pose. The EKF resets to it at every autonomous start.

## Part 1: what's left on the 15 in bot

The 15 in bot has its odometry, EKF, MPC delay, LiDAR mounts, masks, latency and covariance floors tuned. The checklist with every result is in [ROBOT_TUNING.md](../common-utils/lidar-bench/ROBOT_TUNING.md).

### Robot and tiles only

**1. Test `turnBy(360)`.** The fix that lets turns go past 180 deg hasn't run on the robot yet.

1. Set `routine.cpp` to `return {step::turnBy(360), step::wait(1000), step::turnBy(-360), step::wait(1000), step::turnBy(270)};`, build.
2. Robot in the middle of the tiles. Run autonomous.
3. Each `[TURN]` line should say it ends within about 1 deg of its target. The robot should go the full way round both times.
4. Put `routine.cpp` back to `return {};` and build.

**2. Path end x offset.** The robot ends paths 0.5 to 1 in low on x and the LiDAR pose agrees, so it's the MPC's settle at the path end, not localization.

1. Path file: `cd ~/Robot-Core-ekf/jetson-nano && cp path.field_s_left.jerryio.txt path.jerryio.txt`. It starts at (-24, -24) facing 0.
2. Run autonomous 3 times. Read the `[PATH]` line's `short` and `right` numbers.
3. Try `MPC_END_CROSS_MULT` and the `PATH_SETTLE_*` group, one at a time. If none fixes it the settle code needs a change.
4. Put the path file back after: `cp path.overfit.jerryio.txt path.jerryio.txt`.

**3. Refit the motor model.** `MPC_MOTOR_A`, `MPC_MOTOR_B` and `MPC_MOTOR_FRICTION_V` are still the 2026-12-14 fit. That fit only searched dead times up to 50 ms and landed on the 48 ms edge, so the real dead time is likely longer and all three are off. It was also done at the old 1500 mA `DRIVE_CURRENT_LIMIT_MA`, which is 2500 now. Do this before the MPC pass, since every MPC prediction runs on these.

1. Run `motor_step` as in Part 2 step 9. `ekf_calib` now searches up to `EKF_CALIB_MOTOR_DEAD_MAX_SEC` (160 ms).
2. `tune fit motor_step`. If it prints a warning that the dead time or friction is at the edge of its search, raise that limit and fit again.
3. Put the three values in mpcConstants.hpp (15 in block) with the date and the dead time it found.
4. Leave `MPC_REF_WHEEL_TOP_RAD_S` at 41 unless the wheels really go faster on the ground now with the higher current limit. Last time the fit's `top wheel speed at 12 V` said 51 while the ground top was 41 (see its comment in mpcConstants.hpp), so don't copy the fit's number over.

**4. MPC pass.** `MPC_A_MAX`, `MPC_A_LAT_MAX`, `MPC_SLIP_*`, `MPC_P_*` and `AUTON_TURN_*` still need a pass now that the EKF is tuned and the motor model is refit. Same order as Part 2 step 10.

**5. Tilt.** Put a level or a phone angle app on each C1's top plate. Keep `LIDAR_STATIC_TILT_WARN_DEG` at 0.5 unless both read well under it.

### Needs the field

**1. Recheck the (-24, 24, 90) start.** LiDAR rejected every frame there as `HEADING_WRONG`, most likely because the robot was placed off that pose.

1. `cp path.field_s.jerryio.txt path.jerryio.txt`. It starts at (-24, 24) facing +x.
2. Place it carefully, run autonomous with plain `tune run`.
3. The `[LiDAR] frames:` line every 5 s should show mostly `PUBLISHED`. If it's still `HEADING_WRONG`, record the same run (see "Recording LiDAR") and replay it as in step 2.

**2. Replay drive.** Tunes the gates, `LIDAR_GATE_MIN_STATIC` (kept at 30, the bench suggested 66), the thresholds and the relocalization.

1. Path file `path.field_s_left`, or a 1 to 2 min auton. Have people walk near the field.
2. Record it with `--label drive --seconds 120` and the start pose (-24, -24, 0).
3. Replay:

   ```
   L=$(ls -td ~/Robot-Core-ekf/jetson-nano/logs/ekf/ekf_* | head -1)
   A=$(ls -td ~/runs/drive_A_* | head -1); B=$(ls -td ~/runs/drive_B_* | head -1)
   lidar_bench replay --ekf-log $L --csv ~/runs/replay.csv $A $B
   ```

4. Read the outcome counts, the correction size on passing frames and the longest stretch with no passing frame. Change one constant group, build, and replay again. No new recording needed.

**3. LiDAR on from more starts, NIS.**

1. Run paths from starts other than (-24, -24) with plain `tune run`.
2. After each: `cd ~/Robot-Core-ekf/jetson-nano && ./build/ekf_replay $L`. It prints the ICP NIS and its consistent band.
3. The last run was 2.02 against 2.63 to 3.39, slightly underconfident. If it stays under the band lower `LIDAR_COV_FLOOR_XY_IN` (0.35) and `LIDAR_COV_FLOOR_RAD` (0.012) a little. Over the band raise them. Keep `FULL_EKF_ICP_MIN_*` at or below those floors.

**4. Odometry-only comparison.** Run the same paths with `ROBOTCORE_LIDAR_OFF=1 tune run` and compare the `[PATH]` lines with the LiDAR-on runs.

**5. Recovery mid-run.** During a path, push the robot a few inches or turn it by hand. LiDAR should pull it back within about a second. Tune `FULL_EKF_RECOVERY_*` and `LIDAR_RECOVERY_*` if it doesn't, or if the pose jumps with no push.

**6. Pose reset at auton start.** Every autonomous resets the pose to the path's start pose, which throws away what LiDAR knew. Needs a code change first (skip or soften the reset when LiDAR is healthy).

**7. Venue walls.** At an event field record 3 or more still taped poses (`--label robot_<x>_<y> --seconds 10`, robot not moving, no `tune run` needed) and run `lidar_bench icp ~/runs/robot_*`. Its wall offsets go into `config/field_overrides/<venue>.yaml` and `LIDAR_STATIC_VENUE_FILE`.

## Part 2: tuning the 24 in bot

Do the steps in order. Each one uses the values from the ones before it.

### 0. Per-robot constants

Each file in `shared/include/config/constants/` holds both robots' values: the 15 in bot's in each `#if defined(ROBOT_15IN)` block and the 24 in bot's in its `#else`, a copy of the 15 in bot's until tuned. Every value below goes into the `#else` side, and the comments copied with the 15 in bot's values describe the 15 in bot's measurements, not the 24 in bot's.

Pick the robot once on each side, both remember it:

- Nano: in `~/Robot-Core-ekf/jetson-nano` run `cmake -S . -B build -DROBOTCORE_ROBOT=24` once. The build folder keeps it, so `tune build` builds for the 24 in bot after that.
- Brain: `cd v5-brain && pros make ROBOT=24` once. It saves the choice in `v5-brain/.robot`, so a later `pros mu` builds for the same robot. Switching robots deletes the old objects by itself.

### 1. Measure the robot

Laptop only, from CAD or a ruler. Some of these are measured again later and some aren't:

| Value | Measured later? | Why it's needed now |
|---|---|---|
| `DRIVE_WHEEL_DIAMETER_INCHES`, `DRIVE_GEAR_RATIO` | no | every fit turns motor angle into inches with them |
| `PARALLEL_TRACKING_WHEEL_DIAMETER`, `_BACK`, `PERPENDICULAR_TRACKING_WHEEL_DIAMETER` | no, `tune wheels` only checks them | same, a wrong diameter scales every distance and every later fit |
| `LIDAR_FOOTPRINT_*` (front, rear, left, right from the tracking center) | no | drops the robot's own returns |
| `LIDAR_0_HEIGHT_IN`, `LIDAR_1_HEIGHT_IN` (scan plane height) | no, `lidar_bench height` only checks it | picks the map slice ICP matches against |
| `TRACK_WIDTH`, `PARALLEL_TRACKING_WHEEL_OFFSET`, `PERPENDICULAR_TRACKING_WHEEL_OFFSET` | yes, step 4 | the EKF uses them until step 4. A fit far off the ruler value means a wheel sign or diameter is wrong |
| `LIDAR_n_X_IN`, `LIDAR_n_Y_IN`, `LIDAR_n_PSI_RAD` | yes, step 12 | only the first mask check uses them. The spin fit finds the mount even 11 in and 50 deg off, so a rough guess is fine |

Also: the drive type (X drive and H drive have their own sections, see [X_DRIVE.md](X_DRIVE.md)), ports, and the mechanism limits and gear ratios (`CASCADE_*`, `TOGGLE_*`, `CLAW_*`).

### 2. Nano setup

Switch on **disabled** for all of this.

1. On the Nano, list the serial devices:

   ```
   ls -l /dev/serial/by-id/
   ```

2. Brain link: set `NANO_LINK_DEVICE` to the brain's user port. That's the `...V5...-if02` entry in that list, so use its by-id path or the `/dev/ttyACM*` it points to. `NANO_LINK_BY_ID_MATCH` is only the fallback when that port can't be reopened, and it only needs changing if the brain's name doesn't contain `V5`.
3. LiDAR ports: set `LIDAR_0_DEVICE` and `LIDAR_1_DEVICE` to the two `usb-Silicon_Labs_CP2102N...` paths. Use by-id, not by-path, by-path changes with the USB port.
4. Run `lidar_bench which`. It prints each C1's serial. Set `LIDAR_0_SERIAL` and `LIDAR_1_SERIAL`. Unplug one C1 and run it again to see which is which on the robot.
5. Build, then `tune run` with the robot still for 10 s and Ctrl+C. Both C1s should print `scan started`, `first SDK batch` and `first revolution sync observed` with their serial, and no `unexpected sensor serial` or stale warnings. ICP rejects every frame on the tiles with no walls, that's expected.

### 3. Odometry checks

Switch on **disabled**, no `tune run` (these read the sensors themselves).

1. Wheels: `tune wheels`. Push the robot forward 24 in along a tile, then sideways, then turn it. Each tracking wheel and drive side should count the right way and about 24 in. Fix a sign or diameter before going on. Ctrl+C.
2. IMU scale: put the robot on a tape mark, run `tune turns`, turn the robot by hand 5 whole turns, put it back on the mark, Ctrl+C. The total against 1800 deg gives `NANO_IMU_HEADING_SCALE`. Do it once each way.

### 4. Track width and wheel offsets (`spin` routine)

1. Robot in the middle of the tiles. Arm `spin`, run it (see "Running a tuning routine").
2. `tune fit spin`. It prints `TRACK_WIDTH`, `PARALLEL_TRACKING_WHEEL_OFFSET` and `PERPENDICULAR_TRACKING_WHEEL_OFFSET`.
3. Run it again. If the two fits agree put them in, build.

### 5. IMU noise (`imu_still` routine)

Redo this if the 24 in bot has a different BNO085 unit or mount.

1. Robot on the tiles where nothing will bump it. Arm `imu_still`, run it. It holds still for 10 min (`TUNING_IMU_STILL_SEC`), the switch stays on enabled the whole time.
2. `tune fit imu_still`. It prints `ODOM_EKF_IMU_NOISE_DENSITY` and `ODOM_EKF_IMU_BIAS_SIGMA`.

### 6. Tracking wheel noise (`tracking_repeat` routine)

1. Tape a mark at the robot's front edge, 5 ft of tiles in front of it. Arm `tracking_repeat`, run it. It drives 5 straight legs out and back.
2. Measure how far the front edge ended from the mark along the drive direction, + if ahead, - if behind.
3. `tune fit tracking_repeat 0.4` with that distance in place of 0.4. It prints `ODOM_EKF_TRACKING_SIGMA_*`.
4. Do 3 runs and use the rms of the 3 fits.

### 7. Drive wheel noise (`ime_slip` routine)

1. Room in front and behind. Arm `ime_slip`, run it. It drives voltage steps.
2. `tune fit ime_slip`. It prints `ODOM_EKF_IME_SIGMA_*`.

### 8. Latency (`latency` routine)

1. Arm `latency`, run it. It times voltage steps to the first wheel movement.
2. `tune fit latency`. It prints `EKF_POSE_MAX_AGE_US` and `EKF_STALE_US`.

### 9. Motor model (`motor_step` routine)

1. Room in front, the full 8 tiles if you can. Arm `motor_step`, run it. It drives straight voltage steps.
2. `tune fit motor_step`. It prints `MPC_MOTOR_A`, `MPC_MOTOR_B` and `MPC_MOTOR_FRICTION_V`.
3. Set `MPC_REF_WHEEL_TOP_RAD_S` to the top wheel speed the fit gives at 12 V, and `MPC_OMEGA_WHEEL_MAX` a little above it. Build. The fit prints `top wheel speed at 12 V` at the end of its summary line. The steps stop short of 12 V, so that number is the model's extrapolation.

### 10. MPC and auton moves

The test paths are in `common-utils/paths/unit_tests/` (fwd_rev, stop_go, gradual and sharp curves). Copy one to the Nano as `~/Robot-Core-ekf/jetson-nano/path.jerryio.txt`, put the robot on its start pose and run autonomous. Read the `[PATH]` and `[TURN]` lines after each run. Start from the 15 in bot's values. The 24 in bot is heavier, so expect lower accelerations.

1. `MPC_COMMAND_DELAY`: run the same path at 0.08, 0.10 and 0.12, 3 runs each, keep the lowest rms off path. The 15 in bot kept 0.10.
2. `MPC_A_MAX`: raise it until the robot lags the reference or slides on starts and stops.
3. `MPC_A_LAT_MAX`: on the curves, lower it if the robot slides wide.
4. `MPC_SLIP_*` and `MPC_SLIDE_LAG_*`: from tight S runs, forward and backward, left and right turns. The 15 in bot slid about 5 times as far in forward left turns as in right ones, so fit each direction on its own. Drive the S and its mirror, 4 or more runs, then `tune fit slip`. It fits the newest 4 runs with turns, or give the run folders after it. It prints the slips and lag for each direction, plus the spread between runs. `--rate` also fits `MPC_SLIP_RATE_*`. The 15 in bot runs fit lags of 0.07 to 0.13 s, but it kept lower lags because the higher ones made it turn past the path, see the comments in the constants.
5. Cost weights `MPC_P_*`, `MPC_Q_U` and the end multipliers, see MPC_DOCS.md.
6. Turns: set `routine.cpp` to `turnBy(90)`, `turnBy(-90)`, `turnBy(180)`, `turnBy(360)` with `wait(1000)` between, and tune `AUTON_TURN_OMEGA_MAX`, `AUTON_TURN_ALPHA_MAX` and `AUTON_TURN_FRICTION_V`. Each `[TURN]` line gives the end error, how far it went past and how often it crossed the target.
7. Path end settle: the `PATH_SETTLE_*` group, from the `short` and `right` numbers in the `[PATH]` line.
8. Optional check: `return {step::measureTrackWidth(10)};` prints the track width from the drive. It should agree with step 4.

Put `routine.cpp` back to `return {};` after.

### 11. LiDAR on the tiles

Robot in the middle of the tiles, nothing within 3 ft of either C1. Switch on **disabled**, no `tune run`.

1. **Mask:** record 30 s while someone moves every mechanism through its full range:

   ```
   lidar_record --label self --on-robot --seconds 30
   A=$(ls -td ~/runs/self_A_* | head -1); B=$(ls -td ~/runs/self_B_* | head -1)
   lidar_bench mask $A $B
   ```

   Add the masks it lists to `LIDAR_0_MASKS_DEG` and `LIDAR_1_MASKS_DEG`. Pass the masks already in lidarConstants.hpp with `--masks-deg` and `--masks-deg-1` so it lists only the new ones. A box of returns just outside the footprint is a robot part, grow `LIDAR_FOOTPRINT_*` instead.
2. **Bench tests:** bearing, icp, converge, timing and voxel, from taped pose runs (ROBOT_TUNING.md tiles step 3). These tune the C1s more than the robot, so the 15 in bot's values are a good start. Do timing on the 24 in bot's Nano at least, its load may differ.
3. **Tilt** as in Part 1.

### 12. LiDAR on the field

Clear the game objects.

**1. Mounts (spin).**

1. Set `routine.cpp` to 8 rounds of `step::turnBy(45), step::wait(2000)`, build.
2. Robot on a seam crossing, squared to a wall. Record with `--label spin --seconds 40` and that pose, run autonomous with `ROBOTCORE_LIDAR_OFF=1 tune run` (see "Recording LiDAR").
3. Fit:

   ```
   L=$(ls -td ~/Robot-Core-ekf/jetson-nano/logs/ekf/ekf_* | head -1)
   A=$(ls -td ~/runs/spin_A_* | head -1); B=$(ls -td ~/runs/spin_B_* | head -1)
   lidar_bench spin --ekf-log $L $A $B
   ```

4. Put both mounts into lidarConstants.hpp. Redo it if it warns (under 270 deg covered, under 6 stops, or fit rms over 0.5 in or 0.5 deg).
5. Redo the mask (step 11.1) with the real mounts and set `LIDAR_R_MIN_IN` from it.

**2. Cross and height.** At 3 or more seam crossings, robot still, switch on **disabled**, no `tune run`:

```
lidar_record --label robot_m24_m24 --seconds 10 --set robot_pose=1 --set x_in=-24 --set y_in=-24 --set theta_deg=0
```

Then `lidar_bench cross ~/runs/robot_*` and `lidar_bench height ~/runs/robot_*`. A gap between the sensors that stays the same at every pose means a mount is off, redo the spin.

**3. Latency.**

1. `routine.cpp`: `return {step::wait(1000), step::turnBy(360), step::wait(1000), step::turnBy(-360)};`, build.
2. Record with `--label robot_spin --seconds 90`, run with `ROBOTCORE_LIDAR_OFF=1 tune run`.
3. `lidar_bench latency --ekf-log $L $A $B` with `A` and `B` from `robot_spin_*`. A positive shift goes into `LIDAR_0_LATENCY_US` and `LIDAR_1_LATENCY_US`. The 15 in bot fit 5900 us.

**4. Replay drive** as in Part 1 field step 2.

**5. LiDAR on for real.** Put `routine.cpp` back to `return {};`, build, run paths with plain `tune run`, check the NIS with `ekf_replay` as in Part 1 field step 3 and set `LIDAR_COV_FLOOR_*`.

**6. `FULL_EKF_Q_EXTRA_*`.** Arm `fwd_rev_stop_go` and run it with LiDAR on. Copy its log folder to a laptop and run `ekf_sweep` on it, pick the setting where the NIS is in the band.

**7. Recovery** as in Part 1 field step 5.

## Things that tripped us up on the 15 in bot

- Autonomous only runs while the switch is held on enabled. Flipping it straight back stops the robot.
- Nothing is logged while the robot is disabled or in driver control.
- A wrong start heading makes LiDAR reject every frame. Double check the heading convention.
- Plain `scp` of the 30 MB binary over WiFi sometimes drops. `tar czf - MPCController | ssh jetson-wifi 'cd ~/Robot-Core-ekf/jetson-nano/build && tar xzf -'` works better.
- `tune build` on the Nano can run out of memory and reboot it. Close other programs first.
