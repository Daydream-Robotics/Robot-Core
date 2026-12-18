## Where it runs
The MPC runs entirely on the Nano. The brain is only an I/O server on the serial link (see SERIAL_PROTOCOL.md): every 10 ms it sends `STATE` (drive group speeds, battery voltage, status bits) and applies the Nano's `COMMAND`.

Each 20 ms (`MPC_SAMPLE_PERIOD`) during an enabled autonomous period, `Autonomous::run()` (jetson-nano/src/autonomous/autonomous.cpp) steps the `PathFollower`, which:
1. reads the latest `SerialLink::Sample` and the robot pose from `EkfLoop::latestPose()` (passed in as `ekfLoop.poseSource()` in jetson-nano/src/main.cpp)
2. converts the drive group speeds from motor output shaft to wheel (`× DRIVE_GEAR_RATIO`)
3. predicts the wheel speeds and pose to when the command will apply (`MotionController::predict()`): the speeds are as old as the sample, the pose is as old as its `main_ekf_` stamp (`DriveState::poseAge`), and the command goes out with the brain's next state, `MPC_COMMAND_DELAY` later. The MPC does this with its motor model and the voltage it last sent
4. finds the closest point on the path, searching at most `PATH_SEARCH_AHEAD` past the last progress
5. calls the motion controller (`MPC`: reference from the velocity profile + solve)
6. sends the left/right voltages as `GroupMode::VOLTAGE` commands

Outside autonomous, or without a pose, it sends `STOP`. A failed solve sends 0 V for that step.

Each path runs forwards or in reverse from the JerryIO file: when a path's start heading (where the robot faces) points more than 90° away from its direction of travel, the robot backs along it (`PathFlag::REVERSE`).

If the brain's `STATE` stops (link dropout), the Nano holds the drive and keeps its progress, then carries on with the same path when the link is back. Only a `STATE` saying autonomous is over (disabled, or not autonomous) ends the routine; the next autonomous starts again from the first path.

Path following is split like on the brain: `PathFollower` (jetson-nano/src/motion/pathFollower.cpp) tracks progress along the path and sends the commands, and any `MotionController` computes them. `MPCController` is the only one on the Nano. To try another controller, implement `MotionController::compute()` (and optionally `predict()`) and pass it to the `PathFollower` in main.cpp.

## Reference
`MPCReference::build()` (jetson-nano/src/motion/control/mpcReference.cpp) gives the MPC its F+1 target poses each step.

**Speed profile, planned when a path starts and again after a reset** (`VelocityProfile`, jetson-nano/src/motion/control/velocityProfile.cpp):
1. Cap each path sample at the fastest the robot can go there: every motor group under `MPC_REF_WHEEL_FRAC` of its 12 V top speed (including the turn the heading needs), and sideways accel `v² · curvature` under `MPC_A_LAT_MAX`. The JerryIO speed column is not used.
2. Braking pass, from the end at 0: slow enough everywhere to brake at `MPC_A_MAX` for every corner ahead and the stop at the end.
3. Acceleration pass, from the robot's speed along the path: speed up no faster than `MPC_A_MAX`, or what the motor model allows near top speed.
4. Time stamps from distance over the average speed.

**Trajectory clock** (`m_tau`): stage i is the path pose where the profile is at clock + i·`MPC_SAMPLE_PERIOD`. Each step the clock moves forward one sample period, except:
- if the robot is behind and the plan's speed is more than `MPC_REF_REPLAN_DV` above its measured speed (after a hit or being pinned), the profile is replanned from the robot's position and speed (`VelocityProfile::replanFrom()`) and the clock moves to the robot
- if the robot is more than `MPC_REF_MAX_LAG_IN` behind, the clock moves back so the plan is that far ahead
- if the robot is ahead of the plan, the clock moves up to the robot

Each new path is planned from the robot's speed along that path's direction of travel, 0 if it is moving the other way, so a reverse leg doesn't start as if the robot were already backing up. After a reset in the middle of a path (drive stopped for pose or link loss, or a brain watchdog), the profile is planned again from the robot's place on the path at that speed, and the clock starts there. Headings are rate-limited so the reference doesn't ask for an infeasible turn rate.

The MPC's feedforward voltage for each reference stage is the voltage that moves the wheels from that stage's reference speed to the next one's in one step (from the exact discrete motor model).

The battery limit is the battery voltage the brain measures under load (`STATE.battery_mV`), which already includes sag, so there is no internal-resistance or current term.

## Frame
- +x forward, +y left
- heading 0 along +y, 90° (π/2) along +x, so it increases turning from +y toward +x
- angles are in radians in code

This is JerryIO's frame, so the Nano loads JerryIO paths as they are (field centre origin, cm converted to in) and the file's start heading is used directly. The pose source must use the same frame. For a diff drive the MPC model is `x' = v sinθ`, `y' = v cosθ`, `θ' = r(ω_L − ω_R)/L`.

## Drivetrains
The MPC runs a diff drive, an X-drive or an H-drive. `RobotDrive` in shared/include/config/robotDrive.hpp picks which one this robot is. It sets the MPC the Nano builds (`MPC` in mpc.hpp), the drive groups in the brain link config, and how the path follower reads and commands the drive. The brain and the Nano must be rebuilt together after changing it.

Each drivetrain is described in shared/include/mpc/drivetrain.hpp (namespace `kinematics`) by its motor groups and two matrices: G gives each group's wheel speed from the robot's motion (forward, left, counterclockwise turn), and K gives the robot's motion from the group speeds. The controller and reference builder are generic over them.

| Drive | Groups (link slot order) | Constants |
|---|---|---|
| `kinematics::DiffDrive` | L, R | `[ROBOT DIMS]` in driveConstants.hpp, `MPC_MOTOR_A/B` in mpcConstants.hpp |
| `kinematics::XDrive` | FL, FR, BL, BR | `[MPC X DRIVE]` in mpcConstants.hpp |
| `kinematics::HDrive` | L, R, strafe | `[MPC H DRIVE]` in mpcConstants.hpp |

A motor group is the set of motors that always gets the same voltage, so a 3-motor side is one group. Drive motor ports are in shared/include/config/constants/driveConstants.hpp and mechanism ports in mechanismConstants.hpp, the 24 in bot's in the #else of its ROBOT_15IN blocks. The X and H drive ports, geometry and motor constants are placeholders until those robots are built. X and H drives can use `Params::heading = HeadingMode::HOLD` to keep their starting heading instead of facing along the path. Positive group voltage must drive each group its positive way: forward on every X wheel and H side, left on the H strafe wheel.

## Steps
All MPC constants are in shared/include/config/constants/mpcConstants.hpp (horizons, sample period, motor model, reference limits, cost weights, voltage/field/speed limits), and the drive geometry in the `[ROBOT DIMS]` section of driveConstants.hpp (DRIVE_WHEEL_DIAMETER_INCHES, TRACK_WIDTH, DRIVE_GEAR_RATIO). `MPCController::Params()` builds the controller from them.

1. Get the motor model: run the `motor_step` tuning routine, then `tune fit motor_step` (ekf_calib, common-utils/ekf/ekfCalib.cpp) and set MPC_MOTOR_A, MPC_MOTOR_B and MPC_MOTOR_FRICTION_V from what it prints. Steps in docs/TUNING_HANDOFF.md, Part 2 step 9. The fit is `w' = -a w + b (u - f sign(u))` after a dead time it also searches. If it warns a value is at the edge of its search, raise that limit and fit again. The MPC applies friction as `f * tanh(w / MPC_MOTOR_FRICTION_SMOOTH_RAD_S)`, so it also slows the wheels while they coast at 0 V, which the fit doesn't model
2. Check DRIVE_WHEEL_DIAMETER_INCHES, TRACK_WIDTH and DRIVE_GEAR_RATIO
3. If wanted change MPC_P_X, MPC_P_Y, MPC_P_THETA, MPC_Q_U, MPC_Q_ZERO_MULT, MPC_Q_FINAL_MULT, MPC_P_FINAL_MULT, MPC_DELTA_U_MAX, MPC_DELTA_U_MIN, and the reference limits MPC_A_MAX, MPC_A_LAT_MAX, MPC_REF_MAX_LAG_IN, MPC_REF_REPLAN_DV (tuning steps below)
4. Pose source: done (#191). jetson-nano/src/main.cpp passes `ekfLoop.poseSource()` to the `PathFollower`, which returns `main_ekf_`'s pose (frame above), see State input below
5. read over jetson-nano/README.md to set up the Nano, copy over jetson-nano/ and shared/ (or clone the repo there) and build
6. set the link and path file in shared/include/config/constants/nanoConstants.hpp, then run `./build/MPCController` on the Nano
7. the brain starts its SerialLink in `initialize()` and hands the drive to the Nano in `autonomous()`; the Nano drives during autonomous

The brain and the Nano must be built from the same shared/ folder (packet layouts and the built-in link config). Changing only the `[MPC]` constants needs just the Nano rebuilt.

## State input (#191)
- Pose: `main_ekf_`'s newest pose from `EkfLoop::latestPose()`, which gets it from `EkfLoop::mainPose()` (the health check) and checks its age. The EKFs step once per link sample (100 Hz), as soon as it arrives, and the MPC runs at 50 Hz, so each MPC step uses the newest estimate, normally 10–20 ms old (link latency, plus up to 10 ms since the last sample). `latestPose()` returns the pose with its stamp, and `predict()` moves it forward over that age (`DriveState::poseAge`, at most 50 ms) with the wheel speeds before the command delay. When the age is over `EKF_POSE_MAX_AGE_US` a warning is printed, at most once per `EKF_POSE_AGE_WARN_US`, with how many steps were over since the last one.
- Unhealthy EKF (not started, link down, no sample or no `main_ekf_` update for `EKF_STALE_US`, or `odom_ekf_` applied no measurement for more than `EKF_PREDICT_ONLY_MAX_CYCLES` cycles in a row): no pose, so the MPC stops the drive.
- Wheel speeds: the MPC uses the brain's `omegaRadS` (times each group's gear ratio), not `odom_ekf_`'s `twist()`.
  - The state has one speed per drive group. `twist()` only gives `(v, ω)`, which can't give those on the H and X drives (no `vy`).
  - The motor model is about wheel speed, which differs from ground speed when the wheels slip.
  - `twist()` adds filter lag on top of the delay that `drive.age` already covers.
  - `EkfLoop::odomTwist()` stays in for comparing against `omegaRadS` during #193.


## Tuning:
### MPC_DELTA_U_MAX and MPC_DELTA_U_MIN (Slew Rate Limits) (V/step):
- If too high: The motors will receive instant $12\text{V}$ spikes on acceleration, causing the wheels to spin out, slip on the tiles, and draw excessive battery current.
- If too low: The robot will feel sluggish, taking too long to speed up or slow down.
- Tuning Policy: Start at $\pm 4.0\text{V}$. If you notice wheel slippage on startup or during hard turns, decrease this value to 3 or 2.5.

### MPC_Q_U (Control Input Voltage Penalty)
This is the penalty weight of change in control input.
- If too low: The robot handles path variations aggressively, but the wheels may oscillate violently because it costs the optimizer virtually nothing to swing from $+12\text{ V}$ to $-12\text{ V}$.
- If too high: The robot drives very smoothly but turns wide on corners and fails to correct small errors because it values maintaining constant voltage over tracking precision.
- Tuning Policy: Start at 0.01 and vary based on conditions above

### MPC_P_Y
- Start with pY = 15.0: If during straight runs the robot drifts laterally or ignores path displacement, increase pY by 5.

### MPC_P_THETA
- Start with p_theta = 100.0 If the robot tracks straight lines perfectly but cuts corners on sharp turns, increase by 50

### MPC_A_LAT_MAX (corner grip, in/s²)
Sets corner speed: the profile keeps `v² · curvature` under it.
- If the robot slides wide or overshoots in corners, lower it by 10.
- If it crawls through gentle curves while the wheels clearly have grip to spare, raise it by 10.
- Start at 80.

### MPC_A_MAX (reference accel and decel, in/s²)
- If the drive spends a lot of time at ±12 V (brownouts, wheel spin on starts), lower it by 10.
- If it is slow off the line and the voltage rarely reaches 12 V, raise it by 10.
- Start at 85.

### MPC_REF_MAX_LAG_IN (how far the plan may run ahead of a lagging robot, in)
- If the robot lunges or swings off the path when it gets free after a hit, lower it.
- If it settles behind the plan and finishes paths slowly, raise it a little.
- Start at 1.0.

### MPC_REF_REPLAN_DV (speed gap that replans, in/s)
- If the robot still surges after being pinned or slowed hard, lower it so the plan restarts from its real speed sooner.
- If the plan replans during normal driving (the reference keeps restarting its ramp), raise it.
- Start at 15.
