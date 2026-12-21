#pragma once

#include "config/constants/robotSelect.hpp"

#include <cstddef>

// the #else of each ROBOT_15IN block holds the 24 in bot's values

/* - - - - - - - - - - - - - - [ODOMETRY] - - - - - - - - - - - - - - */

#if defined(ROBOT_15IN)
// MCL distance sensors
constexpr int FRONT_DISTANCE_PORT = 22;
constexpr int LEFT_DISTANCE_PORT = 22;
constexpr int BACK_DISTANCE_PORT = 22;
constexpr int RIGHT_DISTANCE_PORT = 22;
#else
// MCL distance sensors
constexpr int FRONT_DISTANCE_PORT = 22;
constexpr int LEFT_DISTANCE_PORT = 22;
constexpr int BACK_DISTANCE_PORT = 22;
constexpr int RIGHT_DISTANCE_PORT = 22;
#endif

#if defined(ROBOT_15IN)
// tracking wheel ports, negative = reversed. set the signs so the parallel wheel counts up driving forward (+Y at
// heading 0) and the perpendicular wheel counts up moving right (+X at heading 0)
constexpr int PARALLEL_TRACKING_WHEEL_PORT = 6; // the wheel that rolls when the robot drives forward
constexpr int PERPENDICULAR_TRACKING_WHEEL_PORT = -5; // the wheel that rolls when the robot moves sideways
// diameter of tracking wheels in inches
constexpr double PARALLEL_TRACKING_WHEEL_DIAMETER = 2.0086; // rolling forward, new wheel, 3 forward pushes along 96 in read 96.39 in at 2.0167 (15 in bot 2026-12-14)
constexpr double PARALLEL_TRACKING_WHEEL_DIAMETER_BACK = 1.9840; // rolling backward, pushes read 0.94% more backward than forward, 3 tracking_repeat runs at 1.9820 read +0.10, -0.47, -0.54 in off the closure, mean 0.10% of the back travel too far forward (15 in bot 2026-12-14)
constexpr double PERPENDICULAR_TRACKING_WHEEL_DIAMETER = 2.0104; // 2 sideways pushes along 96 in read 97.54 in at 2.0425 (15 in bot 2026-12-14)

// distance from tracking center to wheels
constexpr double PARALLEL_TRACKING_WHEEL_OFFSET = -0.15; // positive is to the right of tracking center, spin fit (CW -0.02, CCW -0.28, 15 in bot 2026-12-14)
constexpr double PERPENDICULAR_TRACKING_WHEEL_OFFSET = 4.43; // positive is behind tracking center, spin fit (CW 4.21, CCW 4.66, 15 in bot 2026-12-14)
#else
// tracking wheel ports, negative = reversed. set the signs so the parallel wheel counts up driving forward (+Y at
// heading 0) and the perpendicular wheel counts up moving right (+X at heading 0)
constexpr int PARALLEL_TRACKING_WHEEL_PORT = 5; // the wheel that rolls when the robot drives forward (24 in bot 2026-12-19, sign checked with tune wheels)
constexpr int PERPENDICULAR_TRACKING_WHEEL_PORT = -19; // the wheel that rolls when the robot moves sideways (24 in bot 2026-12-19, sign checked with tune wheels, the first spin fit put it in front with 19)
// diameter of tracking wheels in inches
constexpr double PARALLEL_TRACKING_WHEEL_DIAMETER = 1.9870; // rolling forward, after the remount 2 forward pushes along 72 in read 71.52 and 71.28 in at 1.9704 (24 in bot 2026-12-20)
constexpr double PARALLEL_TRACKING_WHEEL_DIAMETER_BACK = 1.9934; // rolling backward, after the remount 2 backward pushes along 72 in read 71.79 and 71.81 in at 1.9724 giving 1.9779, then 3 tracking_repeat runs at 1.9779 read the back travel 0.65%, 0.71%, 0.98% short when driven, mean 0.78% (24 in bot 2026-12-20)
constexpr double PERPENDICULAR_TRACKING_WHEEL_DIAMETER = 2.0303; // 2 sideways pushes along 72 in read 71.17 and 71.42 in at 2.0104 (24 in bot 2026-12-20)

// distance from tracking center to wheels
constexpr double PARALLEL_TRACKING_WHEEL_OFFSET = 0.22; // positive is to the right of tracking center, after the remount mean of 2 spin fits (0.211 and 0.226, CW 0.27 and 0.31, CCW 0.15 and 0.14, 24 in bot 2026-12-20)
constexpr double PERPENDICULAR_TRACKING_WHEEL_OFFSET = 5.13; // positive is behind tracking center, after the remount mean of 2 spin fits (5.108 and 5.142, 24 in bot 2026-12-20)
#endif

/* - - - - - - - - - - - - - - [NANO IMU] - - - - - - - - - - - - - - */
// BNO085 on the Nano's I2C bus (jetson-nano/src/localization/imu/bno085.cpp)

constexpr int NANO_IMU_RATE_HZ = 100; // game rotation vector report rate requested from the chip (Hz)
constexpr double NANO_IMU_HISTORY_SEC = 1.0; // how far back headingIncrement() can look (s)

#if defined(ROBOT_15IN)
constexpr double NANO_IMU_HEADING_SCALE = 1.00396; // each heading change is multiplied by this, true turn / IMU turn from imu_turns (13 turns CW 1.00412, 12 turns CCW 1.00381, 15 in bot 2026-12-13)
constexpr const char* NANO_IMU_I2C_DEVICE = "/dev/i2c-1"; // I2C bus the BNO085 is on, header pins 3 and 5 on the Jetson Nano
#else
constexpr double NANO_IMU_HEADING_SCALE = 1.0072; // each heading change is multiplied by this. LiDAR against the IMU at 1.0010 (24 in bot 2026-12-19): two 360 deg spins up to 483 deg/s 1.0065 each way, 3 laps CCW and CW 1.0059. imu_turns by hand had said 1.0010 (CW 1.00144, CCW 1.00056)
constexpr const char* NANO_IMU_I2C_DEVICE = "/dev/i2c-7"; // I2C bus the BNO085 is on, header pins 3 and 5 on the Orin Nano dev kit, check with sudo i2cdetect -y -r 7
#endif

constexpr int NANO_IMU_MAX_READ_ERRORS = 10; // consecutive read errors before recover()
constexpr int NANO_IMU_RESET_ATTEMPTS = 3; // chip resets tried in a row by recover() before giving up until the next error streak
constexpr int NANO_IMU_POLL_HZ = 400; // how often the read thread checks for a packet, sample times are good to about half of 1 / this
constexpr int NANO_IMU_REPORT_TIMEOUT_MS = 200; // no heading report for this long means the chip is stuck, so recover()
constexpr std::size_t NANO_IMU_SYNC_WINDOW = 100; // heading reports the clock sync fits over, 1 s at 100 Hz
constexpr std::size_t NANO_IMU_SYNC_MIN_SAMPLES = 10; // reports before the clock sync is used, until then each report keeps its poll-period guess, held to at most its read time
constexpr int NANO_IMU_MAX_EXTRAPOLATE_US = 15000; // minimum extrapolation window past the newest sample (us), thetaAt() scales it up for a slower rateHz or pollHz
constexpr double NANO_IMU_MIN_EXTRAPOLATE_SPAN = 0.5; // shortest span thetaAt() takes the extrapolation rate over, in report periods. closer samples would multiply a tiny step many times
#if defined(ROBOT_15IN)
constexpr unsigned NANO_IMU_ACCURACY_TRUSTED = 2; // report accuracy needed for valid data (0 unreliable, 1 low, 2 medium, 3 high)
#else
// the 24 in bot's BNO085 dropped to low accuracy for 1 to 4 reports at a time in fast loop turns, and every dropped report
// lost its turn (about 7 deg in one corner of a clockwise loop, 2026-12-19), so low accuracy is trusted here
constexpr unsigned NANO_IMU_ACCURACY_TRUSTED = 1; // report accuracy needed for valid data (0 unreliable, 1 low, 2 medium, 3 high)
#endif
constexpr bool NANO_IMU_SAVE_CALIBRATION = true; // save the chip's calibration to its own flash once it's trusted
constexpr int NANO_IMU_SAVE_ATTEMPTS = 3; // calibration saves tried per run before giving up
constexpr int NANO_IMU_SAVE_RETRY_S = 10; // wait between calibration save attempts (s)
constexpr int NANO_IMU_DRAIN_MAX_PACKETS = 32; // most queued packets read and dropped before a soft reset
constexpr int NANO_IMU_RESET_SETTLE_MS = 50; // wait after sending the soft reset before looking for its reset complete (ms), the first boot's reset complete answered the wait before the reset ran and the calibration setup and save then failed (2026-12-15)

/* - - - - - - - - - - - - - - [ODOM EKF] - - - - - - - - - - - - - - */
// starting values from the EKF design doc, tune with robot logs (jetson-nano/src/localization/ekf/odomEkf.cpp)

// process noise, how fast the velocities can change between cycles
#if defined(ROBOT_15IN)
constexpr double ODOM_EKF_ACCEL_SIGMA = 600.0; // linear acceleration std dev (in/s^2)
#else
constexpr double ODOM_EKF_ACCEL_SIGMA = 3000.0; // linear acceleration std dev (in/s^2), at 600 the 24 in bot's sideways slides in sharp_curves' tight turns broke the row gate, 77 perpendicular wheel rows were rejected and the run ended about 12 in left of where main_ekf_ put it. replayed at 1500 / 3000 / 6000 it rejected 21 / 1 / 0 and ended 3.6 / 12.9 / 14.4 in left (2026-12-19)
#endif
constexpr double ODOM_EKF_ANG_ACCEL_SIGMA = 200.0; // angular acceleration std dev (rad/s^2)
constexpr double ODOM_EKF_OMEGA_DECAY_SEC = 0.1; // time constant omega decays toward 0 with when no accepted row depended on it the cycle before (s)
constexpr double ODOM_EKF_MAX_DT = 0.1; // longer gap between cycles or since last step is a link stall (s), velocity uncertainty is reopened

#if defined(ROBOT_15IN)
// measurement noise per row, sigma = SIGMA_PER_IN * |ds| + FLOOR (+ IME turn term)
constexpr double ODOM_EKF_TRACKING_SIGMA_PER_IN = 0.026; // tracking wheel error per inch of travel, rms of 3 tracking_repeat fits 0.0045, 0.0289, 0.0337 with the split forward and back diameters (15 in bot 2026-12-14)
constexpr double ODOM_EKF_TRACKING_SIGMA_FLOOR = 0.001; // tracking wheel error when still (in), rms of 3 tracking_repeat fits 0.00072, 0.00094, 0.00132 (15 in bot 2026-12-14)
constexpr double ODOM_EKF_PERP_SIGMA_PER_LAT_ACCEL = 0.0; // extra perpendicular wheel error per in/s^2 of sideways accel |forward speed * turn rate|, times dt (s), for a wheel that misses the robot's slide in turns, 0 for none
constexpr double ODOM_EKF_IME_SIGMA_PER_IN = 0.077; // drive IME error per inch of travel, drive wheels slip, ime_slip fit (15 in bot 2026-12-14)
constexpr double ODOM_EKF_IME_SIGMA_PER_OMEGA = 0.001; // extra IME error per rad/s of turn rate (in), wheel scrub in turns, ime_slip fit 0 kept small (15 in bot 2026-12-14)
constexpr double ODOM_EKF_IME_SIGMA_FLOOR = 0.0031; // drive IME error when still (in), ime_slip fit (15 in bot 2026-12-14)
constexpr double ODOM_EKF_IME_SIGMA_PER_ACCEL = 7.2e-5; // extra IME error per in/s^2 of forward acceleration (in), ime_slip fit (15 in bot 2026-12-14)
constexpr double ODOM_EKF_IMU_NOISE_DENSITY = 2.62901e-5; // IMU increment noise (rad/sqrt(s)), heading sigma = this * sqrt(dt), imu_still 718 s still (15 in bot 2026-12-14)
constexpr double ODOM_EKF_IMU_BIAS_SIGMA = 4.23439e-6; // IMU heading drift (rad/s), heading sigma += this * dt, imu_still Allan deviation bottom at 41 s (15 in bot 2026-12-14)
#else
// measurement noise per row, sigma = SIGMA_PER_IN * |ds| + FLOOR (+ IME turn term)
constexpr double ODOM_EKF_TRACKING_SIGMA_PER_IN = 0.038; // tracking wheel error per inch of travel. after the remount 3 tracking_repeat fits 0.136, 0.148, 0.206 at back diameter 1.9779 were mostly the back bias (errors -1.99, -2.17, -3.02 in), with it removed the closures are +0.40, +0.22, -0.63 in, rms 0.031 scaled by sqrt(3/2) for the fitted bias (24 in bot 2026-12-20)
constexpr double ODOM_EKF_TRACKING_SIGMA_FLOOR = 0.0004; // tracking wheel error when still (in), 3 tracking_repeat fits 0.000397, 0.000396, 0.000397, the encoder step 0.00138 / sqrt(12) (24 in bot 2026-12-19)
constexpr double ODOM_EKF_PERP_SIGMA_PER_LAT_ACCEL = 0.6; // extra perpendicular wheel error per in/s^2 of sideways accel |forward speed * turn rate|, times dt (s), 0 for none. the 24 in bot's wheel missed 4-5 in/s of outward slide at 28 in/s^2 on a 24 in circle (12 in off after 1.5 laps, LiDAR and tape agreed), about 0.16 s; a steady bias needs a few times that as noise so LiDAR passes the gate in turns (2026-12-20)
constexpr double ODOM_EKF_IME_SIGMA_PER_IN = 0.0825; // drive IME error per inch of travel, drive wheels slip, ime_slip fit after the tracking wheel remount (24 in bot 2026-12-20)
constexpr double ODOM_EKF_IME_SIGMA_PER_OMEGA = 0.001; // extra IME error per rad/s of turn rate (in), wheel scrub in turns, ime_slip fit 0 kept small (24 in bot 2026-12-20)
constexpr double ODOM_EKF_IME_SIGMA_FLOOR = 0.0019; // drive IME error when still (in), ime_slip fit 0.00192 (24 in bot 2026-12-20)
constexpr double ODOM_EKF_IME_SIGMA_PER_ACCEL = 5.71e-5; // extra IME error per in/s^2 of forward acceleration (in), ime_slip fit (24 in bot 2026-12-20)
constexpr double ODOM_EKF_IMU_NOISE_DENSITY = 3.69401e-5; // IMU increment noise (rad/sqrt(s)), heading sigma = this * sqrt(dt), imu_still 617 s still (24 in bot 2026-12-19)
constexpr double ODOM_EKF_IMU_BIAS_SIGMA = 3.80038e-6; // IMU heading drift (rad/s), heading sigma += this * dt, imu_still Allan deviation bottom at 41 s (24 in bot 2026-12-19)
#endif

// per-row outlier gate on nu^2 / S, chi-squared 1 DOF at 99%
constexpr double ODOM_EKF_ROW_GATE = 6.63;

/* - - - - - - - - - - - - - - [ODOM INPUTS] - - - - - - - - - - - - - - */
// link sample -> OdomInputs (jetson-nano/src/localization/ekf/odomInputs.cpp)

#if defined(ROBOT_15IN)
// slots in the link config, TODO: confirm against the config the Nano sends the brain
constexpr int ODOM_LEFT_GROUP = 0; // left drive motor group
constexpr int ODOM_RIGHT_GROUP = 1; // right drive motor group
constexpr int ODOM_PAR_WHEEL = 0; // parallel tracking wheel rotation sensor
constexpr int ODOM_PERP_WHEEL = 1; // perpendicular tracking wheel rotation sensor
#else
// slots in the link config, TODO: confirm against the config the Nano sends the brain
constexpr int ODOM_LEFT_GROUP = 0; // left drive motor group
constexpr int ODOM_RIGHT_GROUP = 1; // right drive motor group
constexpr int ODOM_PAR_WHEEL = 0; // parallel tracking wheel rotation sensor
constexpr int ODOM_PERP_WHEEL = 1; // perpendicular tracking wheel rotation sensor
#endif

// sanity limits, faster than this can't be real motion
constexpr double ODOM_INPUT_MAX_SPEED = 200.0; // in/s, 2 in per 10 ms
constexpr double ODOM_INPUT_MAX_OMEGA = 20.0; // rad/s
constexpr double ODOM_INPUT_STALL_DT = 0.8 * NANO_IMU_HISTORY_SEC; // s, longest gap the adapter bridges
