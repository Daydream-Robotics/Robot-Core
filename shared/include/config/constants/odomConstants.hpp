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
// tracking wheel ports, negative = reversed, set the signs so the parallel wheel counts up driving forward (+Y at
// heading 0) and the perpendicular wheel counts up moving right (+X at heading 0)
constexpr int PARALLEL_TRACKING_WHEEL_PORT = 6; // the wheel that rolls when the robot drives forward
constexpr int PERPENDICULAR_TRACKING_WHEEL_PORT = -5; // the wheel that rolls when the robot moves sideways
// diameter of tracking wheels in inches
constexpr double PARALLEL_TRACKING_WHEEL_DIAMETER = 2.0086; // rolling forward
constexpr double PARALLEL_TRACKING_WHEEL_DIAMETER_BACK = 1.9840; // rolling backward
constexpr double PERPENDICULAR_TRACKING_WHEEL_DIAMETER = 2.0104;

// distance from tracking center to wheels
constexpr double PARALLEL_TRACKING_WHEEL_OFFSET = -0.15; // positive is to the right of tracking center
constexpr double PERPENDICULAR_TRACKING_WHEEL_OFFSET = 4.43; // positive is behind tracking center
#else
// tracking wheel ports, negative = reversed, set the signs so the parallel wheel counts up driving forward (+Y at
// heading 0) and the perpendicular wheel counts up moving right (+X at heading 0)
constexpr int PARALLEL_TRACKING_WHEEL_PORT = 6; // the wheel that rolls when the robot drives forward
constexpr int PERPENDICULAR_TRACKING_WHEEL_PORT = -5; // the wheel that rolls when the robot moves sideways
// diameter of tracking wheels in inches
constexpr double PARALLEL_TRACKING_WHEEL_DIAMETER = 2.0086; // rolling forward
constexpr double PARALLEL_TRACKING_WHEEL_DIAMETER_BACK = 1.9840; // rolling backward
constexpr double PERPENDICULAR_TRACKING_WHEEL_DIAMETER = 2.0104;

// distance from tracking center to wheels
constexpr double PARALLEL_TRACKING_WHEEL_OFFSET = -0.15; // positive is to the right of tracking center
constexpr double PERPENDICULAR_TRACKING_WHEEL_OFFSET = 4.43; // positive is behind tracking center
#endif

/* - - - - - - - - - - - - - - [NANO IMU] - - - - - - - - - - - - - - */
// BNO085 on the Nano's I2C bus

constexpr int NANO_IMU_RATE_HZ = 100; // game rotation vector report rate requested from the chip (Hz)
constexpr double NANO_IMU_HISTORY_SEC = 1.0; // how far back headingIncrement() can look (s)

#if defined(ROBOT_15IN)
constexpr double NANO_IMU_HEADING_SCALE = 1.00396; // the robot's true turn over the turn the IMU reports
constexpr const char* NANO_IMU_I2C_DEVICE = "/dev/i2c-1"; // I2C bus the BNO085 is on, header pins 3 and 5 on the Jetson Nano
#else
constexpr double NANO_IMU_HEADING_SCALE = 1.00396; // the robot's true turn over the turn the IMU reports, from imu_turns
constexpr const char* NANO_IMU_I2C_DEVICE = "/dev/i2c-7"; // I2C bus the BNO085 is on, header pins 3 and 5 on the Orin Nano dev kit, check with sudo i2cdetect -y -r 7
#endif

constexpr int NANO_IMU_MAX_READ_ERRORS = 10; // consecutive read errors before recover()
constexpr int NANO_IMU_RESET_ATTEMPTS = 3; // chip resets tried in a row by recover() before giving up until the next error streak
constexpr int NANO_IMU_POLL_HZ = 400; // how often the read thread checks for a packet
constexpr int NANO_IMU_REPORT_TIMEOUT_MS = 200; // no heading report for this long means the chip is stuck, so recover()
constexpr std::size_t NANO_IMU_SYNC_WINDOW = 100; // heading reports the clock sync fits over, 1 s at 100 Hz
constexpr std::size_t NANO_IMU_SYNC_MIN_SAMPLES = 10; // reports before the clock sync is used
constexpr int NANO_IMU_MAX_EXTRAPOLATE_US = 15000; // minimum extrapolation window past the newest sample (us)
constexpr double NANO_IMU_MIN_EXTRAPOLATE_SPAN = 0.5; // shortest span thetaAt() takes the extrapolation rate over, in report periods
constexpr unsigned NANO_IMU_ACCURACY_TRUSTED = 2; // report accuracy needed for valid data (0 unreliable, 1 low, 2 medium, 3 high)
constexpr bool NANO_IMU_SAVE_CALIBRATION = true; // save the chip's calibration to its own flash once it's trusted
constexpr int NANO_IMU_SAVE_ATTEMPTS = 3; // calibration saves tried per run before giving up
constexpr int NANO_IMU_SAVE_RETRY_S = 10; // wait between calibration save attempts (s)
constexpr int NANO_IMU_DRAIN_MAX_PACKETS = 32; // most queued packets read and dropped before a soft reset
constexpr int NANO_IMU_RESET_SETTLE_MS = 50; // wait after sending the soft reset before looking for its reset complete (ms)

/* - - - - - - - - - - - - - - [ODOM EKF] - - - - - - - - - - - - - - */

// process noise, how fast the velocities can change between cycles
constexpr double ODOM_EKF_ACCEL_SIGMA = 600.0; // linear acceleration std dev (in/s^2)
constexpr double ODOM_EKF_ANG_ACCEL_SIGMA = 200.0; // angular acceleration std dev (rad/s^2)
constexpr double ODOM_EKF_OMEGA_DECAY_SEC = 0.1; // time constant omega decays toward 0 with when no accepted row depended on it the cycle before (s)
constexpr double ODOM_EKF_MAX_DT = 0.1; // longer gap between cycles or since last step is a link stall (s), velocity uncertainty is reopened

#if defined(ROBOT_15IN)
// measurement noise per row, sigma = SIGMA_PER_IN * |ds| + FLOOR (+ IME turn term)
constexpr double ODOM_EKF_TRACKING_SIGMA_PER_IN = 0.026; // tracking wheel error per inch of travel
constexpr double ODOM_EKF_TRACKING_SIGMA_FLOOR = 0.001; // tracking wheel error when still (in)
constexpr double ODOM_EKF_IME_SIGMA_PER_IN = 0.077; // drive IME error per inch of travel
constexpr double ODOM_EKF_IME_SIGMA_PER_OMEGA = 0.001; // extra IME error per rad/s of turn rate (in)
constexpr double ODOM_EKF_IME_SIGMA_FLOOR = 0.0031; // drive IME error when still (in)
constexpr double ODOM_EKF_IME_SIGMA_PER_ACCEL = 7.2e-5; // extra IME error per in/s^2 of forward acceleration (in)
constexpr double ODOM_EKF_IMU_NOISE_DENSITY = 2.62901e-5; // IMU increment noise (rad/sqrt(s))
constexpr double ODOM_EKF_IMU_BIAS_SIGMA = 4.23439e-6; // IMU heading drift (rad/s)
#else
// measurement noise per row, sigma = SIGMA_PER_IN * |ds| + FLOOR (+ IME turn term)
constexpr double ODOM_EKF_TRACKING_SIGMA_PER_IN = 0.026; // tracking wheel error per inch of travel
constexpr double ODOM_EKF_TRACKING_SIGMA_FLOOR = 0.001; // tracking wheel error when still (in)
constexpr double ODOM_EKF_IME_SIGMA_PER_IN = 0.077; // drive IME error per inch of travel
constexpr double ODOM_EKF_IME_SIGMA_PER_OMEGA = 0.001; // extra IME error per rad/s of turn rate (in)
constexpr double ODOM_EKF_IME_SIGMA_FLOOR = 0.0031; // drive IME error when still (in)
constexpr double ODOM_EKF_IME_SIGMA_PER_ACCEL = 7.2e-5; // extra IME error per in/s^2 of forward acceleration (in)
constexpr double ODOM_EKF_IMU_NOISE_DENSITY = 2.62901e-5; // IMU increment noise (rad/sqrt(s))
constexpr double ODOM_EKF_IMU_BIAS_SIGMA = 4.23439e-6; // IMU heading drift (rad/s)
#endif

// per-row outlier gate on nu^2 / S, chi-squared 1 DOF at 99%
constexpr double ODOM_EKF_ROW_GATE = 6.63;

/* - - - - - - - - - - - - - - [ODOM INPUTS] - - - - - - - - - - - - - - */

#if defined(ROBOT_15IN)
// slots in the link config
constexpr int ODOM_LEFT_GROUP = 0; // left drive motor group
constexpr int ODOM_RIGHT_GROUP = 1; // right drive motor group
constexpr int ODOM_PAR_WHEEL = 0; // parallel tracking wheel rotation sensor
constexpr int ODOM_PERP_WHEEL = 1; // perpendicular tracking wheel rotation sensor
#else
// slots in the link config
constexpr int ODOM_LEFT_GROUP = 0; // left drive motor group
constexpr int ODOM_RIGHT_GROUP = 1; // right drive motor group
constexpr int ODOM_PAR_WHEEL = 0; // parallel tracking wheel rotation sensor
constexpr int ODOM_PERP_WHEEL = 1; // perpendicular tracking wheel rotation sensor
#endif

// sanity limits, faster than this can't be real motion
constexpr double ODOM_INPUT_MAX_SPEED = 200.0; // in/s, 2 in per 10 ms
constexpr double ODOM_INPUT_MAX_OMEGA = 20.0; // rad/s
constexpr double ODOM_INPUT_STALL_DT = 0.8 * NANO_IMU_HISTORY_SEC; // s, longest gap the adapter bridges
