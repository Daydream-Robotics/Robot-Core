#pragma once

#include <cstddef>
#include <cstdint>

// Split odometry and Nano IMU constants (#301).
// Placeholder zeroed values until constants.h is retired and values/includes are migrated here.

/* - - - - - - - - - - - - - - [ODOMETRY] - - - - - - - - - - - - - - */

constexpr double PARALLEL_TRACKING_WHEEL_DIAMETER = 0.0;
constexpr double PERPENDICULAR_TRACKING_WHEEL_DIAMETER = 0.0;
constexpr double PARALLEL_TRACKING_WHEEL_OFFSET = 0.0;
constexpr double PERPENDICULAR_TRACKING_WHEEL_OFFSET = 0.0;

/* - - - - - - - - - - - - - - [NANO IMU] - - - - - - - - - - - - - - */

constexpr int NANO_IMU_RATE_HZ = 0;
constexpr double NANO_IMU_HISTORY_SEC = 0.0;
constexpr double NANO_IMU_HEADING_SCALE = 0.0;
constexpr int NANO_IMU_MAX_READ_ERRORS = 0;
constexpr int NANO_IMU_RESET_ATTEMPTS = 0;
constexpr int NANO_IMU_POLL_HZ = 0;
constexpr int NANO_IMU_REPORT_TIMEOUT_MS = 0;
constexpr std::size_t NANO_IMU_SYNC_WINDOW = 0;
constexpr std::size_t NANO_IMU_SYNC_MIN_SAMPLES = 0;
constexpr int NANO_IMU_MAX_EXTRAPOLATE_US = 0;
constexpr double NANO_IMU_MIN_EXTRAPOLATE_SPAN = 0.0;
constexpr unsigned NANO_IMU_ACCURACY_TRUSTED = 0;
constexpr bool NANO_IMU_SAVE_CALIBRATION = false;

/* - - - - - - - - - - - - - - [ODOM EKF] - - - - - - - - - - - - - - */

constexpr double ODOM_EKF_ACCEL_SIGMA = 0.0;
constexpr double ODOM_EKF_ANG_ACCEL_SIGMA = 0.0;
constexpr double ODOM_EKF_MAX_DT = 0.0;

constexpr double ODOM_EKF_TRACKING_SIGMA_PER_IN = 0.0;
constexpr double ODOM_EKF_TRACKING_SIGMA_FLOOR = 0.0;
constexpr double ODOM_EKF_IME_SIGMA_PER_IN = 0.0;
constexpr double ODOM_EKF_IME_SIGMA_PER_OMEGA = 0.0;
constexpr double ODOM_EKF_IME_SIGMA_FLOOR = 0.0;
constexpr double ODOM_EKF_IME_SIGMA_PER_ACCEL = 0.0;
constexpr double ODOM_EKF_IMU_NOISE_DENSITY = 0.0;
constexpr double ODOM_EKF_IMU_BIAS_SIGMA = 0.0;
constexpr double ODOM_EKF_ROW_GATE = 0.0;

/* - - - - - - - - - - - - - - [ODOM INPUTS] - - - - - - - - - - - - - - */

constexpr int ODOM_LEFT_GROUP = 0;
constexpr int ODOM_RIGHT_GROUP = 0;
constexpr int ODOM_PAR_WHEEL = 0;
constexpr int ODOM_PERP_WHEEL = 0;

constexpr double ODOM_INPUT_MAX_SPEED = 0.0;
constexpr double ODOM_INPUT_MAX_OMEGA = 0.0;
constexpr double ODOM_INPUT_STALL_DT = 0.0;