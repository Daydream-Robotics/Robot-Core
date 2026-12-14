#pragma once

#include <cstddef>
#include <cstdint>

// Split FullEkf, EkfLoop, and EKF logging constants (#301).
// Placeholder zeroed values until constants.h is retired and values/includes are migrated here.

/* - - - - - - - - - - - - - - [FULL EKF] - - - - - - - - - - - - - - */

constexpr double FULL_EKF_Q_EXTRA_XY_SIGMA = 0.0;
constexpr double FULL_EKF_Q_EXTRA_THETA_SIGMA = 0.0;
constexpr double FULL_EKF_GATE = 0.0;
constexpr double FULL_EKF_ICP_MIN_XY_SIGMA = 0.0;
constexpr double FULL_EKF_ICP_MIN_THETA_SIGMA = 0.0;
constexpr int FULL_EKF_RECOVERY_REJECTS = 0;
constexpr double FULL_EKF_RECOVERY_XY_SIGMA = 0.0;
constexpr double FULL_EKF_RECOVERY_THETA_SIGMA = 0.0;
constexpr int FULL_EKF_HISTORY_SIZE = 0;
constexpr double FULL_EKF_INIT_XY_SIGMA = 0.0;
constexpr double FULL_EKF_INIT_THETA_SIGMA = 0.0;

/* - - - - - - - - - - - - - - [EKF LOOP] - - - - - - - - - - - - - - */

constexpr int EKF_LOOP_RATE_HZ = 0;
constexpr int64_t EKF_POSE_MAX_AGE_US = 0;
constexpr int64_t EKF_POSE_AGE_WARN_US = 0;
constexpr int64_t EKF_STALE_US = 0;

/* - - - - - - - - - - - - - - [EKF LOG] - - - - - - - - - - - - - - */

constexpr const char* EKF_LOG_ROOT = "";
constexpr std::size_t EKF_LOG_QUEUE_MAX = 0;
constexpr uint64_t EKF_LOG_MAX_BYTES = 0;
constexpr int EKF_LOG_FLUSH_MS = 0;
constexpr int EKF_POSE_DOF = 0;
constexpr double EKF_CONSISTENCY_CONFIDENCE = 0.0;
