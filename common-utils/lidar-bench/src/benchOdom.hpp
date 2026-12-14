#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "localization/ekf/se2.hpp"
#include "localization/odometry.hpp"

/**
 * @brief The parts of an EKF log folder (EkfLogger, logs/ekf/ekf_<date>_<time>/) the bench uses.
 */
struct OdomLog {
    std::vector<int64_t> tUs; ///< odom.csv row times, Nano steady_clock, increasing (us)
    std::vector<Pose> poses; ///< odom_ekf_ pose at each time, odometry frame
    std::vector<StampedPose> resets; ///< reset.csv rows, main_ekf_ pose resets in the field frame
};

/**
 * @brief Reads odom.csv and reset.csv from an EKF log folder.
 *
 * @param dir The log folder.
 * @return std::optional<OdomLog> Nothing if odom.csv is missing or has no rows.
 */
std::optional<OdomLog> readOdomLog(const std::string& dir);

/**
 * @brief odom_ekf_'s pose at a time, linearly interpolated like PoseBuffer::poseAt(), heading wrapped.
 *
 * @param log The log.
 * @param tUs Query time (us).
 * @return std::optional<Pose> Nothing if tUs is outside the log or the rows around it are more than
 * LIDAR_POSE_GAP_US apart.
 */
std::optional<Pose> odomAt(const OdomLog& log, int64_t tUs);
