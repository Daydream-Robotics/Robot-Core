#pragma once

#include <cstdint>
#include <optional>

#include "localization/ekf/ekfInterface.hpp"
#include "localization/ekf/fullEkf.hpp"
#include "localization/ekf/odomEkf.hpp"
#include "localization/ekf/se2.hpp"

/**
 * @brief Both EKFs, odom_ekf_ (OdomEkf) and main_ekf_ (FullEkf), behind the LiDAR pipeline's EkfInterface.
 *
 * The robot's EkfInterface. MockEkf is the one for tests and the simulator, with the same FullEkf behind it.
 * Holds references only. Subscribe (onOdomPose(), onPoseReset()) before the EKF threads start, the same rule as
 * OdomEkf and FullEkf.
 * See docs/LIDAR_EKF_ASSUMPTIONS.md for A1 to A12.
 */
class DualEkf : public EkfInterface {
public:
    /**
     * @brief Wraps the two running filters.
     *
     * @param odom odom_ekf_, the odometry-only filter.
     * @param full main_ekf_, the field-frame filter that takes LiDAR measurements.
     */
    DualEkf(OdomEkf& odom, FullEkf& full);

    /**
     * @brief Subscribes to every odom_ekf_ pose, through OdomEkf::onPose().
     *
     * @param cb Called with each odom_ekf_ pose, in the odometry frame.
     */
    void onOdomPose(PoseCallback cb) override;

    /**
     * @brief main_ekf_ pose at a past time, through FullEkf::poseAt().
     *
     * @param tUs Time on the Nano's steady_clock (us).
     * @return std::optional<StampedPose> Nothing if tUs is outside main_ekf_'s history.
     */
    std::optional<StampedPose> mainPoseAt(int64_t tUs) const override;

    /**
     * @brief Latest main_ekf_ pose, through FullEkf::latest().
     *
     * @return StampedPose Field-frame pose, its time, and covariance.
     */
    StampedPose mainPoseLatest() const override;

    /**
     * @brief Sends a LiDAR pose to main_ekf_ as an ICP measurement, through FullEkf::submit().
     *
     * @param m Field-frame pose stamped at sweep end.
     */
    void submitLidarMeasurement(const LidarMeasurement& m) override;

    /**
     * @brief Subscribes to main_ekf_ pose resets, through FullEkf::onPoseReset().
     *
     * @param cb Called with the new field pose after every accepted FullEkf::setPose().
     */
    void onPoseReset(PoseCallback cb) override;

    /**
     * @brief Converts a LiDAR measurement to the full EKF's measurement type. Also used by MockEkf.
     *
     * @param m LiDAR measurement.
     * @return PoseMeasurement Same time, pose, covariance, and health flags, with source ICP.
     */
    static PoseMeasurement toPoseMeasurement(const LidarMeasurement& m);

private:
    OdomEkf& m_odom; ///< odom_ekf_
    FullEkf& m_full; ///< main_ekf_
};
