#pragma once

#include <cstdint>
#include <vector>

#include "perception/lidar/lidarTypes.hpp"

/**
 * @brief Blocked bearing range in the sensor frame (rad, CW+), runs clockwise from startRad to endRad. May wrap across ±pi.
 */
struct LidarBearingMask {
    double startRad = 0.0; ///< start of the blocked range (rad)
    double endRad = 0.0; ///< end of the blocked range (rad)
};

/**
 * @brief Axis-aligned robot footprint around the EKF origin (in).
 *
 * Covers y in [-rearIn, frontIn] and x in [-leftIn, rightIn], grown by marginIn.
 */
struct LidarRobotFootprint {
    double frontIn = 0.0; ///< origin to the front edge (in)
    double rearIn = 0.0; ///< origin to the rear edge (in)
    double leftIn = 0.0; ///< origin to the left edge (in)
    double rightIn = 0.0; ///< origin to the right edge (in)
    double marginIn = 0.0; ///< extra clearance on every side (in)
};

/**
 * @brief One sensor's mount and self-filter settings.
 */
struct LidarMount {
    LidarSensor sensorId = LidarSensor::A; ///< matches Scan::sensorId
    double xIn = 0.0; ///< sensor position, robot frame, sideways (+X at heading 0) (in)
    double yIn = 0.0; ///< sensor position, robot frame, forward (+Y at heading 0) (in)
    double psiRad = 0.0; ///< sensor yaw in the robot frame, CW+, includes the C1's 0 deg offset (rad)

    double rMinIn = 0.0; ///< closer points are dropped (in)
    double rMaxIn = 0.0; ///< farther points are dropped (in)
    double mountHeightIn = 0.0; ///< scan plane height, picks the static map slice, unused by the 2D transform (in)

    std::vector<LidarBearingMask> blockedBearings; ///< bearings occluded by the robot
    LidarRobotFootprint footprint; ///< points inside are dropped
    bool inverted = false; ///< reflect raw bearings before masking and yaw
};

/**
 * @brief Every sensor's mount and self-filter settings, from the [LIDAR] section of constants.h.
 *
 * @return std::vector<LidarMount> One mount per sensor, in sensorId order (A, B).
 */
std::vector<LidarMount> lidarMounts();

/**
 * @brief Converts one sensor's scans to the robot frame and drops points that hit the robot.
 */
class LidarTransform {
public:
    /**
     * @brief Constructs the transform for one sensor.
     *
     * @param mount The sensor's mount and filter settings. Throws std::invalid_argument if invalid.
     */
    explicit LidarTransform(LidarMount mount);

    /**
     * @brief Self-filters the scan and converts it to the robot frame, keeping timestamps for deskew (#142).
     *
     * @param scan Scan from this transform's sensor.
     * @return RobotScan Kept points in the robot frame. Empty, with an error logged, if scan.sensorId doesn't match.
     */
    RobotScan toRobotFrame(const Scan& scan) const;

    /**
     * @brief Which sensor this transform is for.
     *
     * @return LidarSensor The mount's sensorId.
     */
    LidarSensor sensorId() const { return m_mount.sensorId; }

private:
    /**
     * @brief Checks a sensor-frame bearing against the blocked ranges.
     *
     * @param bearingRad Raw SDK bearing (rad), before mount inversion.
     * @return bool True if blocked.
     */
    bool masked(double bearingRad) const;

    /**
     * @brief Checks a robot-frame point against the footprint plus margin.
     *
     * @param xIn Robot frame x (in).
     * @param yIn Robot frame y (in).
     * @return bool True if inside.
     */
    bool insideFootprint(double xIn, double yIn) const;

    LidarMount m_mount; ///< this sensor's mount and filter settings
};
