#pragma once

#include <cstdint>
#include <vector>

/**
 * @brief Which physical LiDAR. The value is also the sensor's slot in per-sensor arrays.
 */
enum class LidarSensor : uint8_t {
    A = 0, ///< mount set by the LIDAR_0_* constants
    B = 1, ///< mount set by the LIDAR_1_* constants
};

/**
 * @brief Sensor name for logs.
 *
 * @param sensor The sensor.
 * @return const char* "A" or "B", "?" for an out-of-range value.
 */
inline const char* lidarSensorName(LidarSensor sensor) {
    switch (sensor) {
        case LidarSensor::A: return "A";
        case LidarSensor::B: return "B";
    }
    return "?";
}

struct LidarPoint {
    double rangeIn = 0.0;    // inches
    double bearingRad = 0.0; // sensor frame, clockwise positive, (-pi, pi]
    uint64_t stampUs = 0;    // monotonic microseconds (CLOCK_MONOTONIC on Linux)
    uint8_t quality = 0;      // optional, keeps diagnostic strength from SDK
};

struct Scan {
    LidarSensor sensorId = LidarSensor::A;
    uint64_t tStartUs = 0;
    uint64_t tEndUs = 0;
    std::vector<LidarPoint> points;
};

/**
 * @brief One point in the robot frame.
 */
struct RobotPoint {
    double xIn = 0.0; ///< robot frame, sideways (+X at heading 0) (in)
    double yIn = 0.0; ///< robot frame, forward (+Y at heading 0) (in)
    uint64_t stampUs = 0; ///< the point's own monotonic timestamp
};

/**
 * @brief One sensor's scan after self-filtering, in the robot frame.
 */
struct RobotScan {
    LidarSensor sensorId = LidarSensor::A; ///< sensor that took the scan
    uint64_t tStartUs = 0; ///< first point's time (us)
    uint64_t tEndUs = 0; ///< last point's time (us)
    std::vector<RobotPoint> points; ///< kept points
};
