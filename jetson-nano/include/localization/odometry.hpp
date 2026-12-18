#pragma once

#include "config/constants/driveConstants.hpp"
#include "localization/pose.hpp"
#include <vector>
#include <optional>

struct OdomConfig {
    double parallelWheelDiameter;
    double perpendicularWheelDiameter;
    double parallelTrackingWheelOffset;
    double perpendicularTrackingWheelOffset;
    bool useMotorEncoders = false;
    double driveWheelDiameter = 0.0;
    double driveTrackWidth = TRACK_WIDTH;
    double driveEncoderOffset = 0.0;
};

/**
 * @enum OdomError
 * @brief Represents errors that may be encountered by odometry system.
 */
enum class OdomError {
    NONE,
    IMU_DISCONNECTED,
    IMU_CALIBRATING,
    IMU_COMMUNICATION_ERROR,
    TRACKING_WHEEL_ERROR, // both tracking wheels are down
    PERPENDICULAR_WHEEL_ERROR, // perpendicular wheel is down, sideways travel is taken as 0
    PARALLEL_WHEEL_ERROR, // parallel wheel is down, forward travel is coming from the drive encoders
    MOTOR_ENCODER_ERROR,
    IMU_FALLBACK // IMU is unavailable, heading is coming from the drive encoders
};

/**
 * @struct YawResult
 * @brief Stores yaw measurement and associated odometry error
 */
struct YawResult {
    double yaw{0.0}; /**< The yaw measurement from the IMU in radians, CW positive like Pose::theta */
    OdomError error{OdomError::NONE}; /**< The IMU error status */
};

struct WheelLengths {
    double parallel; /**< The distance traveled by the parallel tracking wheel in inches */
    double perpendicular; /**< The distance traveled by the perpendicular tracking wheel in inches */
};

/**
 * @struct WheelTravelResult
 * @brief Stores tracking wheel travel mesurements and associated odometry error
 */
struct WheelTravelResult {
    WheelLengths travel{0.0, 0.0}; /**< The distances traveled by the parallel and perpendicular tracking wheels in inches */
    OdomError error{OdomError::NONE}; /**< The tracking wheel error status */
    double currentParallelPosition{0.0}; /**< raw reading this frame, PROS_ERR if the read failed */
    double currentPerpendicularPosition{0.0}; /**< raw reading this frame, PROS_ERR if the read failed */
};

/**
 * @struct DriveTravelResult
 * @brief Stores individual drive wheel travel and encoder error result
 */
struct DriveTravelResult {
    double leftInches{0.0};
    double rightInches{0.0};
    OdomError error{OdomError::NONE};
    double currentLeftPosition{0.0};
    double currentRightPosition{0.0};
    std::vector<std::optional<double>> currentLeftMotorPositions;
    std::vector<std::optional<double>> currentRightMotorPositions;
};

/**
 * @struct VelocityResult
 * @brief Stores velocity measurement and associated odometry error
 */
struct VelocityResult {
    double velocity{0.0}; /**< The velocity measurement in inches per second */
    OdomError error{OdomError::NONE}; /**< The velocity error status */
};
