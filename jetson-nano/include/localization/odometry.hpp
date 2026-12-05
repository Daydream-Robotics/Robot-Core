#pragma once

#include "shared/include/config/constants.h"
#include "shared/include/protocol/serial.hpp"

#include "jetson-nano/include/localization/ekf/odomInputs.hpp"

#include <vector>
#include <optional>
#include <atomic>
#include <numbers>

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
    double yaw{0.0}; /**< The yaw measurement from the IMU in radians */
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

/**
 * @struct Position
 * @brief Stores the global position of the robot
 */
struct Position {
    double x; /**< The x-position of the robot in inches */
    double y; /**< The y-position of the robot in inches */
};

/**
 * @brief stores a pose of the robot
 * @note Frame: +X forward, +Y left. Heading is compass style: 0 = facing +Y,
 *       pi/2 (90 deg) = facing +X, clockwise positive. Heading h points along (sin h, cos h)
 */
struct Pose {
    double x; /**< The x-position of the robot in inches */
    double y; /**< The y-position of the robot in inches */
    double theta; /**< The heading of the robot in radians (0 = +Y, pi/2 = +X, CW positive) */
};

/**
 * @class Odometry
 * @brief Tracks robots global position and heading on the field
 */
class Odometry {
    
public:

    /**
     * @brief Constructs Odometry tracking instance
     * @param config The physical odometry dimensions of the robot
     */
    Odometry(OdomConfig config, const SerialLink& serialLink);
    
    /**
     * @brief Gets the robot's latest pose
     * @returns The latest Pose of the robot
     */
    Pose getPose();

    /**
     * @brief Sets the robot's current position
     * @param pose The starting pose of the robot
     */
    void setPose(Pose pose);

    /**
     * @brief Gets the robot's global position
     * @returns  position  A position struct of the the robot's latest global position
     */
    Position getPosition();

    /**
     * @brief Gets the robots x position
     * @note task safe
     * @returns The global X coordinate of the robot in inches
     */
    double getPosX();

    /**
     * @brief Gets the robots y position
     * @note task safe
     * @returns The global Y coordinate of the robot in inches
     */
    double getPosY();

    /**
     * @brief Gets the most recent odometry error
     * @note task safe
     * @returns The latest OdomError, OdomError::IMU_FALLBACK if the heading is coming from
     *          the drive encoders, PARALLEL_WHEEL_ERROR / PERPENDICULAR_WHEEL_ERROR / TRACKING_WHEEL_ERROR
     *          if the pose is updating without that tracking wheel, or OdomError::NONE if the last update succeeded
     */
    OdomError getOdomError();

    /**
     * @brief Gets the most recent tracking wheel status, independent of the IMU status
     * @note task safe. getOdomError() reports IMU_FALLBACK over a wheel error, this doesn't hide it
     * @returns PARALLEL_WHEEL_ERROR / PERPENDICULAR_WHEEL_ERROR / TRACKING_WHEEL_ERROR if a wheel is down
     *          (including the frame it reconnects on), or OdomError::NONE if both are working
     *          or the tracking wheels aren't the movement source
     */
    OdomError getTrackingWheelError();

    /**
     * @brief Gets yaw, falling back to the drive encoder heading tracked by odometry if the IMU is unavailable
     * @note Field heading, same frame as Pose::theta (0 = +Y, pi/2 = +X, CW positive), includes setPose()
     * @returns yaw/heading in radians and error status
     */
    YawResult getYaw(void);
    
    /**
     * @brief gets the current velocity of the parallel tracking wheel or drive motors
     * @returns velocity in inches per second
     */
    VelocityResult getParallelVel(const OdomInputs& inputs);

    /**
     * @brief Starts the background odom task, if it isn't already running
     * @note Safe to call more than once, there is only ever one odom task
     */
    void startTask();

    /**
     * @brief Calculates tracking wheel offsets by rotating the robot 
     */
    void calculateTrackingWheelOffsets();

private:
    // the config for the robot
    OdomConfig m_config;

    // stores the latest global position and heading on the robot
    Pose m_currentPose = {0, 0, 0};

    // ROTS mutex to keep data task safe
    // ! pros::Mutex m_mutex;

    /**
     * @brief Calculates and updates the robot's global pose
     * @note This function is safe to be called continuously in a background task
     * @warning In the case of an IMU failure this function stops updating the latest position
     */
    void updatePose(const OdomInputs &inputs);

    /**
     * @brief Returns struct of distances travelled by Odometry Wheels
     * @note doesn't save the readings as previous. updatePose() does that after the pose update
     * @returns PARALLEL_WHEEL_ERROR / PERPENDICULAR_WHEEL_ERROR with the remaining wheel's travel,
     *          or TRACKING_WHEEL_ERROR with no travel when both are down. A wheel with no valid
     *          previous reading (just reconnected) counts as down for that frame
     */
    WheelTravelResult getOdomWheelTravel(const OdomInputs& inputs);

    /**
     * @brief Returns struct of distances travelled by drive encoders since the saved previous readings
     * @note sets up the per-motor baselines when they aren't ready, so only updatePose() should call it
     */
    DriveTravelResult getDriveEncoderTravel(const OdomInputs& inputs);

    /**
     * @brief Yaw straight from the IMU
     * @returns yaw in radians (CCW positive) and IMU error status
     */
    YawResult getIMUYaw(void);

    /**
     * @brief Averages the actual velocities of all motors in a motor group
     * @param group The motor group to average
     * @returns The average velocity in RPM of the motors with valid readings, or PROS_ERR_F if none are valid
     */

    /**
     * @brief Background task entry point, started by startTask()
     */
    static void odomTask();

    // handle of the one background odom task, guarded by m_taskMutex
    // ! pros::task_t m_taskHandle = nullptr;
    // ! pros::Mutex m_taskMutex;
  
    const SerialLink& m_serialLink; ///< reference to the SerialLink instance for communication with the brain

    // previous state tracking
    double m_prevTheta = 0;
    double m_prevLeft = 0;
    double m_prevRight = 0;
    std::vector<std::optional<double>> m_prevLeftMotorPositions;
    std::vector<std::optional<double>> m_prevRightMotorPositions;
    bool m_driveEncodersReady = false;
    // math angle (0 = +X, CCW positive) = raw IMU heading + offset. Starts at pi/2 so the
    // robot starts at field heading 0 (facing +Y)
    double m_headingOffset = std::numbers::pi / 2.0;
    double m_lastRawTheta = 0.0; //latest raw IMU heading, used by setPose()
    bool m_initialized = false;
    std::atomic<bool> m_usingEncoderHeading{false}; // read by getYaw() from other tasks
    bool m_imuNeedsRebase = false;

    // latest odom error, readable from any task
    std::atomic<OdomError> m_lastOdomError{OdomError::NONE};

    // latest tracking wheel status, readable from any task
    std::atomic<OdomError> m_lastWheelError{OdomError::NONE};
    
};

extern Odometry odom;