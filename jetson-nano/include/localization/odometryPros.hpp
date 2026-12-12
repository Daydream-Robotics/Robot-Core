#pragma once

// PROS Odometry class (newest version, from 2927a1a), kept for when it gets ported.
// ! Brain-only: pulls in main.h. Include from odometry.cpp only, never from code the Nano builds.

#include "main.h"
#include "localization/odometry.hpp"
#include <vector>
#include <optional>
#include <atomic>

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
    Odometry(OdomConfig config);
    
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
    VelocityResult getParallelVel();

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
    Pose m_currentPosition = {0, 0, 0};

    // ROTS mutex to keep data task safe
    pros::Mutex m_mutex;

    /**
     * @brief Calculates and updates the robot's global pose
     * @note This function is safe to be called continuously in a background task
     * @warning In the case of an IMU failure this function stops updating the latest position
     */
    void updatePose(void);

    /**
     * @brief Returns struct of distances travelled by Odometry Wheels
     * @note doesn't save the readings as previous. updatePose() does that after the pose update
     * @returns PARALLEL_WHEEL_ERROR / PERPENDICULAR_WHEEL_ERROR with the remaining wheel's travel,
     *          or TRACKING_WHEEL_ERROR with no travel when both are down. A wheel with no valid
     *          previous reading (just reconnected) counts as down for that frame
     */
    WheelTravelResult getOdomWheelTravel(void);

    /**
     * @brief Returns struct of distances travelled by drive encoders since the saved previous readings
     * @note sets up the per-motor baselines when they aren't ready, so only updatePose() should call it
     */
    DriveTravelResult getDriveEncoderTravel(void);

    /**
     * @brief Yaw straight from the IMU
     * @returns raw yaw in radians (CW positive, like Pose::theta, before m_headingOffset) and IMU error status
     */
    YawResult getIMUYaw(void);

    /**
     * @brief Averages the actual velocities of all motors in a motor group
     * @param group The motor group to average
     * @returns The average velocity in RPM of the motors with valid readings, or PROS_ERR_F if none are valid
     */
    static double averageMotorGroupVelocities(const pros::MotorGroup& group);

    /**
     * @brief Background task entry point, started by startTask()
     */
    static void odomTask();

    // handle of the one background odom task, guarded by m_taskMutex
    pros::task_t m_taskHandle = nullptr;
    pros::Mutex m_taskMutex;
  
    // previous state tracking
    double m_prevTheta = 0;
    double m_prevParallel = 0;
    double m_prevPerpendicular = 0;
    double m_prevLeft = 0;
    double m_prevRight = 0;
    std::vector<std::optional<double>> m_prevLeftMotorPositions;
    std::vector<std::optional<double>> m_prevRightMotorPositions;
    bool m_driveEncodersReady = false;
    // field heading (0 = +Y, pi/2 = +X, CW positive) = raw heading + offset. Starts at 0 so the
    // robot starts at field heading 0 (facing +Y) until setPose()
    double m_headingOffset = 0.0;
    double m_lastRawTheta = 0.0; // latest raw heading (CW positive, before m_headingOffset), used by setPose()
    bool m_initialized = false;
    std::atomic<bool> m_usingEncoderHeading{false}; // read by getYaw() from other tasks
    bool m_imuNeedsRebase = false;

    // latest odom error, readable from any task
    std::atomic<OdomError> m_lastOdomError{OdomError::NONE};

    // latest tracking wheel status, readable from any task
    std::atomic<OdomError> m_lastWheelError{OdomError::NONE};
    
};

extern Odometry odom;