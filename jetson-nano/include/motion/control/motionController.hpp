#pragma once
#include <array>
#include <functional>
#include "motion/pathing/arclengthSplining.hpp"
#include "localization/odometry.hpp"
#include "mpc/drivetrain.hpp"

/**
 * @brief Configuration modes for drivetrain motor inputs
 */
enum class ControlMode {
    INPUT_VELOCITY,
    INPUT_VOLTAGE
};

/**
 * @brief Direction flags for paths
 */
enum class PathFlag {
    FORWARDS,
    REVERSE
};

/**
 * @struct DriveCommand
 * @brief output command with one value per drive motor group
 * @note groups are in the drivetrain's group order (see mpc/drivetrain.hpp), entries past its group count are unused.
 *       INPUT_VELOCITY: rpm at the motor output shaft. INPUT_VOLTAGE: mV, -12000..12000
 */
struct DriveCommand {
    std::array<double, kinematics::MAX_MOTOR_GROUPS> value{}; /**< command value per motor group */
    ControlMode input = ControlMode::INPUT_VELOCITY;
};

/**
 * @struct DriveState
 * @brief drivetrain measurements from the brain's latest STATE
 */
struct DriveState {
    std::array<double, kinematics::MAX_MOTOR_GROUPS> omega{}; /**< wheel speed per motor group in rad/s (wheel side, after external gearing), drivetrain group order */
    double batteryVolts = 0.0; /**< battery voltage measured under load in volts */
    double age = 0.0; /**< seconds since the brain measured the wheel speeds */
    double poseAge = 0.0; /**< seconds since the pose was estimated, 0 if the pose is current */
};

/**
 * @class MotionController
 * @brief Abstract parent class for chassis movement controllers (diff, X or H drive)
 */
class MotionController {
    public:
        virtual ~MotionController() = default;

        /**
         * @brief Computes the drive command
         * @param currentPose latest pose of the robot
         * @param drive latest drivetrain measurements
         * @param als_path splined path with target samples
         * @param closestSampleIdx lookup index of the closest sample to the robot
         * @param flag sets direction of tracking
         * @returns one command per drive motor group
         */
        virtual DriveCommand compute(const Pose& currentPose, const DriveState& drive, const ALS_Path& als_path, std::size_t& closestSampleIdx, PathFlag flag) = 0;

        /**
         * @brief Computes the drive command to follow target poses over time instead of a path, such as a turn in place
         * @param currentPose latest pose of the robot
         * @param drive latest drivetrain measurements
         * @param referenceAt target pose a given time from now (s)
         * @returns one command per drive motor group
         * @note optional for child classes: by default every group gets 0 V
         */
        virtual DriveCommand computeTrajectory(const Pose& currentPose, const DriveState& drive, const std::function<Pose(double)>& referenceAt) {
            (void)currentPose;
            (void)drive;
            (void)referenceAt;
            DriveCommand out;
            out.input = ControlMode::INPUT_VOLTAGE;
            return out;
        }

        /**
         * @brief moves the measured pose and wheel speeds forward to when the next command will apply
         * @param pose robot pose, advanced in place
         * @param drive drivetrain measurements, advanced in place (age and poseAge become 0)
         * @note optional for child classes: by default the measurements are used as they are.
         * call it once per control step, a child class can keep an estimate across calls
         */
        virtual void predict(Pose& pose, DriveState& drive) {
            (void)pose;
            (void)drive;
        }

        /**
         * @brief tells the controller the command the drive was sent this step, which can differ from the one it computed
         * @param command command sent to the drive groups
         * @note optional for child classes: by default it does nothing. call it after every drive command and before the
         * next predict()
         */
        virtual void commandSent(const DriveCommand& command) {
            (void)command;
        }

        /**
         * @brief resets tracking variables to inital values
         * @note This implementaion is optional for child classes
         */
        virtual void reset() {}

        /**
         * @brief resets for a new path while the drive is still running from the last one
         * @note optional for child classes: by default it is a full reset()
         */
        virtual void startPath() {
            reset();
        }

        /**
         * @brief sets the Coulomb/kinetic friction voltage used by the motor model (V)
         * @param volts friction voltage (V)
         */
        virtual void setFrictionVolts(double volts) {
            (void)volts;
        }
};
