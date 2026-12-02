/** @file robot.cpp
 *  @brief Owns the Brain's devices and pipelines and switches them between competition modes.
 *
 *  Two pipelines share the hardware:
 *  - local: AcquisitionTask -> BrainStateMailbox -> ControlTask -> MotorOutput (driver control)
 *  - Nano:  SerialLink + NanoLink exchange state and apply Nano commands (autonomous)
 *  Only one of them writes to the motors at a time; see Robot::setMode.
 */

#include "brain/robot.hpp"

#include "constants.hpp"

#include "brain/communication/nanoLink.hpp"
#include "brain/control/controlPolicy.hpp"
#include "brain/control/driverInputReader.hpp"
#include "brain/control/motorOutput.hpp"
#include "brain/localization/backupOdometry.hpp"
#include "brain/mailboxes.hpp"
#include "brain/sensors/encoder.hpp"
#include "brain/sensors/sensorService.hpp"
#include "brain/sensors/trackingWheel.hpp"
#include "brain/tasks/acquisitionTask.hpp"
#include "brain/tasks/communicationTask.hpp"
#include "brain/tasks/controlTask.hpp"

#include "odometry.hpp"
#include "protocol/serial.hpp"

#include "pros/adi.hpp"
#include "pros/imu.hpp"
#include "pros/misc.hpp"
#include "pros/motor_group.hpp"
#include "pros/rotation.hpp"

#include <array>
#include <cstdint>
#include <vector>

namespace brain {

namespace {

/// Nano link transport. USB matches the integration doc; port and baud are unused over USB.
constexpr SerialProtocol::Transport NANO_TRANSPORT = SerialProtocol::Transport::USB;
constexpr std::uint8_t NANO_PORT = 0;
constexpr std::int32_t NANO_BAUD = 0;

/// Drive cartridge: 600 rpm (blue), matching ROBOT_CONFIG.driveGearRatio.
constexpr pros::MotorGears DRIVE_GEARSET = pros::MotorGears::blue;

/// Number of drive motor groups and tracking wheels the robot has.
constexpr std::size_t DRIVE_GROUP_COUNT = 2;
constexpr std::size_t TRACKING_WHEEL_COUNT = 2;

/**
 * @brief converts a constants port array into the vector PROS MotorGroup takes
 *
 * @param ports smart ports, negative = reversed
 * @return std::vector<std::int8_t> the same ports
 */
template <std::size_t N>
std::vector<std::int8_t> toPortList(const std::array<std::int8_t, N>& ports) {
    return {ports.begin(), ports.end()};
}

/**
 * @brief protocol ADI slot for a brain three-wire port ('A' = slot 0 ... 'H' = slot 7)
 *
 * @param port brain three-wire port letter
 * @return std::size_t slot index in the NanoLink outputs array
 */
constexpr std::size_t adiSlot(char port) {
    return static_cast<std::size_t>(port - 'A');
}

} // namespace

/** @brief Every component the Brain runtime owns.
 *
 *  Members are constructed top to bottom and destroyed bottom to top, so devices are
 *  declared first and outlive everything that holds a reference to them.
 */
class Robot::Components {
public:
    Components()
        : leftDrive(toPortList(constants::LEFT_DRIVE_MOTOR_PORTS), DRIVE_GEARSET),
          rightDrive(toPortList(constants::RIGHT_DRIVE_MOTOR_PORTS), DRIVE_GEARSET),
          imu(static_cast<std::uint8_t>(constants::IMU_PORT)),
          parallelRotation(constants::PARALLEL_TRACKING_WHEEL_PORT),
          perpendicularRotation(constants::PERPENDICULAR_TRACKING_WHEEL_PORT),
          ballBlocker(constants::BALL_BLOCKER_PORT),
          scoringLifter(constants::SCORING_LIFTER_PORT),
          matchloader(constants::MATCHLOADER_PORT),
          descorer(constants::DESCORER_PORT),
          motorGroups{&leftDrive, &rightDrive},
          parallelEncoder(constants::PARALLEL_TRACKING_WHEEL_PORT),
          perpendicularEncoder(constants::PERPENDICULAR_TRACKING_WHEEL_PORT),
          parallelWheel(parallelEncoder, constants::ROBOT_CONFIG.parallelTrackingWheel),
          perpendicularWheel(perpendicularEncoder, constants::ROBOT_CONFIG.perpendicularTrackingWheel),
          trackingWheels{&parallelWheel, &perpendicularWheel},
          odometry(constants::ROBOT_CONFIG),
          backupOdometry(odometry),
          sensors(imu, motorGroups.data(), motorGroups.size(), trackingWheels.data(), trackingWheels.size()),
          driverInput(controller),
          motorOutput(motorGroups.data(), motorGroups.size()),
          acquisitionTask(sensors, driverInput, states, backupOdometry),
          controlTask(coordinator, motorOutput, states),
          nanoLink(controller, {&leftDrive, &rightDrive}, {&parallelRotation, &perpendicularRotation}, adiOutputs()),
          // no boot config: the link starts unconfigured and the Nano sends CONFIG
          serialLink(nanoLink, {}, NANO_PORT, NANO_BAUD, NANO_TRANSPORT),
          communicationTask(serialLink) {}

    // --- devices (owned here; everything below holds references to them) ---
    pros::Controller controller{pros::E_CONTROLLER_MASTER};
    pros::MotorGroup leftDrive;
    pros::MotorGroup rightDrive;
    pros::IMU imu;
    /// Rotation sensors for NanoLink. The Encoders below open their own handle to the same ports.
    pros::Rotation parallelRotation;
    pros::Rotation perpendicularRotation;
    pros::adi::DigitalOut ballBlocker;
    pros::adi::DigitalOut scoringLifter;
    pros::adi::DigitalOut matchloader;
    pros::adi::DigitalOut descorer;
    /// Motor groups in slot order: 0 = left drive, 1 = right drive.
    std::array<pros::MotorGroup*, DRIVE_GROUP_COUNT> motorGroups;

    // --- sensing ---
    Encoder parallelEncoder;
    Encoder perpendicularEncoder;
    TrackingWheel parallelWheel;
    TrackingWheel perpendicularWheel;
    /// Tracking wheels in slot order: 0 = parallel, 1 = perpendicular.
    std::array<TrackingWheel*, TRACKING_WHEEL_COUNT> trackingWheels;
    shared::Odometry odometry;
    BackupOdometry backupOdometry;
    SensorService sensors;

    // --- local control pipeline ---
    DriverInputReader driverInput;
    MotorOutput motorOutput;
    ControlModeCoordinator coordinator;
    BrainStateMailbox states;
    AcquisitionTask acquisitionTask;
    ControlTask controlTask;

    // --- Nano pipeline ---
    NanoLink nanoLink;
    SerialLink serialLink;
    CommunicationTask communicationTask;
    /// Whether the Nano link opened; driver control works without it.
    bool linkStarted = false;

private:
    /// Pneumatics by protocol ADI slot; unused slots stay null.
    std::array<pros::adi::DigitalOut*, packets::MAX_ADI> adiOutputs() {
        std::array<pros::adi::DigitalOut*, packets::MAX_ADI> outputs{};
        outputs[adiSlot(constants::BALL_BLOCKER_PORT)] = &ballBlocker;
        outputs[adiSlot(constants::SCORING_LIFTER_PORT)] = &scoringLifter;
        outputs[adiSlot(constants::MATCHLOADER_PORT)] = &matchloader;
        outputs[adiSlot(constants::DESCORER_PORT)] = &descorer;
        return outputs;
    }
};

// nothing is created until initialize(): robot is a global, and PROS devices and
// tasks must not be set up before PROS itself has started
Robot::Robot() = default;

Robot::~Robot() {
    shutdown();
}

void Robot::initialize() {
    // already initialized
    if (components_) {
        return;
    }
    components_ = std::make_unique<Components>();
    Components& c = *components_;

    // calibrate the IMU before anything reads heading (blocks about 2 seconds)
    c.imu.reset(true);

    c.backupOdometry.setEnabled(true);
    c.backupOdometry.reset(shared::Pose{ .x = 0.0, .y = 0.0, .heading = 0.0 });
    c.acquisitionTask.start();

    // start safe: local control disabled, Nano not allowed to drive
    c.serialLink.setOperatingMode(RobotMode::Disabled);
    c.controlTask.setMode(RobotMode::Disabled);
    c.controlTask.start();

    // driver control still works if the Nano link can't open
    c.linkStarted = c.communicationTask.start();
    if (c.linkStarted) {
        c.serialLink.log(0, "brain runtime started");
    }
}

void Robot::setMode(RobotMode mode) {
    // nothing to switch before initialize()
    if (!components_) {
        return;
    }
    Components& c = *components_;

    switch (mode) {
        case RobotMode::Autonomous:
            // SerialLink applies Nano commands itself, so stop the local loop first;
            // otherwise it would see no Nano command and brake against the Nano every tick
            c.controlTask.stop();
            c.serialLink.setOperatingMode(RobotMode::Autonomous);
            break;

        case RobotMode::Manual:
            // take control back from the Nano before the driver gets the motors
            c.serialLink.setOperatingMode(RobotMode::Manual);
            c.controlTask.setMode(RobotMode::Manual);
            c.controlTask.start();
            break;

        case RobotMode::Disabled:
        default:
            c.controlTask.stop();
            c.serialLink.setOperatingMode(RobotMode::Disabled);
            c.controlTask.setMode(RobotMode::Disabled);
            c.controlTask.start();
            break;
    }
}

void Robot::runCompetitionMode(RobotMode mode) {
    // the tasks do the work, so this just switches mode and returns,
    // which lets PROS end its competition task normally
    setMode(mode);
}

void Robot::shutdown() {
    if (!components_) {
        return;
    }
    Components& c = *components_;

    // stop the Nano first so it can't drive while the rest shuts down (SerialLink brakes on stop)
    c.communicationTask.stop();
    c.controlTask.stop();
    c.acquisitionTask.stop();
    c.motorOutput.stop();
}

} // namespace brain
