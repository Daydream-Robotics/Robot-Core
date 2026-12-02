/** @file robot.cpp
 *  @brief Owns the Brain's devices and pipelines and switches them between competition modes.
 *
 *  Two pipelines share the hardware:
 *  - local: AcquisitionTask -> BrainStateMailbox -> ControlTask -> MotorOutput (driver control)
 *  - Nano:  SerialLink + NanoLink exchange state and apply Nano commands (autonomous)
 *  Only one of them writes to the motors at a time; see Robot::setMode.
 */

#include "brain/robot.hpp"

#include <array>
#include <atomic>
#include <cstdio>
#include <cstdint>
#include <unistd.h>
#include <vector>

#include "pros/apix.h"
#include "pros/error.h"
#include "pros/imu.hpp"
#include "pros/misc.hpp"
#include "pros/motor_group.hpp"
#include "pros/rotation.hpp"

#include "brain/communication/nanoLink.hpp"
#include "brain/control/controlPolicy.hpp"
#include "brain/control/driverInputReader.hpp"
#include "brain/control/motorOutput.hpp"
#include "brain/diagnostics/diagnostics.hpp"
#include "brain/localization/backupOdometry.hpp"
#include "brain/mailboxes.hpp"
#include "brain/sensors/encoder.hpp"
#include "brain/sensors/sensorService.hpp"
#include "brain/sensors/trackingWheel.hpp"
#include "brain/tasks/acquisitionTask.hpp"
#include "brain/tasks/communicationTask.hpp"
#include "brain/tasks/controlTask.hpp"
#include "constants.hpp"
#include "odometry.hpp"
#include "protocol/serial.hpp"

namespace brain {

namespace {

/// Nano link transport. USB matches the integration doc; port and baud are unused over USB.
constexpr SerialProtocol::Transport NANO_TRANSPORT = SerialProtocol::Transport::USB;
constexpr std::uint8_t NANO_PORT = 0;
constexpr std::int32_t NANO_BAUD = 0;

/// Drive cartridge: 600 rpm (blue), matching ROBOT_CONFIG.driveGearRatio.
constexpr pros::MotorGears DRIVE_GEARSET = pros::MotorGears::blue;

/// Number of drive motor groups and tracking wheels the robot has.
constexpr std::size_t TRACKING_WHEEL_COUNT = 2;

std::vector<std::unique_ptr<pros::MotorGroup>> createMotorGroups() {
    std::vector<std::unique_ptr<pros::MotorGroup>> groups;
    for (std::size_t slot = 0; slot < drivetrain::CONFIG.groupCount; ++slot) {
        const auto& config = drivetrain::CONFIG.groups[slot];
        std::vector<std::int8_t> ports(config.ports.begin(), config.ports.begin() + config.count);
        groups.push_back(std::make_unique<pros::MotorGroup>(ports, DRIVE_GEARSET));
    }
    return groups;
}

std::vector<pros::MotorGroup*> bindMotorGroups(const std::vector<std::unique_ptr<pros::MotorGroup>>& groups) {
    std::vector<pros::MotorGroup*> result;
    for (const auto& group : groups) result.push_back(group.get());
    return result;
}

/** @brief Delivers queued diagnostic records to the selected output. */
class LogDispatcher {
public:
    /** @brief Bind the dispatcher to a logger and serial link. */
    LogDispatcher(Logger& logger, SerialLink& link) : m_logger(logger), m_link(link) {}
    /** @brief Stop the dispatcher before its dependencies are destroyed. */
    ~LogDispatcher() { stop(); }

    /** @brief Start the dispatcher with the serial link's startup status. */
    void start(bool linkStarted) {
        if (m_running.exchange(true)) return;
        m_linkStarted = linkStarted;
        m_terminalReady = constants::LOG_TO_NANO ||
            pros::c::fdctl(STDOUT_FILENO, SERCTL_NOBLKWRITE, nullptr) != PROS_ERR;
        m_exited = false;
        m_task = std::make_unique<pros::Task>([this] { run(); }, TASK_PRIORITY_DEFAULT,
                                             TASK_STACK_DEPTH_DEFAULT, "brain logger");
    }

    /** @brief Stop the dispatcher and wait for its task to exit. */
    void stop() {
        if (!m_task) return;
        m_running = false;
        while (!m_exited) pros::delay(1);
        m_task.reset();
    }

private:
    /** @brief Drain queued records until the dispatcher is stopped. */
    void run() {
        while (m_running) {
            LogEntry entry{};
            if (m_terminalReady && (!constants::LOG_TO_NANO || m_linkStarted) && m_logger.next(entry)) {
                if (constants::LOG_TO_NANO) {
                    m_link.log(entry.level, "%s", entry.text);
                } else {
                    char line[packets::MAX_LOG_TEXT + 2];
                    const int length = std::snprintf(line, sizeof(line), "%s\n", entry.text);
                    if (length > 0) ::write(STDOUT_FILENO, line, static_cast<std::size_t>(length));
                }
            }
            pros::delay(10);
        }
        m_exited = true;
    }

    Logger& m_logger;
    SerialLink& m_link;
    bool m_linkStarted = false;
    bool m_terminalReady = false;
    std::atomic<bool> m_running{false};
    std::atomic<bool> m_exited{true};
    std::unique_ptr<pros::Task> m_task;
};

} // namespace

/** @brief Every component the Brain runtime owns.
 *
 *  Members are constructed top to bottom and destroyed bottom to top, so devices are
 *  declared first and outlive everything that holds a reference to them.
 */
class Robot::Components {
public:
    Components()
        : ownedMotorGroups(createMotorGroups()),
          imu(static_cast<std::uint8_t>(constants::IMU_PORT)),
          parallelRotation(constants::PARALLEL_TRACKING_WHEEL_PORT),
          perpendicularRotation(constants::PERPENDICULAR_TRACKING_WHEEL_PORT),
          motorGroups(bindMotorGroups(ownedMotorGroups)),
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
          nanoLink(controller, motorGroups, {&parallelRotation, &perpendicularRotation}, {}),
          // no boot config: the link starts unconfigured and the Nano sends CONFIG
          serialLink(nanoLink, {}, NANO_PORT, NANO_BAUD, NANO_TRANSPORT),
          communicationTask(serialLink),
          errors(logger),
          logDispatcher(logger, serialLink) {}

    // --- devices (owned here; everything below holds references to them) ---
    pros::Controller controller{pros::E_CONTROLLER_MASTER};
    std::vector<std::unique_ptr<pros::MotorGroup>> ownedMotorGroups;
    pros::IMU imu;
    /// Rotation sensors for NanoLink. The Encoders below open their own handle to the same ports.
    pros::Rotation parallelRotation;
    pros::Rotation perpendicularRotation;
    /// Motor groups in configured protocol slot order.
    std::vector<pros::MotorGroup*> motorGroups;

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
    Logger logger;
    ErrorReporter errors;
    LogDispatcher logDispatcher;
    /// Whether the Nano link opened; driver control works without it.
    bool linkStarted = false;

};

// nothing is created until initialize(): robot is a global, and PROS devices and
// tasks must not be set up before PROS itself has started
Robot::Robot() = default;

Robot::~Robot() {
    shutdown();
}

void Robot::initialize() {
    // already initialized
    if (m_components) {
        return;
    }
    m_components = std::make_unique<Components>();
    Components& c = *m_components;

    // calibrate the IMU before anything reads heading (blocks about 2 seconds)
    c.imu.reset(true);

    c.backupOdometry.setEnabled(true);
    c.backupOdometry.reset(shared::Pose{ .x = 0.0, .y = 0.0, .heading = 0.0 });
    c.acquisitionTask.start();

    // start safe: local control disabled, Nano not allowed to drive
    c.serialLink.setOperatingMode(RobotMode::Disabled);
    c.controlTask.setMode(RobotMode::Disabled);
    c.controlTask.start();

    if (constants::LOG_TO_NANO) {
        c.linkStarted = c.communicationTask.start();
        if (!c.linkStarted) {
            c.errors.report({ErrorCode::LinkUnavailable, "could not start serial link"});
        }
    }
    c.logDispatcher.start(c.linkStarted);
    c.logger.log({pros::millis(), "brain runtime started", LogLevel::Info});
}

void Robot::setMode(RobotMode mode) {
    // nothing to switch before initialize()
    if (!m_components) {
        return;
    }
    Components& c = *m_components;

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
    if (!m_components) {
        return;
    }
    Components& c = *m_components;

    c.serialLink.setOperatingMode(RobotMode::Disabled);
    c.controlTask.stop();
    c.acquisitionTask.stop();
    c.motorOutput.stop();
    c.logger.flush(100);
    c.logDispatcher.stop();
    if (c.linkStarted) c.communicationTask.stop();
}

} // namespace brain
