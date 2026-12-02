/** @file controlPolicy.cpp
 *  @brief Manual drive (arcade, tank, or X-drive) and per-mode selection of the motor command source.
 */

#include "brain/control/controlPolicy.hpp"

#include "constants.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <utility>

namespace brain {

namespace {

/// motor-group slots for arcade and tank
constexpr std::size_t LEFT_DRIVE_GROUP = 0;
constexpr std::size_t RIGHT_DRIVE_GROUP = 1;

/// motor-group slots for X-drive, one per wheel
constexpr std::size_t FRONT_LEFT_GROUP = 0;
constexpr std::size_t FRONT_RIGHT_GROUP = 1;
constexpr std::size_t BACK_LEFT_GROUP = 2;
constexpr std::size_t BACK_RIGHT_GROUP = 3;

/// controller axis indices in DriverInput::axes
constexpr std::size_t AXIS_LEFT_X = 0;
constexpr std::size_t AXIS_LEFT_Y = 1;
constexpr std::size_t AXIS_RIGHT_X = 2;
constexpr std::size_t AXIS_RIGHT_Y = 3;

/// stick readings at or below this count as centered
constexpr int STICK_DEADBAND = 5;
/// full stick deflection
constexpr double STICK_MAX = 127.0;
/// motor voltage at full deflection, in millivolts
constexpr double MAX_VOLTAGE_MV = 12000.0;

/// zeroes small stick readings so a resting stick doesn't creep
double readAxis(const DriverInput& input, std::size_t axis) {
    int value = input.axes[axis];
    return std::abs(value) <= STICK_DEADBAND ? 0.0 : value;
}

/**
 * @brief turns per-group power (in stick units) into voltage commands
 *
 * if any group is over full power, every group is scaled down by the same amount
 * so the robot keeps the direction the driver asked for
 *
 * @param power stick-unit power for each group, indexed by group slot
 * @return MotorCommand voltage command covering every group in power
 */
template <std::size_t N>
MotorCommand toVoltageCommand(const std::array<double, N>& power) {
    double largest = STICK_MAX;
    for (double p : power) {
        largest = std::max(largest, std::abs(p));
    }

    MotorCommand command{};
    command.groupCount = static_cast<std::uint8_t>(N);
    for (std::size_t i = 0; i < N; ++i) {
        command.groups[i] = {.mode = std::to_underlying(packets::GroupMode::VOLTAGE),
                             .aux = 0,
                             .value = static_cast<float>(power[i] / largest * MAX_VOLTAGE_MV)};
    }
    return command;
}

/// left stick forward/back, right stick turns
MotorCommand arcade(const DriverInput& input) {
    double forward = readAxis(input, AXIS_LEFT_Y);
    double turn = readAxis(input, AXIS_RIGHT_X);

    std::array<double, 2> power{};
    power[LEFT_DRIVE_GROUP] = forward + turn;
    power[RIGHT_DRIVE_GROUP] = forward - turn;
    return toVoltageCommand(power);
}

/// left stick drives the left side, right stick drives the right side
MotorCommand tank(const DriverInput& input) {
    std::array<double, 2> power{};
    power[LEFT_DRIVE_GROUP] = readAxis(input, AXIS_LEFT_Y);
    power[RIGHT_DRIVE_GROUP] = readAxis(input, AXIS_RIGHT_Y);
    return toVoltageCommand(power);
}

MotorCommand hDrive(const DriverInput& input) {
    const double forward = readAxis(input, AXIS_LEFT_Y);
    const double strafe = readAxis(input, AXIS_LEFT_X);
    const double turn = readAxis(input, AXIS_RIGHT_X);
    return toVoltageCommand(std::array<double, 3>{forward + turn, forward - turn, strafe});
}

/// left stick forward/back and strafe, right stick turns
MotorCommand xDrive(const DriverInput& input) {
    double forward = readAxis(input, AXIS_LEFT_Y);
    double strafe = readAxis(input, AXIS_LEFT_X);
    double turn = readAxis(input, AXIS_RIGHT_X);

    // each wheel sits at 45 degrees, so strafing spins diagonal wheels the same way
    std::array<double, 4> power{};
    power[FRONT_LEFT_GROUP] = forward + strafe + turn;
    power[FRONT_RIGHT_GROUP] = forward - strafe - turn;
    power[BACK_LEFT_GROUP] = forward - strafe + turn;
    power[BACK_RIGHT_GROUP] = forward + strafe - turn;
    return toVoltageCommand(power);
}

} // namespace

MotorCommand ManualControl::command(const DriverInput& input) {
    return command(input, drivetrain::CONFIG.type, drivetrain::CONFIG.layout);
}

MotorCommand ManualControl::command(const DriverInput& input, drivetrain::Type type, drivetrain::Layout layout) {
    // no controller, so stop everything
    if (!input.connected) {
        return MotorCommand{};
    }

    switch (type) {
        case drivetrain::Type::Differential:
            if (layout == drivetrain::Layout::Tank) return tank(input);
            if (layout == drivetrain::Layout::Arcade) return arcade(input);
            return MotorCommand{};
        case drivetrain::Type::HDrive:
            return layout == drivetrain::Layout::Holonomic ? hDrive(input) : MotorCommand{};
        case drivetrain::Type::XDrive:
            return layout == drivetrain::Layout::Holonomic ? xDrive(input) : MotorCommand{};
        default:
            // unknown mode, so stop rather than guess
            return MotorCommand{};
    }
}

MotorCommand ControlModeCoordinator::select(RobotMode mode,
                                            const DriverInput& input) const {
    switch (mode) {
        case RobotMode::Manual:
            // the driver is in charge
            return ManualControl::command(input);

        case RobotMode::Autonomous:
        case RobotMode::Disabled:
        default:
            // no groups commanded, so MotorOutput brakes every group
            return MotorCommand{};
    }
}

} // namespace brain
