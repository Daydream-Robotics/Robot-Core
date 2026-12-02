/**
 * @file controlTask.cpp
 * @brief Periodic control loop selecting commands and driving motor outputs.
 */

#include "brain/tasks/controlTask.hpp"

#include <cstdint>

#include "protocol/packets.hpp"

namespace brain {

namespace {

/// Default control loop period in milliseconds (matches default 10 ms protocol tick).
constexpr std::uint32_t CONTROL_PERIOD_MS = 10;

/// Poll interval in milliseconds while waiting for the task to exit cleanly.
constexpr std::uint32_t STOP_POLL_MS = 2;

/// Maximum wait time in milliseconds before forcing task teardown on stop().
constexpr std::uint32_t STOP_TIMEOUT_MS = 100;

/// Task name registered with the PROS RTOS scheduler.
constexpr const char* CONTROL_TASK_NAME = "BrainControl";

/**
 * @brief Determine whether the Nano communication link is healthy for autonomous control.
 *
 * @param hasState True if a valid BrainState snapshot has been published.
 * @param state Latest BrainState snapshot from the acquisition task.
 * @param hasNanoCommand True if at least one NanoCommand has been received.
 * @param nanoCommand Latest NanoCommand snapshot from the communication task.
 * @return True when a valid Nano command exists and neither watchdog nor boot flags indicate link loss.
 */
bool isNanoLinkHealthy(bool hasState,
                       const BrainState& state,
                       bool hasNanoCommand,
                       const NanoCommand& nanoCommand) {
    if (!hasNanoCommand || !nanoCommand.valid) {
        return false;
    }

    if (!hasState) {
        return false;
    }

    const std::uint8_t unhealthyMask =
        static_cast<std::uint8_t>(packets::status::WATCHDOG | packets::status::BOOTED);
    return (state.statusFlags & unhealthyMask) == 0;
}

} // namespace

ControlTask::ControlTask(ControlModeCoordinator& coordinator,
                         MotorOutput& output,
                         BrainStateMailbox& states,
                         NanoCommandMailbox& commands)
    : coordinator_(coordinator),
      output_(output),
      states_(states),
      commands_(commands) {}

ControlTask::~ControlTask() {
    stop();
}

void ControlTask::start() {
    if (running_.exchange(true)) {
        return;
    }

    task_ = std::make_unique<pros::Task>(
        [this]() { run(); },
        TASK_PRIORITY_DEFAULT,
        TASK_STACK_DEPTH_DEFAULT,
        CONTROL_TASK_NAME);
}

void ControlTask::stop() {
    running_.store(false);

    if (task_) {
        std::uint32_t elapsedMs = 0;
        while (task_->get_state() != pros::E_TASK_STATE_DELETED &&
               task_->get_state() != pros::E_TASK_STATE_INVALID &&
               elapsedMs < STOP_TIMEOUT_MS) {
            pros::delay(STOP_POLL_MS);
            elapsedMs += STOP_POLL_MS;
        }
        task_.reset();
    }

    output_.stop();
}

void ControlTask::setMode(RobotMode mode) {
    mode_.store(mode);
}

void ControlTask::run() {
    std::uint32_t now = pros::millis();

    while (running_.load()) {
        BrainState state{};
        const bool hasState = states_.read(state);

        NanoCommand nanoCommand{};
        const bool hasNanoCommand = commands_.read(nanoCommand);

        const DriverInput driverInput = hasState ? state.driver : DriverInput{};
        const NanoCommand* nanoCommandPtr = hasNanoCommand ? &nanoCommand : nullptr;
        const bool linkHealthy =
            isNanoLinkHealthy(hasState, state, hasNanoCommand, nanoCommand);

        const RobotMode currentMode = mode_.load();
        const MotorCommand selectedCommand =
            coordinator_.select(currentMode, driverInput, nanoCommandPtr, linkHealthy);

        output_.apply(selectedCommand);

        pros::Task::delay_until(&now, CONTROL_PERIOD_MS);
    }

    output_.stop();
}

} // namespace brain
