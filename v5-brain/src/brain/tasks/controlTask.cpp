/**
 * @file controlTask.cpp
 * @brief Periodic control loop selecting commands and driving motor outputs.
 */

#include "brain/tasks/controlTask.hpp"

#include <cstdint>

namespace brain {

namespace {

/// Default control loop period in milliseconds (matches default 10 ms protocol tick).
constexpr std::uint32_t CONTROL_PERIOD_MS = 10;

constexpr std::uint32_t DRIVER_INPUT_TIMEOUT_MS = 100;

/// Poll interval in milliseconds while waiting for the task to exit cleanly.
constexpr std::uint32_t STOP_POLL_MS = 2;

/// Maximum wait time in milliseconds before forcing task teardown on stop().
constexpr std::uint32_t STOP_TIMEOUT_MS = 100;

/// Task name registered with the PROS RTOS scheduler.
constexpr const char* CONTROL_TASK_NAME = "BrainControl";

} // namespace

ControlTask::ControlTask(ControlModeCoordinator& coordinator,
                         MotorOutput& output,
                         BrainStateMailbox& states)
    : coordinator_(coordinator),
      output_(output),
      states_(states) {}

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

        const bool freshInput = hasState &&
            static_cast<std::uint32_t>(pros::millis() - state.driver.sampledAtMs) < DRIVER_INPUT_TIMEOUT_MS;
        const DriverInput driverInput = freshInput ? state.driver : DriverInput{};

        const RobotMode currentMode = mode_.load();
        const MotorCommand selectedCommand =
            coordinator_.select(currentMode, driverInput);

        output_.apply(selectedCommand);

        pros::Task::delay_until(&now, CONTROL_PERIOD_MS);
    }

    output_.stop();
}

} // namespace brain
