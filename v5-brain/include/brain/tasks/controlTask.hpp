/**
 * @file controlTask.hpp
 * @brief Periodic task that selects commands and applies motor output.
 */

#pragma once

#include <atomic>
#include <memory>

#include "pros/rtos.hpp"

#include "brain/control/controlPolicy.hpp"
#include "brain/control/motorOutput.hpp"
#include "brain/mailboxes.hpp"

namespace brain {

/**
 * @brief Coordinates control-mode selection and motor output in its own task.
 *
 * Periodically reads the latest @ref BrainState snapshot,
 * delegates command selection to @ref ControlModeCoordinator,
 * and applies the resulting @ref MotorCommand via @ref MotorOutput.
 */
class ControlTask {
public:
    /**
     * @brief Bind command selection, output, and task mailboxes.
     *
     * @param coordinator Selects local command behavior.
     * @param output Applies selected commands to the motor groups.
     * @param states Source mailbox for current BrainState values.
     * @note Referenced objects must outlive this task.
     */
    ControlTask(ControlModeCoordinator& coordinator,
                MotorOutput& output,
                BrainStateMailbox& states);

    /**
     * @brief Stop the control loop and clean up task resources on destruction.
     */
    ~ControlTask();

    /** @brief Copy construction is disabled for an active task. */
    ControlTask(const ControlTask&) = delete;
    /** @brief Copy assignment is disabled for an active task. */
    ControlTask& operator=(const ControlTask&) = delete;

    /**
     * @brief Start the control loop.
     *
     * Spawns the underlying PROS task if it is not already running.
     */
    void start();

    /**
     * @brief Stop the control loop and wait for its task to exit.
     *
     * Signals the loop to exit, waits for task termination, and places all
     * motor groups into their stopped state.
     */
    void stop();

    /**
     * @brief Change the mode used by command selection.
     *
     * @param mode New control mode.
     */
    void setMode(RobotMode mode);

private:
    /**
     * @brief Read current state, select a command, and apply it repeatedly.
     */
    void run();

    /// Non-owning command-selection policy.
    ControlModeCoordinator& m_coordinator;
    /// Non-owning motor output adapter.
    MotorOutput& m_output;
    /// Source of current controller and sensor state.
    BrainStateMailbox& m_states;
    /// Active operating mode shared safely with the task loop.
    std::atomic<RobotMode> m_mode{RobotMode::Disabled};
    /// Lifecycle flag indicating whether the periodic loop should continue running.
    std::atomic<bool> m_running{false};
    /// PROS task handle; empty when the control loop is stopped.
    std::unique_ptr<pros::Task> m_task;
};

} // namespace brain
