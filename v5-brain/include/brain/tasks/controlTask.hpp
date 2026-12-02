/**
 * @file controlTask.hpp
 * @brief Periodic task that selects commands and applies motor output.
 */

#pragma once

#include "brain/control/controlPolicy.hpp"
#include "brain/control/motorOutput.hpp"
#include "brain/mailboxes.hpp"

#include "pros/rtos.hpp"

#include <atomic>
#include <memory>

namespace brain {

/**
 * @brief Coordinates control-mode selection and motor output in its own task.
 *
 * Periodically reads the latest @ref BrainState and @ref NanoCommand snapshots,
 * evaluates link health, delegates command selection to @ref ControlModeCoordinator,
 * and applies the resulting @ref MotorCommand via @ref MotorOutput.
 */
class ControlTask {
public:
    /**
     * @brief Bind command selection, output, and task mailboxes.
     *
     * @param coordinator Selects manual or Nano command behavior.
     * @param output Applies selected commands to the motor groups.
     * @param states Source mailbox for current BrainState values.
     * @param commands Source mailbox for NanoCommand values.
     * @note Referenced objects must outlive this task.
     */
    ControlTask(ControlModeCoordinator& coordinator,
                MotorOutput& output,
                BrainStateMailbox& states,
                NanoCommandMailbox& commands);

    /**
     * @brief Stop the control loop and clean up task resources on destruction.
     */
    ~ControlTask();

    ControlTask(const ControlTask&) = delete;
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
    ControlModeCoordinator& coordinator_;
    /// Non-owning motor output adapter.
    MotorOutput& output_;
    /// Source of current controller and sensor state.
    BrainStateMailbox& states_;
    /// Source of the latest command received from the Nano.
    NanoCommandMailbox& commands_;

    /// Active operating mode shared safely with the task loop.
    std::atomic<RobotMode> mode_{RobotMode::Disabled};
    /// Lifecycle flag indicating whether the periodic loop should continue running.
    std::atomic<bool> running_{false};
    /// PROS task handle; empty when the control loop is stopped.
    std::unique_ptr<pros::Task> task_;
};

} // namespace brain
