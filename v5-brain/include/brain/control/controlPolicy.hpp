/** @file controlPolicy.hpp
 *  @brief Interfaces for converting operator input into motor commands.
 */

#pragma once

#include "brain/types.hpp"
#include "config/linkConstants.hpp"

namespace brain {

/** @brief Maps a driver-input snapshot to the manual motor command. */
class ManualControl {
public:
    /** @brief Produce the motor command requested by the current driver input.
     *  @param input Controller snapshot to interpret.
     *  @return Motor-group command for manual operation.
     */
    static MotorCommand command(const DriverInput& input);
    /** @brief Produce a manual command for an explicit drivetrain and layout.
     *  @param input Controller snapshot to interpret.
     *  @param type Physical drivetrain type.
     *  @param layout Controller layout for the drivetrain.
     *  @return Motor command, or a stop command for an incompatible layout.
     */
    static MotorCommand command(const DriverInput& input, drivetrain::Type type, drivetrain::Layout layout);
};

/** @brief Selects the command source appropriate for the robot's current mode. */
class ControlModeCoordinator {
public:
    /** @brief Select a local motor command using mode and operator input.
     *  @param mode Current robot mode.
     *  @param input Latest driver input, used when the selected mode requires it.
     *  @return Motor command selected for the current mode and available inputs.
     */
    MotorCommand select(RobotMode mode,
                        const DriverInput& input) const;
};

} // namespace brain
