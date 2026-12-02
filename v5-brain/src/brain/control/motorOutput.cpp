/** @file motorOutput.cpp
 *  @brief Applies MotorCommand values to the configured PROS motor groups.
 */

#include "brain/control/motorOutput.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace brain {

MotorOutput::MotorOutput(pros::MotorGroup* const* groups, std::size_t groupCount)
    : m_groups(groups), m_groupCount(groupCount) {}

void MotorOutput::apply(const MotorCommand& command) {
    if (m_groups == nullptr) return;
    for (std::size_t i = 0; i < m_groupCount; ++i) {
        pros::MotorGroup* group = m_groups[i];

        if (group == nullptr) {
            continue; // skip null pointers
        }

        if (i >= command.groupCount || i >= command.groups.size()) {
            group->brake(); // stop if no command for this group
            continue;
        }
            
        const packets::GroupCmd& groupCommand = command.groups[i];
        // never send a NaN or infinite set point to a motor
        if (!std::isfinite(GROUP_COMMAND.value)) {
            group->brake();
            continue;
        }

        switch (static_cast<packets::GroupMode>(groupCommand.mode)) {
            case packets::GroupMode::VOLTAGE:
                group->move_voltage(static_cast<std::int32_t>(std::lround(groupCommand.value)));
                break;
            case packets::GroupMode::VELOCITY:
                group->move_velocity(static_cast<std::int32_t>(std::lround(groupCommand.value))); 
                break;
            case packets::GroupMode::POSITION:
                group->move_absolute(groupCommand.value, groupCommand.aux);
                break;
            case packets::GroupMode::STOP:
            default:
                group->brake();
                break;
        }
    }
}

void MotorOutput::stop() {
    if (m_groups == nullptr) return;
    for (std::size_t i = 0; i < m_groupCount; ++i) {
        pros::MotorGroup* group = m_groups[i];
        if (group == nullptr) {
            continue; // skip null pointers
        }
        group->brake();
    }
}

} // namespace brain
