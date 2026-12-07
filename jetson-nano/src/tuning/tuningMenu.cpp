#include "tuning/tuningMenu.hpp"

#include <iostream>
#include <utility>

#include "config/constants.h"

namespace {

/// @brief rumble pattern indices in the brain's RUMBLE_PATTERNS table
constexpr uint8_t RUMBLE_STEP = 0; ///< "." when the shown routine changes
constexpr uint8_t RUMBLE_ARM = 1; ///< "-" when a routine is armed
constexpr uint8_t RUMBLE_DISARM = 2; ///< ".." when the menu is disarmed

}

TuningMenu::TuningMenu(SerialLink& link, EkfLoop& ekf)
    : m_link(link), m_ekf(ekf) {}

void TuningMenu::poll() {
    // TODO(#193): 1. return if TUNING_MENU_ENABLED is false or there's no latestSample()
    // TODO(#193): 2. return if the sample isn't DISABLED, the buttons drive the robot in opcontrol
    // TODO(#193): 3. pressed = buttons set now but not in m_prevButtons, then save the buttons to m_prevButtons
    // TODO(#193): 4. if L1 is held and RIGHT or LEFT was pressed move m_shown one up or down, wrapping at TUNING_ROUTINE_COUNT, announce(RUMBLE_STEP)
    // TODO(#193): 5. if L1 is held and A was pressed set m_armed to m_shown and announce(RUMBLE_ARM)
    // TODO(#193): 6. if L1 is held and B was pressed clear m_armed and announce(RUMBLE_DISARM)
    (void)RUMBLE_STEP;
    (void)RUMBLE_ARM;
    (void)RUMBLE_DISARM;
}

bool TuningMenu::armed() const {
    return m_armed.has_value();
}

bool TuningMenu::runArmed(std::function<bool()> over) {
    // TODO(#193): 1. return false if nothing is armed, else take the index and clear m_armed
    // TODO(#193): 2. print the routine's name and what it tunes
    // TODO(#193): 3. build a TuningContext{m_link, m_ekf, std::move(over)} and call the routine through its run pointer
    // TODO(#193): 4. stop every drive group, a routine that stopped early can leave a voltage set
    // TODO(#193): 5. print whether it finished and return that
    (void)over;
    (void)m_ekf;
    return false;
}

void TuningMenu::announce(uint8_t pattern) {
    // TODO(#193): 1. m_link.request(packets::Request::CONTROLLER_RUMBLE, 0, pattern)
    // TODO(#193): 2. print "Tuning: <index> <name>" and "(armed)" if m_armed is the shown one
    (void)pattern;
}
