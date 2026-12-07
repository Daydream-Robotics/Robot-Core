#include "tuning/tuningMenu.hpp"

#include <cstdint>

#include "config/constants.h"
#include "pros/llemu.hpp"
#include "tuning/tuningIds.hpp"

namespace {

SerialLink* s_link = nullptr; ///< link the armed id is sent through, set by initialize()
uint8_t s_shown = 1; ///< TuningId the screen is on, NONE is skipped
uint8_t s_armed = 0; ///< TuningId sent to the Nano, 0 = none

/**
 * @brief Prints the shown routine and whether it's armed on TUNING_LCD_LINE, and the button hints under it.
 */
void show() {
    // TODO(#193): 1. print "Tune: <tuningName(s_shown)>" on TUNING_LCD_LINE, with " ARMED" if s_armed is s_shown
    // TODO(#193): 2. print "<prev   arm/disarm   next>" on the line under it
}

/**
 * @brief Sends the armed id to the Nano and redraws the menu.
 */
void sendArmed() {
    // TODO(#193): 1. if s_link is set call s_link->setTuningId(s_armed)
    // TODO(#193): 2. show()
}

/**
 * @brief Left screen button, shows the previous routine.
 */
void onLeft() {
    // TODO(#193): 1. step s_shown down by one, from 1 wrap to the last id (TuningId::COUNT - 1)
    // TODO(#193): 2. show()
}

/**
 * @brief Center screen button, arms the shown routine, or disarms if it's already armed.
 */
void onCenter() {
    // TODO(#193): 1. if s_armed is s_shown set s_armed to 0, else set it to s_shown
    // TODO(#193): 2. sendArmed()
}

/**
 * @brief Right screen button, shows the next routine.
 */
void onRight() {
    // TODO(#193): 1. step s_shown up by one, past the last id wrap to 1
    // TODO(#193): 2. show()
}

}

namespace tuningMenu {

void initialize(SerialLink& link) {
    // TODO(#193): 1. if TUNING_MENU_ENABLED is false return, the screen buttons stay free
    // TODO(#193): 2. save &link to s_link
    // TODO(#193): 3. pros::lcd::register_btn0_cb(onLeft), register_btn1_cb(onCenter), register_btn2_cb(onRight)
    // TODO(#193): 4. sendArmed() so the Nano starts with nothing armed and the menu is drawn
    (void)link;
    (void)onLeft;
    (void)onCenter;
    (void)onRight;
}

void disarm() {
    // TODO(#193): 1. if nothing is armed return
    // TODO(#193): 2. set s_armed to 0 and sendArmed()
}

}
