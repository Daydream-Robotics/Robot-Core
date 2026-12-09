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
    const char* name = tuningName(s_shown);

    // if the shown routine is the one sent to the Nano mark it ARMED
    const char* mark;
    if (s_armed == s_shown) {
        mark = " ARMED";
    }
    else {
        mark = "";
    }

    // shown routine, then what the three screen buttons do
    pros::lcd::print(TUNING_LCD_LINE, "Tune: %s%s", name, mark);
    pros::lcd::print(TUNING_LCD_LINE + 1, "<prev arm/disarm next>");
}

/**
 * @brief Sends the armed id to the Nano and redraws the menu.
 */
void sendArmed() {
    // if the link is set send the armed id
    if (s_link != nullptr) {
        s_link->setTuningId(s_armed);
    }

    // redraw so ARMED matches what was sent
    show();
}

/**
 * @brief Left screen button, shows the previous routine.
 */
void onLeft() {
    const uint8_t last = static_cast<uint8_t>(TuningId::COUNT) - 1;

    // if it's on the first routine wrap to the last
    if (s_shown <= 1) {
        s_shown = last;
    }
    else {
        --s_shown;
    }

    show();
}

/**
 * @brief Center screen button, arms the shown routine, or disarms if it's already armed.
 */
void onCenter() {
    // if the shown routine is armed disarm it, else arm it
    if (s_armed == s_shown) {
        s_armed = 0;
    }
    else {
        s_armed = s_shown;
    }

    sendArmed();
}

/**
 * @brief Right screen button, shows the next routine.
 */
void onRight() {
    const uint8_t last = static_cast<uint8_t>(TuningId::COUNT) - 1;

    // if it's on the last routine wrap to the first
    if (s_shown >= last) {
        s_shown = 1;
    }
    else {
        ++s_shown;
    }

    show();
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
