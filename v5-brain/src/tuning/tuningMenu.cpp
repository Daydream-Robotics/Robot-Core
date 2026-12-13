#include "tuning/tuningMenu.hpp"

#include <cstdint>
#include <mutex>

#include "config/constants.h"
#include "pros/llemu.hpp"
#include "pros/rtos.hpp"
#include "tuning/tuningIds.hpp"

namespace {

SerialLink* s_link = nullptr; ///< link the armed id is sent through, set by initialize()
uint8_t s_shown = 1; ///< TuningId the screen is on, NONE is skipped
uint8_t s_armed = 0; ///< TuningId sent to the Nano, 0 = none
pros::Mutex s_menuMutex; ///< guards s_link, s_shown and s_armed

/**
 * @brief Shown and armed ids copied out under s_menuMutex so the screen is drawn without holding it.
 */
struct MenuState {
    uint8_t shown; ///< copy of s_shown
    uint8_t armed; ///< copy of s_armed
};

/**
 * @brief Copies the shown and armed ids. Call with s_menuMutex held.
 *
 * @return MenuState The current s_shown and s_armed.
 */
MenuState snapshot() {
    return MenuState{s_shown, s_armed};
}

/**
 * @brief Prints the shown routine and whether it's armed on TUNING_LCD_LINE, and the button hints under it.
 *
 * @param state Shown and armed ids to draw.
 */
void show(MenuState state) {
    const char* name = tuningName(state.shown);

    // if the shown routine is the one sent to the Nano mark it ARMED
    const char* mark;
    if (state.armed == state.shown) {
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
 * @brief Sends the armed id to the Nano. Call with s_menuMutex held.
 *
 * @return MenuState The shown and armed ids to redraw with show() so ARMED matches what was sent.
 */
MenuState sendArmed() {
    // if the link is set send the armed id
    if (s_link != nullptr) {
        s_link->setTuningId(s_armed);
    }

    return snapshot();
}

/**
 * @brief Left screen button, shows the previous routine.
 */
void onLeft() {
    const uint8_t last = static_cast<uint8_t>(TuningId::COUNT) - 1;
    MenuState state;

    {
        std::lock_guard<pros::Mutex> lock(s_menuMutex);

        // if it's on the first routine wrap to the last
        if (s_shown <= 1) {
            s_shown = last;
        }
        else {
            --s_shown;
        }

        state = snapshot();
    }

    show(state);
}

/**
 * @brief Center screen button, arms the shown routine, or disarms if it's already armed.
 */
void onCenter() {
    MenuState state;

    {
        std::lock_guard<pros::Mutex> lock(s_menuMutex);

        // if the shown routine is armed disarm it, else arm it
        if (s_armed == s_shown) {
            s_armed = 0;
        }
        else {
            s_armed = s_shown;
        }

        state = sendArmed();
    }

    show(state);
}

/**
 * @brief Right screen button, shows the next routine.
 */
void onRight() {
    const uint8_t last = static_cast<uint8_t>(TuningId::COUNT) - 1;
    MenuState state;

    {
        std::lock_guard<pros::Mutex> lock(s_menuMutex);

        // if it's on the last routine wrap to the first
        if (s_shown >= last) {
            s_shown = 1;
        }
        else {
            ++s_shown;
        }

        state = snapshot();
    }

    show(state);
}

}

namespace tuningMenu {

void initialize(SerialLink& link) {
    // if the menu is off leave the screen buttons alone
    if (!TUNING_MENU_ENABLED) {
        return;
    }

    // tell the Nano nothing is armed
    MenuState state;
    {
        std::lock_guard<pros::Mutex> lock(s_menuMutex);
        s_link = &link;
        state = sendArmed();
    }

    // draw the menu
    show(state);

    // left, center and right screen buttons
    pros::lcd::register_btn0_cb(onLeft);
    pros::lcd::register_btn1_cb(onCenter);
    pros::lcd::register_btn2_cb(onRight);
}

void disarm() {
    MenuState state;

    {
        std::lock_guard<pros::Mutex> lock(s_menuMutex);

        // if nothing is armed there's nothing to send
        if (s_armed == 0) {
            return;
        }

        s_armed = 0;
        state = sendArmed();
    }

    show(state);
}

}
