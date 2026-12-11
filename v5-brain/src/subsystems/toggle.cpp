#include "subsystems/toggle.hpp"

#include <algorithm>
#include <cmath>

#include "config/constants.h"

namespace daydream {

namespace {

/**
 * @brief Finds the next end angle (TOGGLE_START_DEG or TOGGLE_END_DEG plus any number of turns) one way from a mech angle.
 *
 * @param mechDeg Mech angle to start from (deg, not wrapped).
 * @param forward true to look forward, false to look backward.
 * @return double The next end angle (deg, not wrapped).
 */
double nextEndAngle(double mechDeg, bool forward) {
    double best = forward ? INFINITY : -INFINITY;
    for (double endDeg : {TOGGLE_START_DEG, TOGGLE_END_DEG}) {
        // if forward take the first copy of this angle ahead, otherwise the first one behind
        // an angle within the tolerance counts as where it already is, so it's skipped
        if (forward) {
            const double turns = std::floor((mechDeg + TOGGLE_STOP_TOLERANCE_DEG - endDeg) / 360.0) + 1.0;
            best = std::min(best, endDeg + turns * 360.0);
        }
        else {
            const double turns = std::ceil((mechDeg - TOGGLE_STOP_TOLERANCE_DEG - endDeg) / 360.0) - 1.0;
            best = std::max(best, endDeg + turns * 360.0);
        }
    }
    return best;
}

}

Toggle::Toggle(
    pros::Controller& controller,
    pros::Motor& motor,
    pros::controller_digital_e_t forwardButton,
    pros::controller_digital_e_t reverseButton)
    : m_controller(controller),
      m_motor(motor),
      m_forwardButton(forwardButton),
      m_reverseButton(reverseButton) {}

void Toggle::initialize() {
    // mech angles count from wherever the mech sits now
    m_motor.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
    m_motor.tare_position();
    m_motor.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
    set(Direction::Stopped);
}

void Toggle::control() {
    m_forwardPressMs = 0;
    m_reversePressMs = 0;

    while (!pros::competition::is_disabled() && !pros::competition::is_autonomous()) {
        const bool forwardHeld = m_controller.get_digital(m_forwardButton);
        const bool reverseHeld = m_controller.get_digital(m_reverseButton);

        // if both are held don't fight, stop
        if (forwardHeld && reverseHeld) {
            m_forwardPressMs = 0;
            m_reversePressMs = 0;
            set(Direction::Stopped);
        }
        else {
            handleButton(m_forwardButton, m_forwardPressMs, Direction::Forward);
            handleButton(m_reverseButton, m_reversePressMs, Direction::Reverse);
        }

        pros::delay(TOGGLE_LOOP_MS);
    }

    set(Direction::Stopped);
}

void Toggle::handleButton(pros::controller_digital_e_t button, uint32_t& pressStartMs, Direction direction) {
    // if it's held spin, and note when the press started
    if (m_controller.get_digital(button)) {
        if (pressStartMs == 0) {
            pressStartMs = std::max<uint32_t>(pros::millis(), 1);
        }
        set(direction);
        return;
    }

    // if it was just released a short press does a tap turn, a long one stops where it is
    if (pressStartMs != 0) {
        const uint32_t heldMs = pros::millis() - pressStartMs;
        pressStartMs = 0;
        if (heldMs < static_cast<uint32_t>(TOGGLE_TAP_MS)) {
            tapTurn(direction);
        }
        else {
            set(Direction::Stopped);
        }
    }
}

void Toggle::tapTurn(Direction direction) {
    if (direction == Direction::Stopped) {
        return;
    }
    // the motor turns TOGGLE_GEAR_RATIO times per mech turn
    const double mechDeg = m_motor.get_position() / TOGGLE_GEAR_RATIO;
    const double targetDeg = nextEndAngle(mechDeg, direction == Direction::Forward);
    m_motor.move_absolute(targetDeg * TOGGLE_GEAR_RATIO, TOGGLE_TAP_RPM);
    m_direction = direction;
}

void Toggle::set(Direction direction) {
    m_direction = direction;
    switch (direction) {
        case Direction::Forward:
            m_motor.move_voltage(TOGGLE_MV);
            break;
        case Direction::Reverse:
            m_motor.move_voltage(-TOGGLE_MV);
            break;
        case Direction::Stopped:
            m_motor.brake();
            break;
    }
}

Toggle::Direction Toggle::direction() const {
    return m_direction;
}

}
