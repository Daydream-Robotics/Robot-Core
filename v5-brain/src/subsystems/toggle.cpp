#include "subsystems/toggle.hpp"

#include <cmath>
#include <mutex>

#include "config/constants/mechanismConstants.hpp"
#include "utils/mechanismMath.hpp"

namespace daydream {

Toggle::Toggle(
    pros::Controller& controller,
    pros::Motor& motor,
    pros::controller_digital_e_t forwardButton,
    pros::controller_digital_e_t reverseButton)
    : m_controller(controller),
      m_motor(motor),
      m_forwardButtonId(forwardButton),
      m_reverseButtonId(reverseButton) {}

void Toggle::initialize() {
    // mech angles count from wherever the mech sits now
    m_motor.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
    m_motor.tare_position();
    m_motor.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
    m_motor.set_current_limit(TOGGLE_CURRENT_LIMIT_MA);
    set(Direction::Stopped);
}

void Toggle::control() {
    m_forwardButton.reset();
    m_reverseButton.reset();

    while (!pros::competition::is_disabled() && !pros::competition::is_autonomous()) {
        const bool forwardHeld = m_controller.get_digital(m_forwardButtonId);
        const bool reverseHeld = m_controller.get_digital(m_reverseButtonId);

        // if both are held stop
        if (forwardHeld && reverseHeld) {
            m_forwardButton.reset();
            m_reverseButton.reset();
            set(Direction::Stopped);
        }
        else {
            const uint32_t nowMs = pros::millis();
            handleButton(m_forwardButton.update(forwardHeld, nowMs, TOGGLE_TAP_MS), Direction::Forward);
            handleButton(m_reverseButton.update(reverseHeld, nowMs, TOGGLE_TAP_MS), Direction::Reverse);
        }

        pros::delay(TOGGLE_LOOP_MS);
    }

    set(Direction::Stopped);
}

void Toggle::handleButton(TapHoldButton::Event event, Direction direction) {
    switch (event) {
        case TapHoldButton::Event::Held:
            set(direction);
            break;
        case TapHoldButton::Event::Tapped:
        case TapHoldButton::Event::DoubleTapped:
            tapTurn(direction);
            break;
        case TapHoldButton::Event::Released:
            set(Direction::Stopped);
            break;
        case TapHoldButton::Event::Up:
            break;
    }
}

void Toggle::tapTurn(Direction direction) {
    if (direction == Direction::Stopped) {
        return;
    }

    const double rawDeg = m_motor.get_position();
    if (!std::isfinite(rawDeg)) {
        const uint32_t nowMs = pros::millis();
        if (!m_hasPrintedLcd || nowMs - m_lastLcdMs >= TOGGLE_LCD_MS) {
            pros::lcd::print(TOGGLE_LCD_LINE, "ERR: Toggle motor disconnected!");
            m_lastLcdMs = nowMs;
            m_hasPrintedLcd = true;
        }
        return;
    }

    // the motor turns TOGGLE_GEAR_RATIO times per mech turn
    const double mechDeg = rawDeg / TOGGLE_GEAR_RATIO;
    const double targetDeg = mechanisms::toggleNextEndDeg(mechDeg, direction == Direction::Forward);
    m_motor.move_absolute(targetDeg * TOGGLE_GEAR_RATIO, TOGGLE_TAP_RPM);
    std::lock_guard<pros::Mutex> lock(m_directionMutex);
    m_direction = direction;
}

void Toggle::set(Direction direction) {
    {
        std::lock_guard<pros::Mutex> lock(m_directionMutex);
        m_direction = direction;
    }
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
    std::lock_guard<pros::Mutex> lock(m_directionMutex);
    return m_direction;
}

}
