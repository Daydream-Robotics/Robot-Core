#include "subsystems/cascade.hpp"

#include <algorithm>

#include "config/constants.h"

namespace daydream {

Cascade::Cascade(
    pros::Controller& controller,
    pros::MotorGroup& motors,
    pros::controller_digital_e_t upButton,
    pros::controller_digital_e_t downButton)
    : m_controller(controller),
      m_motors(motors),
      m_upButton(upButton),
      m_downButton(downButton) {}

void Cascade::initialize() {
    // heights count from wherever the cascade sits now, in motor degrees
    m_motors.set_encoder_units_all(pros::E_MOTOR_ENCODER_DEGREES);
    m_motors.tare_position_all();
    m_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
}

void Cascade::control() {
    m_upPressMs = 0;
    m_downPressMs = 0;

    while (!pros::competition::is_disabled() && !pros::competition::is_autonomous()) {
        const bool upHeld = m_controller.get_digital(m_upButton);
        const bool downHeld = m_controller.get_digital(m_downButton);

        // if both are held don't fight, stop
        if (upHeld && downHeld) {
            m_upPressMs = 0;
            m_downPressMs = 0;
            stop();
        }
        else {
            handleButton(m_upButton, m_upPressMs, CASCADE_MANUAL_MV, CASCADE_MAX_DEG);
            handleButton(m_downButton, m_downPressMs, -CASCADE_MANUAL_MV, CASCADE_MIN_DEG);
        }

        pros::lcd::print(CASCADE_LCD_LINE, "Cascade: %.0f deg", height());
        pros::delay(CASCADE_LOOP_MS);
    }

    stop();
}

void Cascade::handleButton(pros::controller_digital_e_t button, uint32_t& pressStartMs, int mv, double limitDeg) {
    // if it's held move, and note when the press started
    if (m_controller.get_digital(button)) {
        if (pressStartMs == 0) {
            pressStartMs = std::max<uint32_t>(pros::millis(), 1);
        }
        setVoltage(mv);
        return;
    }

    // if it was just released a short press goes to the limit, a long one stops where it is
    if (pressStartMs != 0) {
        const uint32_t heldMs = pros::millis() - pressStartMs;
        pressStartMs = 0;
        if (heldMs < static_cast<uint32_t>(CASCADE_TAP_MS)) {
            moveTo(limitDeg);
        }
        else {
            stop();
        }
    }
}

void Cascade::setVoltage(int mv) {
    // if it's at a limit don't drive further past it
    const double h = height();
    if ((mv > 0 && h >= CASCADE_MAX_DEG) || (mv < 0 && h <= CASCADE_MIN_DEG)) {
        stop();
        return;
    }
    m_motors.move_voltage(mv);
}

void Cascade::moveTo(double deg) {
    m_motors.move_absolute(std::clamp(deg, CASCADE_MIN_DEG, CASCADE_MAX_DEG), CASCADE_AUTO_RPM);
}

void Cascade::stop() {
    m_motors.brake();
}

double Cascade::height() const {
    return m_motors.get_position();
}

}
