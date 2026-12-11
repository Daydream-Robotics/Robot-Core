#include "subsystems/cascade.hpp"

#include <algorithm>
#include <cmath>

#include "config/constants.h"

namespace daydream {

namespace {

/**
 * @brief Averages encoder readings, dropping the one farthest from the rest when there are 3 or more.
 *
 * @param values Readings (motor deg), not empty.
 * @return double The average of the n-1 readings that agree most, or of all of them if there are fewer than 3.
 */
double closestAverage(std::vector<double> values) {
    std::sort(values.begin(), values.end());

    // if there are 3 or more drop the lowest or highest, whichever leaves the smaller spread
    if (values.size() >= 3) {
        const double spreadWithoutLowest = values.back() - values[1];
        const double spreadWithoutHighest = values[values.size() - 2] - values.front();
        if (spreadWithoutLowest < spreadWithoutHighest) {
            values.erase(values.begin());
        }
        else {
            values.pop_back();
        }
    }

    double sum = 0.0;
    for (double value : values) {
        sum += value;
    }
    return sum / static_cast<double>(values.size());
}

}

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
    // one motor per port so an unplugged one doesn't stop the others
    m_motorList.clear();
    for (std::int8_t port : m_motors.get_port_all()) {
        m_motorList.emplace_back(port);
    }

    // heights count from wherever the cascade sits now, in motor degrees
    for (pros::Motor& motor : m_motorList) {
        motor.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
        motor.tare_position();
        motor.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
    }
    m_lastHeightDeg = 0.0;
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

    // if it was just released a short press goes to the limit when taps are on, otherwise it stops where it is
    if (pressStartMs != 0) {
        const uint32_t heldMs = pros::millis() - pressStartMs;
        pressStartMs = 0;
        if (CASCADE_TAP_ENABLED && heldMs < static_cast<uint32_t>(CASCADE_TAP_MS)) {
            moveTo(limitDeg);
        }
        else {
            stop();
        }
    }
}

void Cascade::setVoltage(int mv) {
    // if limits are on and it's at one don't drive further past it
    const double h = height();
    if (CASCADE_LIMITS_ENABLED && ((mv > 0 && h >= CASCADE_MAX_DEG) || (mv < 0 && h <= CASCADE_MIN_DEG))) {
        stop();
        return;
    }
    for (pros::Motor& motor : m_motorList) {
        motor.move_voltage(mv);
    }
}

void Cascade::moveTo(double deg) {
    const double distanceDeg = std::clamp(deg, CASCADE_MIN_DEG, CASCADE_MAX_DEG) - height();
    // move each plugged in motor the same distance from where it is, an unplugged one reads infinity
    for (pros::Motor& motor : m_motorList) {
        const double positionDeg = motor.get_position();
        if (std::isfinite(positionDeg)) {
            motor.move_absolute(positionDeg + distanceDeg, CASCADE_AUTO_RPM);
        }
    }
}

void Cascade::stop() {
    for (pros::Motor& motor : m_motorList) {
        motor.brake();
    }
}

double Cascade::height() const {
    // read every plugged in motor, an unplugged one reads infinity
    std::vector<double> positions;
    for (const pros::Motor& motor : m_motorList) {
        const double positionDeg = motor.get_position();
        if (std::isfinite(positionDeg)) {
            positions.push_back(positionDeg);
        }
    }

    // if none are plugged in keep the last height
    if (!positions.empty()) {
        m_lastHeightDeg = closestAverage(positions);
    }
    return m_lastHeightDeg;
}

}
