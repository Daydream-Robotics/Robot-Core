#include "subsystems/drivetrain.hpp"

#include "config/constants/driveConstants.hpp"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "liblvgl/llemu.hpp"

namespace daydream {

Drivetrain::Drivetrain(
    pros::Controller& controller,
    pros::MotorGroup& leftMotors,
    pros::MotorGroup& rightMotors)
    : m_controller(controller),
      m_leftMotors(leftMotors),
      m_rightMotors(rightMotors) {}

void Drivetrain::initialize() {
    m_leftMotors.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
    m_rightMotors.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
    m_leftMotors.set_current_limit_all(DRIVE_CURRENT_LIMIT_MA);
    m_rightMotors.set_current_limit_all(DRIVE_CURRENT_LIMIT_MA);
}

void Drivetrain::control() {
    setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    while (!pros::competition::is_disabled() && !pros::competition::is_autonomous()) {
        const int forward = m_controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        const int turn = m_controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        const int left = forward + turn;
        const int right = forward - turn;

        m_leftMotors.move_voltage(std::abs(left) > DEADZONE ? left * 12000 / 127 : 0);
        m_rightMotors.move_voltage(std::abs(right) > DEADZONE ? right * 12000 / 127 : 0);

        // every DRIVE_LCD_MS show each motor's fault bits and temperature, in port order
        const uint32_t now = pros::millis();
        if (now - m_lastLcdMs >= DRIVE_LCD_MS) {
            m_lastLcdMs = now;
            printMotors(DRIVE_LCD_LINE, "L", m_leftMotors);
            printMotors(DRIVE_LCD_LINE + 1, "R", m_rightMotors);
        }

        pros::delay(20);
    }

    stop();
}

void Drivetrain::printMotors(int line, const char* side, pros::MotorGroup& motors) {
    const std::vector<std::int8_t> ports = motors.get_port_all();
    const std::vector<std::uint32_t> faults = motors.get_faults_all();
    const std::vector<double> temps = motors.get_temperature_all();
    // one "port:faults/temperature" entry per motor, a missing motor reads as -
    std::string text = side;
    for (std::size_t i = 0; i < ports.size(); i++) {
        char entry[24];
        if (i < faults.size() && i < temps.size() && faults[i] != static_cast<std::uint32_t>(PROS_ERR)) {
            std::snprintf(entry, sizeof(entry), " %d:%u/%.0fC", std::abs(ports[i]), static_cast<unsigned>(faults[i]), temps[i]);
        }
        else {
            std::snprintf(entry, sizeof(entry), " %d:-", std::abs(ports[i]));
        }
        text += entry;
    }
    pros::lcd::print(line, "%s", text.c_str());
}

void Drivetrain::setVelocity(double left, double right) {
    m_leftMotors.move_velocity(left);
    m_rightMotors.move_velocity(right);
}

void Drivetrain::setBrakeMode(pros::motor_brake_mode_e_t mode) {
    m_leftMotors.set_brake_mode_all(mode);
    m_rightMotors.set_brake_mode_all(mode);
}

void Drivetrain::stop() {
    setVelocity(0.0, 0.0);
}

} // namespace daydream
