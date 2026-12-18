#pragma once

#include "subsystems/subsystem.hpp"

#include "api.h"

namespace daydream {

class Drivetrain : public Subsystem {
public:
    Drivetrain(
        pros::Controller& controller,
        pros::MotorGroup& leftMotors,
        pros::MotorGroup& rightMotors);

    void initialize() override;
    void control() override;

    void setVelocity(double left, double right);
    void setBrakeMode(pros::motor_brake_mode_e_t mode);
    void stop();

private:
    /**
     * @brief Prints each motor's port, fault bits and temperature on one brain screen line
     * @param line brain screen line
     * @param side label at the start of the line
     * @param motors the group to show
     */
    void printMotors(int line, const char* side, pros::MotorGroup& motors);

    pros::Controller& m_controller;
    pros::MotorGroup& m_leftMotors;
    pros::MotorGroup& m_rightMotors;
    uint32_t m_lastLcdMs = 0; ///< when the motors were last printed (ms)
};

} // namespace daydream
