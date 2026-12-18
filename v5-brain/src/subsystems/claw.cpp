#include "subsystems/claw.hpp"

#include <mutex>

#include "config/constants/mechanismConstants.hpp"

namespace daydream {

Claw::Claw(
    pros::Controller& controller,
    pros::Motor& motor,
    pros::controller_digital_e_t inButton,
    pros::controller_digital_e_t outButton)
    : m_controller(controller),
      m_motor(motor),
      m_inButton(inButton),
      m_outButton(outButton) {}

void Claw::initialize() {
    m_motor.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
    m_motor.set_current_limit(CLAW_CURRENT_LIMIT_MA);
    set(Direction::Stopped);
}

void Claw::control() {
    while (!pros::competition::is_disabled() && !pros::competition::is_autonomous()) {
        const bool inHeld = m_controller.get_digital(m_inButton);
        const bool outHeld = m_controller.get_digital(m_outButton);

        // if only one button is held spin that way, if neither pull in gently, if both stop
        if (inHeld && !outHeld) {
            set(Direction::In);
        }
        else if (outHeld && !inHeld) {
            set(Direction::Out);
        }
        else if (!inHeld && !outHeld) {
            set(Direction::IdleIn);
        }
        else {
            set(Direction::Stopped);
        }

        pros::delay(CLAW_LOOP_MS);
    }

    set(Direction::Stopped);
}

void Claw::set(Direction direction) {
    {
        std::lock_guard<pros::Mutex> lock(m_directionMutex);
        m_direction = direction;
    }
    // if it spins out give it the out current limit, otherwise the normal one
    m_motor.set_current_limit(direction == Direction::Out ? CLAW_OUT_CURRENT_LIMIT_MA : CLAW_CURRENT_LIMIT_MA);
    switch (direction) {
        case Direction::In:
            m_motor.move_voltage(CLAW_MV);
            break;
        case Direction::Out:
            m_motor.move_voltage(-CLAW_MV);
            break;
        case Direction::IdleIn:
            m_motor.move_voltage(CLAW_IDLE_MV);
            break;
        case Direction::Stopped:
            m_motor.brake();
            break;
    }
}

Claw::Direction Claw::direction() const {
    std::lock_guard<pros::Mutex> lock(m_directionMutex);
    return m_direction;
}

}
