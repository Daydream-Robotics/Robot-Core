#pragma once

#include "subsystems/subsystem.hpp"

#include "api.h"

namespace daydream {

/**
 * @class Claw
 * @brief The claw, run like an intake. Hold one button to pull in, the other to push out. With neither held it pulls
 * in gently at CLAW_IDLE_MV, with both held it stops.
 */
class Claw : public Subsystem {
public:
    /** @brief Which way the claw spins. */
    enum class Direction {
        Stopped, ///< not spinning
        In,      ///< pulling in
        Out,     ///< pushing out
        IdleIn   ///< pulling in gently at CLAW_IDLE_MV
    };

    /**
     * @param controller Driver controller, read for the in and out buttons.
     * @param motor The claw motor.
     * @param inButton Hold to pull in.
     * @param outButton Hold to push out.
     */
    Claw(
        pros::Controller& controller,
        pros::Motor& motor,
        pros::controller_digital_e_t inButton,
        pros::controller_digital_e_t outButton);

    /**
     * @brief Sets the motor to brake when stopped and stops it.
     */
    void initialize() override;

    /**
     * @brief Driver control loop, runs until the robot is disabled or autonomous starts.
     */
    void control() override;

    /**
     * @brief Spins the claw one way or stops it.
     *
     * @param direction Which way to spin.
     */
    void set(Direction direction);

    /**
     * @brief Which way the claw is spinning.
     *
     * @return Direction The current direction.
     */
    Direction direction() const;

private:
    pros::Controller& m_controller; ///< driver controller
    pros::Motor& m_motor; ///< claw motor
    pros::controller_digital_e_t m_inButton; ///< in button
    pros::controller_digital_e_t m_outButton; ///< out button
    mutable pros::Mutex m_directionMutex; ///< guards m_direction across tasks
    Direction m_direction = Direction::Stopped; ///< which way it's spinning
};

}
