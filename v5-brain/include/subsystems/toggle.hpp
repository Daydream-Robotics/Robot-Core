#pragma once

#include "subsystems/subsystem.hpp"
#include "utils/tapHoldButton.hpp"

#include "api.h"

namespace daydream {

/**
 * @class Toggle
 * @brief The motor that spins the toggles on the field. Tap a button to turn the mech forward or back to the next of
 * TOGGLE_START_DEG and TOGGLE_END_DEG, hold it to spin until it's let go.
 */
class Toggle : public Subsystem {
public:
    /** @brief Which way the motor spins. */
    enum class Direction {
        Stopped, ///< not spinning
        Forward, ///< spinning forward
        Reverse  ///< spinning backward
    };

    /**
     * @param controller Driver controller, read for the forward and reverse buttons.
     * @param motor The toggle motor.
     * @param forwardButton Tap to turn forward to the next end angle, hold to spin forward.
     * @param reverseButton Tap to turn backward to the next end angle, hold to spin backward.
     */
    Toggle(
        pros::Controller& controller,
        pros::Motor& motor,
        pros::controller_digital_e_t forwardButton,
        pros::controller_digital_e_t reverseButton);

    /**
     * @brief Zeroes the motor so mech angles count from where it sits now, sets it to count in degrees and brake
     * when stopped, then stops it.
     */
    void initialize() override;

    /**
     * @brief Driver control loop, runs until the robot is disabled or autonomous starts.
     */
    void control() override;

    /**
     * @brief Spins the motor one way or stops it.
     *
     * @param direction Which way to spin.
     */
    void set(Direction direction);

    /**
     * @brief Turns the mech one way to the next of TOGGLE_START_DEG and TOGGLE_END_DEG.
     *
     * @param direction Which way to turn. Stopped does nothing.
     */
    void tapTurn(Direction direction);

    /**
     * @brief Which way the motor was last told to spin.
     *
     * @return Direction The last direction.
     */
    Direction direction() const;

private:
    /**
     * @brief Acts on one button's event. Held spins, a tap does a tap turn and letting go of a hold stops.
     *
     * @param event What the button did this loop.
     * @param direction Which way this button spins.
     */
    void handleButton(TapHoldButton::Event event, Direction direction);

    pros::Controller& m_controller; ///< driver controller
    pros::Motor& m_motor; ///< toggle motor
    pros::controller_digital_e_t m_forwardButtonId; ///< forward button
    pros::controller_digital_e_t m_reverseButtonId; ///< reverse button
    mutable pros::Mutex m_directionMutex; ///< guards m_direction across tasks
    Direction m_direction = Direction::Stopped; ///< which way it was last told to spin
    uint32_t m_lastLcdMs = 0; ///< last time a fault was printed to the LCD (ms)
    bool m_hasPrintedLcd = false; ///< whether a fault has been printed to the LCD yet
    TapHoldButton m_forwardButton; ///< tap or hold on the forward button
    TapHoldButton m_reverseButton; ///< tap or hold on the reverse button
};

}
