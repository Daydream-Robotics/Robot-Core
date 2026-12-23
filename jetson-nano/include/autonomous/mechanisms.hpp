#pragma once

#include <optional>

#include "protocol/serial.hpp"

/**
 * @class Mechanisms
 * @brief Drives the cascade, toggle and claw through their link groups during autonomous.
 *
 * Positions are the motors' own IME positions from the brain (SerialLink::Sample::positionDeg), on the zero the brain's
 * Cascade and Toggle set at startup. That's the same frame the brain's move_absolute() runs POSITION commands in, so
 * targets and positions agree even if the Nano's link started after the mechanisms moved.
 */
class Mechanisms {
public:
    /** @brief Which way the claw spins. */
    enum class ClawDirection {
        Stopped, ///< not spinning
        In, ///< pulling in
        Out, ///< pushing out
        IdleIn ///< pulling in gently at CLAW_IDLE_MV
    };

    /**
     * @param link Brain link, written for the mechanism groups and read for their positions.
     */
    explicit Mechanisms(SerialLink& link);

    /**
     * @brief Moves the cascade's motors to a height at CASCADE_RPM, or CASCADE_DOWN_SCALE of it going
     * down, and holds it there.
     *
     * @param deg Height (motor deg from the startup height), clamped to CASCADE_MIN_DEG and CASCADE_MAX_DEG.
     */
    void cascadeTo(double deg);

    /**
     * @brief The cascade's height, the average of its motors that read.
     *
     * @return std::optional<double> Height (motor deg), nothing if there's no state from the brain.
     */
    std::optional<double> cascadeHeightDeg() const;

    /**
     * @brief Whether the cascade is within AUTON_CASCADE_TOLERANCE_DEG of the last cascadeTo() height.
     *
     * @return bool false if there's no state from the brain.
     */
    bool cascadeThere() const;

    /**
     * @brief Turns the toggle mech one way to the next of TOGGLE_START_DEG and TOGGLE_END_DEG.
     *
     * @param forward true to turn forward, false to turn backward.
     * @return bool false if there's no state from the brain, so the turn didn't start.
     */
    bool toggleTurn(bool forward);

    /**
     * @brief Whether the toggle mech is within TOGGLE_STOP_TOLERANCE_DEG of the last toggleTurn() target.
     *
     * @return bool false if there's no state from the brain.
     */
    bool toggleThere() const;

    /**
     * @brief Spins the toggle at TOGGLE_MV one way until it's told otherwise.
     *
     * @param forward true spins forward, false backward.
     */
    void toggleSpin(bool forward);

    /**
     * @brief Stops the toggle with its brake mode.
     */
    void toggleStop();

    /**
     * @brief Spins the claw one way at CLAW_MV, pulls in at CLAW_IDLE_MV or stops it.
     *
     * @param direction Which way to spin.
     */
    void claw(ClawDirection direction);

    /**
     * @brief Stops every mechanism group with its brake mode.
     */
    void stop();

private:
    /**
     * @brief A group's IME position on the motors' own zero, from the latest state.
     *
     * @param slot Group packet slot.
     * @return std::optional<double> Position (motor deg), nothing if there's no state for that group or no motor read.
     */
    std::optional<double> positionDeg(uint8_t slot) const;

    SerialLink& m_link; ///< brain link
    double m_cascadeTargetDeg = 0.0; ///< last cascadeTo() height (motor deg)
    double m_toggleTargetDeg = 0.0; ///< last toggleTurn() target (toggle motor deg)
};
