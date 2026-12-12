#pragma once

#include <cstddef>
#include <vector>

#include "autonomous/mechanisms.hpp"

/**
 * @struct AutonStep
 * @brief One step of an autonomous routine. Make them with the functions in the step namespace.
 */
struct AutonStep {
    /** @brief What the step does. */
    enum class Type {
        PATH, ///< follows a JerryIO path, index in value
        STRAIGHT, ///< drives straight, inches in value, negative backwards
        TURN, ///< turns in place to a heading, degrees in value
        CASCADE, ///< moves the cascade, height in motor degrees in value
        TOGGLE, ///< turns the toggle mech to its next end angle, forward picks the way
        CLAW, ///< spins or stops the claw, claw picks the way
        WAIT ///< holds the drive stopped, milliseconds in value
    };

    Type type = Type::WAIT; ///< what the step does
    double value = 0.0; ///< path index, inches, degrees or milliseconds, see Type
    bool forward = true; ///< TOGGLE: true turns forward, false backward
    bool waitForIt = true; ///< CASCADE and TOGGLE: true waits until it's there before the next step
    Mechanisms::ClawDirection claw = Mechanisms::ClawDirection::Stopped; ///< CLAW: which way it spins
};

/// @brief functions that make each kind of AutonStep
namespace step {

/**
 * @brief Follows one of the JerryIO paths, in the direction the path file gives it.
 *
 * @param index Path index in the file, from 0.
 * @return AutonStep The step.
 */
inline AutonStep path(std::size_t index) {
    AutonStep s;
    s.type = AutonStep::Type::PATH;
    s.value = static_cast<double>(index);
    return s;
}

/**
 * @brief Drives straight along the robot's heading with the MPC.
 *
 * @param inches Distance (in), negative drives backwards.
 * @return AutonStep The step.
 */
inline AutonStep straight(double inches) {
    AutonStep s;
    s.type = AutonStep::Type::STRAIGHT;
    s.value = inches;
    return s;
}

/**
 * @brief Turns in place to a field heading with the MPC, the shorter way round.
 *
 * @param degrees Heading (deg), 0 along +y, 90 along +x, clockwise positive like Pose::theta.
 * @return AutonStep The step.
 */
inline AutonStep turnTo(double degrees) {
    AutonStep s;
    s.type = AutonStep::Type::TURN;
    s.value = degrees;
    return s;
}

/**
 * @brief Moves the cascade to a height.
 *
 * @param degrees Height (motor deg from the startup height).
 * @param waitForIt true waits until it's within AUTON_CASCADE_TOLERANCE_DEG, false goes on to the next step right away.
 * @return AutonStep The step.
 */
inline AutonStep cascadeTo(double degrees, bool waitForIt = true) {
    AutonStep s;
    s.type = AutonStep::Type::CASCADE;
    s.value = degrees;
    s.waitForIt = waitForIt;
    return s;
}

/**
 * @brief Turns the toggle mech to its next end angle.
 *
 * @param forward true turns forward, false backward.
 * @param waitForIt true waits until it's there, false goes on to the next step right away.
 * @return AutonStep The step.
 */
inline AutonStep toggle(bool forward, bool waitForIt = true) {
    AutonStep s;
    s.type = AutonStep::Type::TOGGLE;
    s.forward = forward;
    s.waitForIt = waitForIt;
    return s;
}

/**
 * @brief Spins or stops the claw. Goes on to the next step right away.
 *
 * @param direction Which way to spin.
 * @return AutonStep The step.
 */
inline AutonStep claw(Mechanisms::ClawDirection direction) {
    AutonStep s;
    s.type = AutonStep::Type::CLAW;
    s.claw = direction;
    return s;
}

/**
 * @brief Holds the drive stopped for a while. Mechanisms keep doing what they were told.
 *
 * @param ms How long (ms).
 * @return AutonStep The step.
 */
inline AutonStep wait(int ms) {
    AutonStep s;
    s.type = AutonStep::Type::WAIT;
    s.value = static_cast<double>(ms);
    return s;
}

}

/**
 * @brief The routine every autonomous runs, in jetson-nano/src/autonomous/routine.cpp.
 *
 * @return std::vector<AutonStep> The steps in order. If it's empty every path in the path file runs in order.
 */
std::vector<AutonStep> autonRoutine();
