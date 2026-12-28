#pragma once

#include <cmath>
#include <cstddef>
#include <vector>

#include "autonomous/mechanisms.hpp"
#include "protocol/packets.hpp"

/**
 * @struct AutonStep
 * @brief One step of an autonomous routine. Make them with the functions in the step namespace.
 */
struct AutonStep {
    /** @brief What the step does. */
    enum class Type {
        PATH, ///< follows a JerryIO path, index in value
        STRAIGHT_RELATIVE, ///< drives straight the way the robot faces, inches in value, negative backwards
        STRAIGHT_ABSOLUTE, ///< drives straight from where the robot is to a field point, targetX and targetY, forward picks the way
        TURN, ///< turns in place to a heading, degrees in value
        TURN_BY, ///< turns in place by an angle from the robot's heading, degrees in value, clockwise positive
        CASCADE, ///< moves the cascade, height in motor degrees in value
        CASCADE_BY, ///< moves the cascade up (or down if negative) from where it reads now, motor degrees in value
        TOGGLE, ///< turns the toggle mech to its next end angle, forward picks the way
        CLAW, ///< spins or stops the claw, claw picks the way
        TOGGLE_FOR, ///< spins the toggle for a time then stops it, milliseconds in value, forward picks the way
        CLAW_FOR, ///< spins the claw for a time then stops it, milliseconds in value, claw picks the way
        WAIT, ///< waits, milliseconds in value. if no move is running the drive holds stopped
        WAIT_UNTIL_DONE, ///< waits until the running move is done
        WAIT_UNTIL_FROM_END, ///< waits until the running move has this much left, inches or degrees in value
        WAIT_UNTIL_TRAVELED, ///< waits until the running move has got this far, inches or degrees in value
        MEASURE_TRACK_WIDTH, ///< turns in place back and forth and prints the drive's track width, number of turns in value
        DRIVE_FOR ///< drives each side at a set voltage for a time, no path follower, milliseconds in value, leftVolts and rightVolts
    };

    Type type = Type::WAIT; ///< what the step does
    double value = 0.0; ///< path index, inches, degrees or milliseconds, see Type
    double targetX = 0.0; ///< STRAIGHT_ABSOLUTE: field x of the point (in)
    double targetY = 0.0; ///< STRAIGHT_ABSOLUTE: field y of the point (in)
    bool async = false; ///< PATH, STRAIGHT_RELATIVE, STRAIGHT_ABSOLUTE and TURN: true starts the move and goes on to the next step while it runs
    bool loose = false; ///< PATH, STRAIGHT_RELATIVE, STRAIGHT_ABSOLUTE, TURN and TURN_BY: true ends the move without its settle, see step::loose()
    double speed = 1.0; ///< TURN and TURN_BY: fraction of the turn profile's top rate, see step::slow()
    double settleS = 0.0; ///< PATH, STRAIGHT_RELATIVE, STRAIGHT_ABSOLUTE, TURN and TURN_BY: own settle timeout (s), 0 keeps PATH_SETTLE_TIMEOUT_S, see step::settleFor()
    bool forward = true; ///< TOGGLE and TOGGLE_FOR: true turns forward, false backward. STRAIGHT_ABSOLUTE: true drives forward to the point, false backs to it
    bool waitForIt = true; ///< CASCADE, TOGGLE, TOGGLE_FOR and CLAW_FOR: true waits until it's done before the next step
    Mechanisms::ClawDirection claw = Mechanisms::ClawDirection::Stopped; ///< CLAW and CLAW_FOR: which way it spins
    double leftVolts = 0.0; ///< DRIVE_FOR: left side voltage, positive forward (V)
    double rightVolts = 0.0; ///< DRIVE_FOR: right side voltage, positive forward (V)
};

/// @brief functions that make each kind of AutonStep
namespace step {

/**
 * @brief Follows one of the JerryIO paths, in the direction the path file gives it. If a move is still running it
 * waits for it first.
 *
 * @param index Path index in the file, from 0.
 * @param async true starts the path and goes on to the next steps while it runs, false waits until it's done.
 * @return AutonStep The step.
 */
inline AutonStep path(std::size_t index, bool async = false) {
    AutonStep s;
    s.type = AutonStep::Type::PATH;
    s.value = static_cast<double>(index);
    s.async = async;
    return s;
}

/**
 * @brief Drives straight a distance the way the robot faces, with the MPC. The line is built from the pose when the step
 * starts, so the MPC holds the robot on it if it gets pushed. If a move is still running it waits for it first.
 *
 * @param inches Distance (in), negative drives backwards.
 * @param async true starts the straight and goes on to the next steps while it runs, false waits until it's done.
 * @return AutonStep The step.
 */
inline AutonStep straightRelative(double inches, bool async = false) {
    AutonStep s;
    s.type = AutonStep::Type::STRAIGHT_RELATIVE;
    s.value = inches;
    s.async = async;
    return s;
}

/**
 * @brief Drives a straight line from wherever the robot is to a field point, with the MPC. The robot doesn't have to
 * face the point first: the MPC steers onto the line as it goes, so turn toward it first if it's far off. If a move is
 * still running it waits for it first.
 *
 * @param x Field x of the point (in), from the field center, docs/FIELD_FRAME.md.
 * @param y Field y of the point (in).
 * @param forwards true drives to it front first, false backs to it.
 * @param async true starts the straight and goes on to the next steps while it runs, false waits until it's done.
 * @return AutonStep The step.
 */
inline AutonStep straightAbsolute(double x, double y, bool forwards = true, bool async = false) {
    AutonStep s;
    s.type = AutonStep::Type::STRAIGHT_ABSOLUTE;
    s.targetX = x;
    s.targetY = y;
    s.forward = forwards;
    s.async = async;
    return s;
}

/**
 * @brief Turns in place to a field heading with the MPC, the shorter way round. If a move is still running it waits
 * for it first.
 *
 * @param degrees Heading (deg), 0 along +y, 90 along +x, clockwise positive like Pose::theta.
 * @param async true starts the turn and goes on to the next steps while it runs, false waits until it's done.
 * @return AutonStep The step.
 */
inline AutonStep turnTo(double degrees, bool async = false) {
    AutonStep s;
    s.type = AutonStep::Type::TURN;
    s.value = degrees;
    s.async = async;
    return s;
}

/**
 * @brief Turns in place by an angle from the robot's heading with the MPC, the way its sign gives, past 180 deg too. If
 * a move is still running it waits for it first.
 *
 * @param degrees Angle to turn (deg), clockwise positive.
 * @param async true starts the turn and goes on to the next steps while it runs, false waits until it's done.
 * @return AutonStep The step.
 */
inline AutonStep turnBy(double degrees, bool async = false) {
    AutonStep s;
    s.type = AutonStep::Type::TURN_BY;
    s.value = degrees;
    s.async = async;
    return s;
}

/**
 * @brief Makes a path, straight or turn end loose, for moves the next one corrects anyway such as a back off before a
 * turn. A path or straight ends once it's within END_TOLERANCE of its end, or stopped or slowed within
 * PATH_SETTLE_STALL_IN of it, at any heading. A turn ends once its profile is over within
 * AUTON_TURN_LOOSE_TOLERANCE_RAD. Neither settles or stops the drive, so the next move starts from the last command.
 * Other steps ignore it. For example step::loose(step::straightAbsolute(-33.42, -23.30, false)).
 *
 * @param move The path, straight or turn step.
 * @return AutonStep The same step, ending loose.
 */
inline AutonStep loose(AutonStep move) {
    move.loose = true;
    return move;
}

/**
 * @brief Gives a strict path, straight or turn its own settle timeout in place of PATH_SETTLE_TIMEOUT_S, for a move that
 * needs longer (or less) to line up at its end. Other steps ignore it. For example step::settleFor(step::path(2), 0.9).
 *
 * @param move The path, straight or turn step.
 * @param seconds Longest settle at its end (s).
 * @return AutonStep The same step with its own settle timeout.
 */
inline AutonStep settleFor(AutonStep move, double seconds) {
    move.settleS = seconds;
    return move;
}

/**
 * @brief Slows a turn: its profile's top rate is scaled by speed and its accel by speed squared, so the whole turn takes
 * 1 / speed as long. Other steps ignore it. For example step::slow(step::turnTo(10), 0.7).
 *
 * @param move The turn step.
 * @param speed Fraction of the normal turn speed, 0 to 1.
 * @return AutonStep The same step, slower.
 */
inline AutonStep slow(AutonStep move, double speed) {
    move.speed = speed;
    return move;
}

/**
 * @brief Waits until the running async move is done. Goes on right away if no move is running.
 *
 * @return AutonStep The step.
 */
inline AutonStep waitUntilDone() {
    AutonStep s;
    s.type = AutonStep::Type::WAIT_UNTIL_DONE;
    return s;
}

/**
 * @brief Waits until the running async move has this much left. Measured along the path from the closest point to the
 * robot, so it's the same spot on the path even if the robot strays from it. Goes on right away if no move is running.
 *
 * @param left Inches left for a path or straight, degrees left for a turn.
 * @return AutonStep The step.
 */
inline AutonStep waitUntilFromEnd(double left) {
    AutonStep s;
    s.type = AutonStep::Type::WAIT_UNTIL_FROM_END;
    s.value = left;
    return s;
}

/**
 * @brief Waits until the running async move has got this far. Measured along the path like waitUntilFromEnd(). Goes on
 * right away if no move is running.
 *
 * @param traveled Inches along a path or straight, degrees turned for a turn.
 * @return AutonStep The step.
 */
inline AutonStep waitUntil(double traveled) {
    AutonStep s;
    s.type = AutonStep::Type::WAIT_UNTIL_TRAVELED;
    s.value = traveled;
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
 * @brief Moves the cascade up from where it reads when the step runs, so it doesn't depend on where 0 is.
 *
 * @param degrees How far to raise it (motor deg), negative lowers it.
 * @param waitForIt true waits until it's within AUTON_CASCADE_TOLERANCE_DEG, false goes on to the next step right away.
 * @return AutonStep The step.
 */
inline AutonStep cascadeBy(double degrees, bool waitForIt = true) {
    AutonStep s;
    s.type = AutonStep::Type::CASCADE_BY;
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
 * @brief Spins the toggle at TOGGLE_MV for a time, then stops it.
 *
 * @param forward true spins forward, false backward.
 * @param ms How long it spins (ms).
 * @param waitForIt true waits until it stops before the next step, false goes on right away and it stops on its own,
 * so it can spin while the robot drives.
 * @return AutonStep The step.
 */
inline AutonStep toggleFor(bool forward, int ms, bool waitForIt = false) {
    AutonStep s;
    s.type = AutonStep::Type::TOGGLE_FOR;
    s.forward = forward;
    s.value = static_cast<double>(ms);
    s.waitForIt = waitForIt;
    return s;
}

/**
 * @brief Spins the claw at CLAW_MV for a time, then stops it.
 *
 * @param direction Which way to spin.
 * @param ms How long it spins (ms).
 * @param waitForIt true waits until it stops before the next step, false goes on right away and it stops on its own,
 * so it can spin while the robot drives.
 * @return AutonStep The step.
 */
inline AutonStep clawFor(Mechanisms::ClawDirection direction, int ms, bool waitForIt = false) {
    AutonStep s;
    s.type = AutonStep::Type::CLAW_FOR;
    s.claw = direction;
    s.value = static_cast<double>(ms);
    s.waitForIt = waitForIt;
    return s;
}

/**
 * @brief Waits for a while. If an async move is running it keeps going, otherwise the drive holds stopped. Mechanisms
 * keep doing what they were told.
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

/**
 * @brief Drives each side of the drive at a set voltage for a time, then stops it, without the path follower. For
 * example step::driveFor(4.0, 0.0, 300) swings the robot clockwise round its right side. If a move is still running it
 * waits for it first. The position tracking keeps up, so the next move starts from where it ends. Left and right stay
 * the same for blue, the routine's 180 deg turn doesn't swap them.
 *
 * @param leftVolts Left side voltage, positive forward (V).
 * @param rightVolts Right side voltage, positive forward (V).
 * @param ms How long (ms).
 * @return AutonStep The step.
 */
inline AutonStep driveFor(double leftVolts, double rightVolts, int ms) {
    AutonStep s;
    s.type = AutonStep::Type::DRIVE_FOR;
    s.leftVolts = leftVolts;
    s.rightVolts = rightVolts;
    s.value = static_cast<double>(ms);
    return s;
}

/**
 * @brief Test step: turns in place +90 and -90 deg with the MPC, alternating, and prints the diff drive's track width.
 *
 * Each turn's heading change comes from the BNO085 and each side's travel from the drive IMEs. The track width is
 * the least-squares fit of (left - right travel) = width * heading change over every turn, printed to stderr after
 * each turn. Put TRACK_WIDTH in driveConstants.hpp to the result.
 *
 * @param turns Number of turns, even so the +90 and -90 turns cancel out.
 * @return AutonStep The step.
 */
inline AutonStep measureTrackWidth(int turns) {
    AutonStep s;
    s.type = AutonStep::Type::MEASURE_TRACK_WIDTH;
    s.value = static_cast<double>(turns);
    return s;
}

}

/**
 * @brief Turns steps written for red into the alliance's steps. For blue it rotates them 180 deg about the field
 * center, docs/FIELD_FRAME.md: STRAIGHT_ABSOLUTE points go to (-x, -y) and TURN headings get +180. Turns by an
 * angle, straights by a distance and path indexes stay the same, the paths are rotated when they load.
 *
 * @param redSteps Steps as written for red.
 * @param alliance Alliance they run on.
 * @return std::vector<AutonStep> The steps for that alliance, redSteps unchanged for red.
 */
inline std::vector<AutonStep> forAlliance(std::vector<AutonStep> redSteps, packets::Alliance alliance) {
    // if it's red the steps run as written
    if (alliance != packets::Alliance::BLUE) {
        return redSteps;
    }
    for (AutonStep& s : redSteps) {
        if (s.type == AutonStep::Type::STRAIGHT_ABSOLUTE) {
            s.targetX = -s.targetX;
            s.targetY = -s.targetY;
        }
        else if (s.type == AutonStep::Type::TURN) {
            s.value = std::fmod(s.value + 180.0, 360.0);
        }
    }
    return redSteps;
}

/**
 * @brief The routine every autonomous runs, in jetson-nano/src/autonomous/routine.cpp.
 *
 * @param alliance Alliance picked on the brain's screen, the routine is written for red and forAlliance() turns it.
 * @return std::vector<AutonStep> The steps in order. If it's empty every path in the path file runs in order.
 */
std::vector<AutonStep> autonRoutine(packets::Alliance alliance);
