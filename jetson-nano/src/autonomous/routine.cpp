#include "autonomous/autonStep.hpp"
#include "config/constants/autonConstants.hpp"

// the autonomous routine. each step runs after the one before it finishes, for example:
//     step::cascadeTo(800, false),  raise the cascade and keep going
//     step::path(0),                follow the first path in the path file
//     step::straightRelative(12),   drive 12 in forward, the way the robot faces
//     step::straightAbsolute(24, -36),  drive in a straight line from where the robot is to field (24, -36)
//     step::straightAbsolute(0, 0, false),  back in a straight line to the field center
//     step::turnTo(90),             face +x
//     step::toggle(true),           turn the toggle forward and wait for it
//     step::claw(Mechanisms::ClawDirection::Out),
//     step::wait(300),
//     step::claw(Mechanisms::ClawDirection::Stopped),
//     step::toggleFor(true, 500),   spin the toggle forward for 500 ms while the next steps run
//     step::clawFor(Mechanisms::ClawDirection::In, 800, true),  pull in for 800 ms and wait for it
// steps with waitForIt false start a mechanism and go on, so it moves while the robot drives
//
// moves with async true start and let the next steps run while they drive, like LemLib:
//     step::path(1, true),          start the second path
//     step::waitUntil(10),          wait until 10 in along it
//     step::clawFor(Mechanisms::ClawDirection::In, 600),
//     step::waitUntilFromEnd(12),   wait until 12 in from its end
//     step::cascadeTo(950, false),
//     step::waitUntilDone(),        wait for the path to finish
//     step::turnTo(180, true),      turns count in degrees: waitUntil(45) is 45 deg turned
// distances are along the path from the closest point to the robot, so they land on the same spot of the path
// even if the robot strays from it. the next move step waits for the move before it
//
// for the track width test make the routine only step::measureTrackWidth(10) and read the result on the Nano's stderr
// an empty list runs every path in the path file in order
//
// write the routine for red. forAlliance() rotates it for blue and the paths load rotated for blue
#if defined(ROBOT_15IN)
std::vector<AutonStep> autonRoutine(packets::Alliance alliance) {
    using ClawDirection = Mechanisms::ClawDirection;
    // claw height (in) to cascade degrees, and the score height on the goal at (24, -47) with this many pins on it
    constexpr auto clawAt = [](double inches) {
        return AUTON_CASCADE_FLOOR_DEG + (inches - AUTON_CASCADE_FLOOR_HEIGHT_IN) * AUTON_CASCADE_DEG_PER_IN;
    };
    constexpr auto goal = [clawAt](int pinsBelow) { return clawAt(AUTON_GOAL_IN[pinsBelow]); };

    // CASCADE TEST, true runs only this instead of the match routine: no driving. the 15 in bot has no inch conversion
    // yet. from the base (auton zeroes the cascade where it starts) it raises to 250, 500 and 750 deg, holding 4 s at
    // each to measure the claw height, then comes back down. CASCADE_MAX_DEG is 950 on this bot. set false for the
    // match routine
    constexpr bool CASCADE_LIFT_TEST = false;

    // CLAW OPEN TEST, true runs only this: no driving, no cascade. opens the claw for 2 s, then ends
    constexpr bool CLAW_OPEN_TEST = true;
    if (CLAW_OPEN_TEST) {
        return {
            step::clawFor(ClawDirection::Out, 2000, true),
        };
    }

    if (CASCADE_LIFT_TEST) {
        return {
            step::claw(ClawDirection::IdleIn),
            step::wait(1000), // measure the base
            step::cascadeTo(250.0),
            step::wait(4000),
            step::cascadeTo(500.0),
            step::wait(4000),
            step::cascadeTo(750.0),
            step::wait(4000),
            step::cascadeTo(AUTON_CASCADE_FLOOR_DEG), // back down to the base
        };
    }

    // the 24 in bot's pins 1 and 2 turned 90 deg onto this bot's side of the field: (x, y) -> (-y, x) and heading - 90,
    // so its goal at (-47, -24) is the goal at (24, -47) and its wall cup pin at (-70, -24) is the one at (24, -70).
    // the heights are the 24 in bot's scores 3 and 4 (AUTON_GOAL_IN). paths 0 and 7 are its paths 0 and 8 turned the
    // same way. paths 1 to 6 are the old route's and unused (2026-12-22)
    return forAlliance({
        // start against the south wall at (0.80, -60.42) facing 30 (60 deg off the wall), with a pin in the claw. no
        // toggle, it drives off at once
        step::claw(ClawDirection::IdleIn),
        step::cascadeTo(goal(0), false), // false = don't wait, it raises while path 0 drives

        // score the preload on the goal at (24, -47) from 90 (path 0): 13 in straight at 30, a tight 4 in radius corner,
        // and 6 in dead straight along the goal line (y = -47.43, the 24 in bot's x = -47.43). strict. at
        // the goal the cascade drops and the claw spins out to open as it starts down (spinning out opens it), and the
        // robot pulls away after 0.1 s
        step::path(0),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG, false),
        step::clawFor(ClawDirection::Out, AUTON_CLAW_OPEN_MS),
        step::wait(100), // holds 0.1 s after the drop starts before pulling away

        // back out 7 in west, turn to face the middle wall cup pin at (24, -70) and drive 16 in straight onto it from
        // 144.6, pushing the other two away, so it finishes pressed on the wall. the back off and turn are strict so the
        // straight starts on its line
        step::straightAbsolute(9.79, -47.43, false),
        step::turnTo(144.6),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG),
        step::claw(ClawDirection::In),
        step::straightAbsolute(19.03, -60.44),
        step::wait(AUTON_CLAW_GRAB_MS),

        // back 20 in out of the wall turning onto the goal line due west of the goal at (24, -47) (path 7), and 11.9 in
        // straight onto it from 90, strict. a plain release, no spin out: the claw stops, the cascade lowers to the floor
        // and the robot waits AUTON_CLAW_RELEASE_MS
        step::claw(ClawDirection::IdleIn),
        step::cascadeTo(goal(1), false),
        step::loose(step::path(7)),
        step::straightAbsolute(16.89, -47.18),
        step::claw(ClawDirection::Stopped),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG, false),
        step::wait(AUTON_CLAW_RELEASE_MS),
    }, alliance);
}

// the 15 in bot's old route, before it took the 24 in bot's pins 1 and 2 (2026-12-22). unused, kept for its moves
[[maybe_unused]] static std::vector<AutonStep> oldRoute15(packets::Alliance alliance) {
    using ClawDirection = Mechanisms::ClawDirection;
    constexpr auto lowerGoal = [](int pinsBelow) { return AUTON_CASCADE_LOWER_GOAL_DEG + pinsBelow * AUTON_CASCADE_STACK_DEG; };
    constexpr auto upperGoal = [](int pinsBelow) { return AUTON_CASCADE_UPPER_GOAL_DEG + pinsBelow * AUTON_CASCADE_STACK_DEG; };

    std::vector<AutonStep> steps = {

        //start with the backj toggle mech in the field toggle and a pin in the claw
        //and the front at a 45 degree angle facing towards the goal
        step::claw(ClawDirection::IdleIn),
        step::toggleFor(true, AUTON_TOGGLE_SPIN_MS, true),

    //score the preload on the goal at (23, -47)
        //raises the cascade to the upper goal height for 0 pins in goal
        //path 0 starts at the start pose so the EKF starts there
        step::cascadeTo(upperGoal(0), false),
        step::path(0),
        step::cascadeTo(upperGoal(0) - AUTON_CASCADE_SET_DOWN_DEG),
        step::claw(ClawDirection::Out),
        step::wait(AUTON_CLAW_RELEASE_MS), //! you might be able to lower the AUTON_CLAW_RELEASE_MS if running low on time | raise it if cup is not let go

    //backs out and lines up behind the wall cup
        step::straightAbsolute(13.31, -57.75, false),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG, false),
        step::turnTo(172.2),
        step::straightAbsolute(11.99, -48.10, false),
        step::turnTo(150),

        step::path(1),
        step::claw(ClawDirection::In), //! gaston had his claw spinning out when approaching the middle wall cup and pin to help push others out of the way; That will probably be best but can push out the cup you want 
        //if a problem move clawDirection in before path 0
        step::wait(AUTON_CLAW_GRAB_MS),
        step::claw(ClawDirection::IdleIn),

    //
    //backs off the wall then comes back into the goal at (24, -47) from the south west
        step::straightAbsolute(17.49, -57.62, false),
        step::turnTo(88.7),
        step::straightAbsolute(8.15, -57.84, false),
        step::turnTo(56),
        step::path(2, true),
        step::waitUntilFromEnd(AUTON_RAISE_FROM_END_IN), //!you might have to raise this value if the cascade is not high enough when it reaches the goal (it should be though)
        step::cascadeTo(upperGoal(1), false),
        step::waitUntilDone(),
        step::cascadeTo(upperGoal(1) - AUTON_CASCADE_SET_DOWN_DEG),
        step::claw(ClawDirection::Out),
        step::wait(AUTON_CLAW_RELEASE_MS),

    //! up until this point its almost the same as gastons (so most problems will be the same unless its a bot dimention issue)
        
    //backs up then goes to match loader to grab a pin //! might have some problems with the 24 inch going for the same matchloader 💀 (esspecially if you will loop it)
        step::straightAbsolute(9.81, -56.72, false),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG, false),
        step::turnTo(268.5),
    };

    //matchload loop, grabs a pin from the matchloader and scores it on the goal at (-24, -47) this many times
    constexpr int matchloads = 2;
    for (int i = 0; i < matchloads; i++) {
        //after the first pin drives back from the goal to the matchloader the way it came
        if (i > 0) {
            steps.insert(steps.end(), {
                step::straightAbsolute(-37.98, -35.06, false),
                step::cascadeTo(AUTON_CASCADE_FLOOR_DEG, false),
                step::turnTo(350.6),
                step::straightAbsolute(-34.21, -57.91, false),
                step::turnTo(268.5),
            });
        }

        steps.insert(steps.end(), {
            //path 3 and the straight stop with the front 0.5 in off the matchloader. move their end west if the claw doesn't reach the pin
            step::claw(ClawDirection::In),
            i == 0 ? step::path(3) : step::straightAbsolute(-56.20, -58.50),
            step::wait(AUTON_CLAW_GRAB_MS),
            step::claw(ClawDirection::IdleIn),

        //scores matchloaded pin
            //backs out far enough that the pin misses the wall and the 24 in bot's pin at (-48, -48) when turning
            //then goes around the north side of the goal at (-24, -47)
            step::straightAbsolute(-34.21, -57.91, false),
            step::turnTo(350.6),
            step::straightAbsolute(-37.98, -35.06),
            step::turnTo(130.7),
            step::path(4, true),

            step::waitUntilFromEnd(AUTON_RAISE_FROM_END_IN),
            step::cascadeTo(lowerGoal(i), false),
            step::waitUntilDone(),
            step::cascadeTo(lowerGoal(i) - AUTON_CASCADE_SET_DOWN_DEG),
            step::claw(ClawDirection::Out),
            step::wait(AUTON_CLAW_RELEASE_MS),
        });
    }

    steps.insert(steps.end(), {
    //backs up, grabs the pin at (0, -24) from the south and scores it on the goal at (-24, -47) from the north east
        step::straightAbsolute(-37.98, -35.06, false),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG, false),
        step::turnTo(99.2),
        step::straightAbsolute(5.15, -42.06),
        step::turnTo(345),
        step::claw(ClawDirection::In),
        step::straightAbsolute(3.08, -34.34),
        step::wait(AUTON_CLAW_GRAB_MS),
        step::claw(ClawDirection::IdleIn),
        step::path(5, true),
        step::waitUntilFromEnd(AUTON_RAISE_FROM_END_IN), //! Might need to mess with this value (idk how fast the cascade is but I assume pretty fast)
        step::cascadeTo(lowerGoal(matchloads), false),
        step::waitUntilDone(),
        step::cascadeTo(lowerGoal(matchloads) - AUTON_CASCADE_SET_DOWN_DEG),
        step::claw(ClawDirection::Out),
        step::wait(AUTON_CLAW_RELEASE_MS),

    //backs up into middle zone
        step::straightAbsolute(-16.58, -36.38, false),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG, false),
        step::turnTo(212),
        step::path(6),
    });

    return forAlliance(steps, alliance);
}
#else
std::vector<AutonStep> autonRoutine(packets::Alliance alliance) {
    using ClawDirection = Mechanisms::ClawDirection;
    // cascade motor deg that puts the claw this many inches off the floor
    constexpr auto clawAt = [](double inches) {
        return AUTON_CASCADE_FLOOR_DEG + (inches - AUTON_CASCADE_FLOOR_HEIGHT_IN) * AUTON_CASCADE_DEG_PER_IN;
    };
    // cascade heights to score on a goal with this many pins already on it, docs/AUTON_ROUTINE_TUNING.md
    constexpr auto nearGoal = [clawAt](int pinsBelow) { return clawAt(AUTON_NEAR_GOAL_IN[pinsBelow]); }; // (-47, -24)
    constexpr auto farGoal = [clawAt](int pinsBelow) { return clawAt(AUTON_FAR_GOAL_IN[pinsBelow]); };   // (-47, 24)
    constexpr auto centreGoal = [clawAt]() { return clawAt(AUTON_CENTRE_GOAL_IN); };                     // (0, 0)

    // CASCADE TEST, true runs only this instead of the match routine: no driving. auton start winds the slack in (the
    // log says how long it took and where the taut floor is), then it raises the claw to 10, 20 and 30 in on the
    // measured conversion from the lift tests (claw at 5 in at the taut floor, 32.9 deg/in, 2026-12-22), holding 4 s at
    // each to measure, then comes back down to the floor. set false for the match routine
    constexpr bool CASCADE_LIFT_TEST = false;

    // CLAW OPEN TEST, true runs only this instead of the match routine: no driving. raises the cascade 10 in from where
    // it starts (329 deg), then opens the claw the way the preload score does (spins out AUTON_CLAW_OPEN_MS). set
    // false for the match routine
    constexpr bool CLAW_OPEN_TEST = false;
    if (CLAW_OPEN_TEST) {
        return {
            step::claw(ClawDirection::IdleIn),
            step::cascadeBy(10.0 * AUTON_CASCADE_DEG_PER_IN), // up 10 in, waits until it's there
            step::clawFor(ClawDirection::Out, AUTON_CLAW_OPEN_MS, true), // open, waits until it stops
        };
    }
    if (CASCADE_LIFT_TEST) {
        constexpr auto testAt = [](double inches) { return (inches - 5.0) * 32.9; };
        return {
            step::claw(ClawDirection::IdleIn),
            step::cascadeTo(AUTON_CASCADE_FLOOR_DEG), // waits out the wind-in, then holds the taut floor
            step::wait(1000),
            step::cascadeTo(testAt(10.0)), // 164.5 deg
            step::wait(4000),
            step::cascadeTo(testAt(20.0)), // 493.5 deg
            step::wait(4000),
            step::cascadeTo(testAt(30.0)), // 822.5 deg
            step::wait(4000),
            step::cascadeTo(AUTON_CASCADE_FLOOR_DEG), // back down to the taut floor
        };
    }
    //
    // 5 pins in about 30 s, ending parked at the centre goal: the preload and the wall cup pin at (-70, -24) on the goal
    // at (-47, -24), a matchload from the loader at (-70, -59) and the wall cup pin at (-70, 24) on the goal at
    // (-47, 24), and the pin at (-24, 0) on the centre goal, which parks it too. the matchload shares the loader with
    // the 15 in bot. paths 3, 4, 5, 6, 7, 10, 11 and 13 are older routes' and unused. every score is from a cardinal
    // heading (0, 90, 180 or 270) (24 in bot 2026-12-22)
    //
    // reverse paths 8 and 12 back away from a pickup and turn at once. a turn in place within about 14 in of a goal
    // swings the frame corners (10.9 in out) into it, so every back off from a score is at least 7 in
    //
    // step::loose() moves end without the settle: back offs, turns and the paths leading into a score. every score and
    // every pickup is strict (24 in bot 2026-12-22, loosen scores one at a time once they're reliable)
    //
    // claw and cascade, every pin (24 in bot 2026-12-21):
    //   approach with the cascade all the way down (lowered as the robot left the last goal, the blocking cascadeTo
    //   before each pickup only waits if it isn't there yet) and the claw intaking
    //   moving away with it the claw pulls in gently and the cascade raises for the goal, so it's up on arrival
    //   at the goal the claw stops and the cascade starts all the way down to the floor (7 in). the robot waits
    //   AUTON_CLAW_RELEASE_MS while it drops, then pulls away with it still lowering
    //   moving away from the goal the claw spins out to open, and drives onto every pickup intaking at full power.
    //   the one forward move that isn't a pickup, to (-36, -15) after score 2, closes first (intakes
    //   AUTON_CLAW_CLOSE_MS) and idles in (2026-12-22)
    //   the preload score and score 3 (the matchload pin) are different: the claw spins out AUTON_CLAW_OPEN_MS to open
    //   as the cascade starts down, and the robot pulls away after 0.1 s
    return forAlliance({
        // start against the west wall at (-60.42, -0.80) facing 120 (60 deg off the wall), the back corner 0.25 in off
        // it, with a pin in the claw. no toggle, it drives off at once (24 in bot 2026-12-21)
        step::claw(ClawDirection::Stopped), // no intake on the way to the goal (2026-12-23)
        step::cascadeTo(20.0, true), // lifts the pin a touch off the floor first so it doesn't drag, waits for it
        step::cascadeTo(nearGoal(0), false), // false = don't wait, it raises while path 0 drives

        // score the preload on the goal at (-47, -24) from 180 (path 0): 13 in straight at 120, a tight 4 in radius
        // corner, and 6 in dead straight down the goal line, so if it swings wide at the corner it's back on the line
        // before the aligner. strict. run 232157 used a smooth curve that only lined up 2 in out, swung 2 in wide off
        // it and stopped 2.5 in off the score spot with the goal off the notch centre. the line runs 0.25 in west of the
        // goal centre (x = -47.43), the last run still came in that much wide. at the goal the cascade drops and the
        // claw spins out to open as it starts down (spinning out opens it), and the robot pulls away at once with no
        // wait. only this score opens the claw
        step::path(0),
        step::cascadeTo(clawAt(AUTON_NEAR_GOAL_IN[0] - 1.0)), // on the goal it lowers 1 in first and waits for it
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG, false),
        step::clawFor(ClawDirection::Out, AUTON_CLAW_OPEN_MS),
        step::wait(100), // holds 0.1 s after the drop starts before pulling away

        // back out 7 in north, turn to face the middle wall cup pin at (-70, -24) and drive 16 in straight onto it from
        // 234.6, pushing the other two away. 3 deg left of straight at the pin (237.6), which the last run picked up too
        // far right, so the pin ends 1.5 in right of the robot's centre line. scoring from 180 makes this approach about
        // 4 deg squarer to the wall than from 129. it ends 10.4 in from the pin, a little past where the wall should
        // stop it, so it finishes pressed on the wall. the back off and turn are strict so the straight starts on its line.
        // no close here, it would cut the opening short: the claw intakes before the pickup anyway
        step::loose(step::straightAbsolute(-47.43, -9.79, false)), // loose back off, the strict turn lines it up (2026-12-23)
        step::clawFor(ClawDirection::In, AUTON_CLAW_CLOSE_MS, true), // close before the turn so it doesn't sit on the wheel
        step::claw(ClawDirection::IdleIn),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG, false), // lowers through the turn, no wait
        step::turnTo(234.6),
        step::claw(ClawDirection::In), // full intake onto the pin, which closes it too
        step::straightAbsolute(-60.32, -18.95), // 0.25 in short of (-60.52, -19.09) along 234.6, the pin 4 pickup mirrored (2026-12-23)
        step::driveFor(7.0, 0.0, 300), // left side only, swings it clockwise to curl into the wall (2026-12-23)
        step::wait(AUTON_CLAW_GRAB_MS),

        // back 20 in out of the wall turning onto the goal line due north of the goal at (-47, -24) (path 8), and
        // 11.8 in straight down onto it from 180, strict. every score is from a cardinal heading. a plain release, no
        // spin out: the claw stops, the cascade lowers to the floor and the robot waits AUTON_CLAW_RELEASE_MS
        step::claw(ClawDirection::IdleIn),
        step::cascadeTo(nearGoal(1), false),
        step::loose(step::path(8)),
        step::straightAbsolute(-47.18, -16.89), // 0.1 in further in than the locked -16.79 (2026-12-22)
        step::claw(ClawDirection::Stopped),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG, false),
        step::wait(AUTON_CLAW_RELEASE_MS),

        // matchload: back 9 in straight north closing the claw, across north of the goal to (-36, -15), down the east
        // side of it and of the pin at (-48, -48), and onto the loader at (-70, -59) from 270 (path 1, the old
        // matchload pickup, 0.5 in north and 2 in further in at (-59.70, -58.00): runs took the pin a touch left and
        // stopped 1.5 to 2 in short)
        step::clawFor(ClawDirection::Out, AUTON_CLAW_OPEN_MS), // spins out to open as it backs away (2026-12-22)
        step::loose(step::straightAbsolute(-47.18, -7.79, false)),
        step::loose(step::turnTo(122.8)),
        step::clawFor(ClawDirection::In, AUTON_CLAW_CLOSE_MS, true), // close before driving forward, then idle in
        step::claw(ClawDirection::IdleIn),
        step::loose(step::straightAbsolute(-36.00, -15.00)),
        step::loose(step::turnTo(180)),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG),
        step::claw(ClawDirection::In), // full intake onto the matchload pin
        step::path(1),
        step::wait(AUTON_CLAW_GRAB_MS),

        // back 22 in east along the south wall, turn north, and up the east side of the goal at (-47, -24) onto the
        // goal at (-47, 24) from 0 in one strict path (path 2). its last 6 in are dead straight up the goal line, so a
        // wide swing coming round the curve is back on the line before the goal. run 011224's loose path 2 let go
        // 30.7 deg off and 3.4 in east mid-curve, so the separate straight ran in at about 345 and twisted on the goal.
        // with an 8 in tail run 035907 still started it 19 deg off and 1.8 in east, swung 1.6 in west and hit the goal
        // 0.9 in short, and the settle's push into it knocked the pin out. with a 12 in tail it still missed, so the
        // curve is now about twice as gentle (32.5 in least radius, 15.9 before) and the tail 6 in. the claw pulls in
        // nothing (stopped) the whole way carrying the matchload pin, no intake (2026-12-23)
        step::claw(ClawDirection::Stopped),
        step::cascadeTo(farGoal(0), false),
        step::loose(step::straightAbsolute(-35.70, -58.50, false)),
        step::loose(step::slow(step::turnTo(10), 0.75)), // 0.75 speed, so it takes about 1.33 times as long (2026-12-23)
        // the curve (path 2) ends loose at (-47.09, 6) h0, then a strict straight up the goal line onto the goal like pin
        // 4's score. path 2 with a 6 in tail on the end came in 1.4 to 2.1 in west every run: still turning as it reached
        // the tail it overshot the line and the settle could only twist it on the goal (2026-12-23)
        step::loose(step::path(2)),
        step::straightAbsolute(-47.09, 16.75), // strict score
        // dropped like the preload: on the goal it lowers 1 in first and waits for it, then the claw spins out to open
        // as the cascade starts down, and the robot pulls away after 0.1 s
        step::cascadeTo(clawAt(AUTON_FAR_GOAL_IN[0] - 1.0)),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG, false),
        step::clawFor(ClawDirection::Out, AUTON_CLAW_OPEN_MS),
        step::wait(100),

        // back 7.2 in, turn and drive 16 in straight onto the middle wall cup pin at (-70, 24) from 305.4, pushing the
        // other two away. strict like the (-70, -24) pickup. no close after score 3's open, the claw intakes before the
        // pickup anyway
        // the approach is the (-70, -24) pickup's mirrored across y = 0 (heading 234.6 -> 305.4, end (-60.44, 19.03)),
        // the back off stopping on that line at this goal's x. run 2026-12-22 had the pin left of the old 300.6 line's
        step::loose(step::straightAbsolute(-47.09, 9.55, false)), // loose back off like after pin 1, the strict turn lines it up (2026-12-23)
        step::turnTo(305.4),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG),
        step::claw(ClawDirection::In), // full intake onto the pin, which closes it too
        step::straightAbsolute(-60.32, 18.95), // 0.25 in short of (-60.52, 19.09) along 305.4 (2026-12-23)
        step::driveFor(0.0, 7.0, 300), // right side only, pin 2's swing mirrored: anticlockwise to curl into the wall (2026-12-23)
        step::wait(AUTON_CLAW_GRAB_MS),

        // back out of the wall turning to face north (path 12), and 14 in straight onto the goal at (-47, 24) from 0
        step::claw(ClawDirection::IdleIn),
        step::cascadeTo(farGoal(1), false),
        step::loose(step::path(12)),
        step::straightAbsolute(-47.09, 16.75), // strict score
        step::claw(ClawDirection::Stopped),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG, false),
        step::wait(AUTON_CLAW_RELEASE_MS),

        // back 7.5 in, take the pin at (-24, 0) from 111.8, and carry it straight on east onto the centre goal at (0, 0),
        // scoring from 90: path 9 curves from the pickup at (-31.24, 2.90) onto the y = 0 line at (-14.8, 0), it waits
        // there for the cascade to finish rising, then 8 in straight in to (-6.8, 0) (2026-12-22). the robot stays there, parked at the centre goal. paths 10 and 13 (the old score on the goal
        // at (-47, 24) from 270 and the park) are unused (24 in bot 2026-12-22)
        step::clawFor(ClawDirection::Out, AUTON_CLAW_OPEN_MS), // spins out to open as it backs away (2026-12-22)
        step::loose(step::straightAbsolute(-47.09, 9.25, false)),
        step::loose(step::turnTo(111.8)),
        // facing the pin the claw spins out to open (AUTON_CLAW_OPEN_MS, it stays open) and the robot drives onto it
        // open so it comes round the cup and pin, then at the end it intakes at full power to close on it (2026-12-23).
        // the straight ends 1 in further along 111.8 than (-32.17, 3.27)
        step::clawFor(ClawDirection::Out, AUTON_CLAW_OPEN_MS),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG),
        // loose, the open claw catches the pin anyway. run 003321's loose end let go 1.52 in short of (-31.24, 2.90), so
        // the end is 0.3 in further along 111.8 to stop about 20% closer, then another 0.25 in (2026-12-23)
        step::loose(step::straightAbsolute(-30.73, 2.70)),
        step::claw(ClawDirection::In),
        step::wait(AUTON_CLAW_GRAB_MS),
        step::claw(ClawDirection::IdleIn),
        step::cascadeTo(centreGoal(), false), // raises on the way
        step::path(9), // strict: the curve onto the y = 0 line, stopping at (-14.8, 0) facing 90, 8 in off the score spot
        step::cascadeTo(centreGoal()), // waits until it's fully up before going in
        step::straightAbsolute(-6.80, 0.00), // strict score
        step::claw(ClawDirection::Stopped),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG, false),
        step::wait(AUTON_CLAW_RELEASE_MS),
    }, alliance);
}
#endif
