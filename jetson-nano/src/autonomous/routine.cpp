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
    // claw height (in) to cascade degrees, and the score height on the goal at (-24, -47) with this many pins on it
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
    constexpr bool CLAW_OPEN_TEST = false;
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

    // MIDDLE ONLY, true runs only this instead of the scoring route below: from the start against the south wall at
    // x = 0 (facing 0, path 0's first point) straight up to the middle at (0, -8). set false for the scoring route
    constexpr bool MIDDLE_ONLY = true;
    if (MIDDLE_ONLY) {
        return forAlliance({
            step::straightAbsolute(0.0, -8.0),
        }, alliance);
    }

    // the 24 in bot's pins 1 and 2 (its latest steps, 2026-12-26) moved onto this bot's side of the field: turned 90 deg
    // and mirrored across x = 0, (x, y) -> (y, x) and heading h -> 450 - h. its goal at (-47, -24) is the goal at
    // (-24, -47) and its wall cup pin at (-70, -24) is the one at (-24, -70). the mirror swaps left and right, so the
    // 24's left side swing at the wall pin is a right side swing here. the heights are the 24's pins 1 and 2
    // (AUTON_GOAL_IN). paths 0 and 7 are its paths 0 and 8 moved the same way. paths 1 to 6 are the old route's and
    // unused. then it parks backed onto the south wall at x = 0, turning the toggle as it backs in (2026-12-26)
    return forAlliance({
        // start backed against the wall. raise the cascade to 350 deg, then drop it to the floor with the claw pulling in
        // and intake the floor pin for 1 s. lift it to 100 deg, drive 2 in forward, back to 1.25 in off the wall
        // (2 forward, 0.75 back) and toggle for 2 s there. the cascade raises to the pin 1 height
        // as path 0 drives
        step::claw(ClawDirection::Stopped),
        step::cascadeTo(350.0), // up to 350 deg (about 1.5 in over 300), waits until it's there
        step::claw(ClawDirection::In), // pulls in as it drops
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG), // down to the floor, waits until it's there
        step::wait(1000), // intake the pin on the floor
        step::claw(ClawDirection::IdleIn),
        step::cascadeTo(100.0, false), // up to 100 deg, doesn't wait
        step::straightRelative(2.0), // forward 2 in
        // back 0.75 in to 1.25 in off the wall. relative, so it backs along its heading: an absolute point turned it
        // when the start was off x = 0 (it started at (-0.5, -63.4) and the point was 0.5 in to the side)
        step::straightRelative(-0.5),
        step::toggleFor(false, 2000, true), // toggle reverse 2 s (forward spun it the wrong way), waits for it
        step::cascadeTo(goal(0), false), // raises to the pin 1 height as path 0 drives

        // score the preload on the goal at (-24, -47) from 270 (path 0): north off the wall, a curve (7.2 in least
        // radius) onto the goal line at (-10.61, -47.43) facing 270, and 6 in dead straight along it. strict. on the goal it lowers 1 in first and
        // waits for it, then the cascade drops and the claw spins out to open, and the robot pulls away after 0.1 s
        step::path(0),
        step::cascadeTo(clawAt(AUTON_GOAL_IN[0] - 1.0)),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG, false),
        step::clawFor(ClawDirection::Out, AUTON_CLAW_OPEN_MS),
        step::wait(100),

        // back out 7 in east (loose), closing the claw as soon as the open is done (it catches on the way down if it
        // stays open), turn to face the middle wall cup pin at (-24, -70) and drive straight onto it from 215.4 with
        // full intake, then the right side alone swings it anticlockwise to curl into the wall and make sure of the cup
        step::loose(step::straightAbsolute(-9.79, -47.43, false, true)), // starts backing, doesn't wait
        step::wait(AUTON_CLAW_OPEN_MS - 100), // the rest of the open
        step::clawFor(ClawDirection::In, AUTON_CLAW_CLOSE_MS, true),
        step::claw(ClawDirection::IdleIn),
        step::waitUntilDone(),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG, false), // lowers through the turn, no wait
        step::turnTo(215.4),
        step::claw(ClawDirection::In),
        step::straightAbsolute(-18.95, -60.32), // the 24's (-60.32, -18.95) moved over
        step::driveFor(0.0, 7.0, 300), // right side only, the 24's left side swing mirrored
        step::wait(AUTON_CLAW_GRAB_MS),

        // back 20 in out of the wall turning onto the goal line due east of the goal at (-24, -47) (path 7), and
        // straight onto it from 270, strict. a plain release: the claw stops, the cascade lowers and the robot waits
        // AUTON_CLAW_RELEASE_MS
        step::claw(ClawDirection::IdleIn),
        step::cascadeTo(goal(1), false),
        step::loose(step::path(7)),
        step::straightAbsolute(-16.89, -47.18),
        step::claw(ClawDirection::Stopped),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG, false),
        step::wait(AUTON_CLAW_RELEASE_MS),

        // to the middle: back 7 in east opening the claw, close it, over to (0, -55), turn to face 0 (north) and drive up
        // the x = 0 line to (0, -12.8), 6 in short of the 24's stop at the centre goal (-6.8, 0) moved onto this side
        step::clawFor(ClawDirection::Out, AUTON_CLAW_OPEN_MS),
        step::loose(step::straightAbsolute(-9.79, -47.18, false, true)), // starts backing, doesn't wait
        step::wait(AUTON_CLAW_OPEN_MS), // the open, then close at once so it doesn't catch
        step::clawFor(ClawDirection::In, AUTON_CLAW_CLOSE_MS, true),
        step::claw(ClawDirection::IdleIn),
        step::waitUntilDone(),
        step::loose(step::turnTo(128.6)),
        step::loose(step::straightAbsolute(0.0, -55.0)),
        step::turnTo(0),
        step::straightAbsolute(0.0, -12.8),
    }, alliance);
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
        // start 1 in ahead of the west wall spot (-60.42, -0.80) facing 120 (60 deg off the wall), AUTON_START_FORWARD_IN,
        // with a pin in the claw. the toggle spins 1 s without holding anything up while the robot backs 1 in onto the
        // wall (loose, the wall stops it), then path 0 drives off from the wall spot (2026-12-26)
        step::claw(ClawDirection::Stopped), // no intake on the way to the goal (2026-12-23)
        step::cascadeTo(20.0, true), // lifts the pin a touch off the floor first so it doesn't drag, waits for it
        step::straightRelative(-1.0), // back 1 in onto the wall, loose so it stops on the wall
        step::toggleFor(true, 1000, false), // toggle forward 1 s, doesn't wait
        step::loose(step::straightRelative(-AUTON_START_FORWARD_IN)), // back onto the wall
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
