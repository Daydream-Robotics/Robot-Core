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
    // cascade heights with this many pins already on each goal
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
    //
    // 5 pins in about 30 s, then parked at the centre goal: the preload and the wall cup pin at (-70, -24) on the goal
    // at (-47, -24), then a matchload from the loader at (-70, -59), the wall cup pin at (-70, 24) and the pin at
    // (-24, 0) on the goal at (-47, 24). the matchload shares the loader with the 15 in bot. paths 3, 4, 5, 6, 7, 9
    // and 11 are older routes' and unused. every score is from a cardinal heading (0, 90, 180 or 270) (24 in bot 2026-12-21)
    //
    // reverse paths 8 and 12 back away from a pickup and turn at once. a turn in place within about 14 in of a goal
    // swings the frame corners (10.9 in out) into it, so every back off from a score is at least 7 in
    //
    // step::loose() moves end without the settle: back offs, turns, reverse paths, and the score straights, which stop
    // against the goal. pickups stay strict
    //
    // claw and cascade, every pin (24 in bot 2026-12-21):
    //   approach with the cascade all the way down (lowered as the robot left the last goal, the blocking cascadeTo
    //   before each pickup only waits if it isn't there yet) and the claw intaking
    //   moving away with it the claw pulls in gently and the cascade raises for the goal, so it's up on arrival
    //   at the goal the claw stops and the cascade starts all the way down to the floor (7 in). the robot waits
    //   AUTON_CLAW_RELEASE_MS while it drops, then pulls away with it still lowering
    //   moving away from the goal the claw closes (intakes AUTON_CLAW_CLOSE_MS, it stays stuck open without it)
    //   the preload score is different: the claw spins out AUTON_CLAW_OPEN_MS to open as the cascade starts down, and
    //   the robot pulls away after 0.1 s with no close
    return forAlliance({
        // start against the west wall at (-60.42, -0.80) facing 120 (60 deg off the wall), the back corner 0.25 in off
        // it, with a pin in the claw. no toggle, it drives off at once (24 in bot 2026-12-21)
        step::claw(ClawDirection::IdleIn),
        step::cascadeTo(nearGoal(0), false),

        // score the preload on the goal at (-47, -24) from 180 (path 0): 13 in straight at 120, a tight 4 in radius
        // corner, and 6 in dead straight down the goal line, so if it swings wide at the corner it's back on the line
        // before the aligner. strict. run 232157 used a smooth curve that only lined up 2 in out, swung 2 in wide off
        // it and stopped 2.5 in off the score spot with the goal off the notch centre. the line runs 0.25 in west of the
        // goal centre (x = -47.43), the last run still came in that much wide. at the goal the cascade drops and the
        // claw spins out to open as it starts down (spinning out opens it), and the robot pulls away at once with no
        // wait. only this score opens the claw
        step::path(0),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG, false),
        step::clawFor(ClawDirection::Out, AUTON_CLAW_OPEN_MS),
        step::wait(100), // holds 0.1 s after the drop starts before pulling away

        // back out 7 in north, turn to face the middle wall cup pin at (-70, -24) and drive 16 in straight onto it from
        // 234.6, pushing the other two away. 3 deg left of straight at the pin (237.6), which the last run picked up too
        // far right, so the pin ends 1.5 in right of the robot's centre line. scoring from 180 makes this approach about
        // 4 deg squarer to the wall than from 129. it ends 10.4 in from the pin, a little past where the wall should
        // stop it, so it finishes pressed on the wall. the back off and turn are strict so the straight starts on its line.
        // no close here, it would cut the opening short: the claw intakes before the pickup anyway
        step::straightAbsolute(-47.43, -9.79, false),
        step::turnTo(234.6),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG),
        step::claw(ClawDirection::In),
        step::straightAbsolute(-60.64, -19.17),
        step::wait(AUTON_CLAW_GRAB_MS),

        // back 20 in out of the wall turning onto the goal line due north of the goal at (-47, -24) (path 8), and
        // 11.8 in straight down onto it from 180, strict. every score is from a cardinal heading. a plain release, no
        // spin out: the claw stops, the cascade lowers to the floor and the robot waits AUTON_CLAW_RELEASE_MS
        step::claw(ClawDirection::IdleIn),
        step::cascadeTo(nearGoal(1), false),
        step::loose(step::path(8)),
        step::straightAbsolute(-47.18, -16.79),
        step::claw(ClawDirection::Stopped),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG, false),
        step::wait(AUTON_CLAW_RELEASE_MS),

        // matchload: back 9 in straight north closing the claw, across north of the goal to (-36, -15), down the east
        // side of it and of the pin at (-48, -48), and onto the loader at (-70, -59) from 270 (path 1, the old
        // matchload pickup, 0.5 in north of it: the last run took the pin a touch left)
        step::clawFor(ClawDirection::In, AUTON_CLAW_CLOSE_MS),
        step::loose(step::straightAbsolute(-47.18, -7.79, false)),
        step::loose(step::turnTo(122.8)),
        step::loose(step::straightAbsolute(-36.00, -15.00)),
        step::loose(step::turnTo(180)),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG),
        step::claw(ClawDirection::In),
        step::path(1),
        step::wait(AUTON_CLAW_GRAB_MS),

        // back 22 in east along the south wall, turn north, up the east side of the goal at (-47, -24) (path 2), and
        // 8 in straight onto the goal at (-47, 24) from 0
        step::claw(ClawDirection::IdleIn),
        step::cascadeTo(farGoal(0), false),
        step::loose(step::straightAbsolute(-35.70, -58.50, false)),
        step::loose(step::turnTo(10)),
        step::loose(step::path(2)),
        step::loose(step::straightAbsolute(-47.09, 16.75)),
        step::claw(ClawDirection::Stopped),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG, false),
        step::wait(AUTON_CLAW_RELEASE_MS),

        // back 7.5 in, turn and drive 18.3 in straight onto the middle wall cup pin at (-70, 24) from 300.6, pushing
        // the other two away. strict like the (-70, -24) pickup, and it stops 9 in from the pin, 2 in deeper than the
        // pickup that missed it
        step::clawFor(ClawDirection::In, AUTON_CLAW_CLOSE_MS),
        step::straightAbsolute(-47.09, 9.25, false),
        step::turnTo(300.6),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG),
        step::claw(ClawDirection::In),
        step::straightAbsolute(-62.82, 18.57),
        step::wait(AUTON_CLAW_GRAB_MS),

        // back out of the wall turning to face north (path 12), and 14 in straight onto the goal at (-47, 24) from 0
        step::claw(ClawDirection::IdleIn),
        step::cascadeTo(farGoal(1), false),
        step::loose(step::path(12)),
        step::loose(step::straightAbsolute(-47.09, 16.75)),
        step::claw(ClawDirection::Stopped),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG, false),
        step::wait(AUTON_CLAW_RELEASE_MS),

        // back 7.5 in, take the pin at (-24, 0) from 111.8, turn to 20 and curve onto the east side of the same goal,
        // scoring from 270 (path 10)
        step::clawFor(ClawDirection::In, AUTON_CLAW_CLOSE_MS),
        step::loose(step::straightAbsolute(-47.09, 9.25, false)),
        step::loose(step::turnTo(111.8)),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG),
        step::claw(ClawDirection::In),
        step::straightAbsolute(-32.17, 3.27),
        step::wait(AUTON_CLAW_GRAB_MS),
        step::claw(ClawDirection::IdleIn),
        step::cascadeTo(farGoal(2), false),
        step::loose(step::turnTo(20)),
        step::loose(step::path(10)),
        step::claw(ClawDirection::Stopped),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG, false),
        step::wait(AUTON_CLAW_RELEASE_MS),

        // reverse east off the goal into the middle (path 13), parked with the rear about 2.5 in off the centre goal
        step::clawFor(ClawDirection::In, AUTON_CLAW_CLOSE_MS),
        step::path(13),
    }, alliance);
}
#endif
