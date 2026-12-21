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
    // cascade heights with this many pins already on each goal
    constexpr auto lowerGoal = [](int pinsBelow) { return AUTON_CASCADE_LOWER_GOAL_DEG + pinsBelow * AUTON_CASCADE_STACK_DEG; };
    constexpr auto upperGoal = [](int pinsBelow) { return AUTON_CASCADE_UPPER_GOAL_DEG + pinsBelow * AUTON_CASCADE_STACK_DEG; };
    // the claw pulls in at CLAW_IDLE_MV except while it spins out to let go or open
    return forAlliance({
        // start with the back toggle mech in the field toggle and a pin in the claw
        // each cascade raise for a goal starts about a second before the robot starts the drive into it, so it's up by
        // the time the robot reaches the goal (24 in bot 2026-12-21)
        step::claw(ClawDirection::IdleIn),
        step::cascadeTo(lowerGoal(0), false),
        step::toggleFor(true, AUTON_TOGGLE_SPIN_MS, true),

        // score the preload on the goal at (-47, -24) from 135
        step::path(0),
        step::cascadeTo(lowerGoal(0) - AUTON_CASCADE_SET_DOWN_DEG),
        step::claw(ClawDirection::Out),
        step::wait(AUTON_CLAW_RELEASE_MS),

        // back out and take the middle wall cup pin at (-70, -24) from 240 with the claw open, pushing the other two away
        // step::loose() moves are ones the next move corrects anyway (back offs before a turn, turns before a straight or
        // path, setups before a path), they end without the settle. scores, pickups and the setups right before a short
        // pickup straight stay strict (24 in bot 2026-12-21)
        step::loose(step::straightAbsolute(-57.16, -14.07, false)),
        step::loose(step::turnTo(231.7)),
        step::loose(step::straightAbsolute(-46.03, -5.27, false)),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG, false),
        step::path(1),
        step::claw(ClawDirection::In),
        step::wait(AUTON_CLAW_GRAB_MS),
        step::claw(ClawDirection::IdleIn),

        // down the west side and onto the goal at (-47, -24) from 45
        step::loose(step::straightAbsolute(-57.62, -17.49, false)),
        step::loose(step::turnTo(182)),
        step::loose(step::straightAbsolute(-58.50, -41.98)),
        step::loose(step::turnBy(-182, true)), // turns counterclockwise past 180
        step::waitUntilFromEnd(60.0), // deg left, about 0.4 s before the turn ends
        step::cascadeTo(lowerGoal(1), false),
        step::waitUntilDone(),
        step::path(2),
        step::cascadeTo(lowerGoal(1) - AUTON_CASCADE_SET_DOWN_DEG),
        step::claw(ClawDirection::Out),
        step::wait(AUTON_CLAW_RELEASE_MS),

        // take the cup pin at (-48, -48) from 200, carry it 4 in south and score it on the same goal from 0
        step::loose(step::straightAbsolute(-57.44, -34.26, false)),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG, false),
        step::loose(step::turnTo(96.8)),
        step::straightAbsolute(-43.91, -35.89),
        step::turnTo(200),
        // pickups end 2 in, scores 4 in and the matchload 4 in further along their heading than first planned, the
        // robot stopped on its targets but the claw was short of every stack and pickup (24 in bot 2026-12-21)
        step::straightAbsolute(-45.27, -39.65),
        step::claw(ClawDirection::In),
        step::wait(AUTON_CLAW_GRAB_MS),
        step::claw(ClawDirection::IdleIn),
        step::loose(step::straightAbsolute(-46.65, -43.41)),
        step::cascadeTo(lowerGoal(2), false),
        step::loose(step::turnTo(358.4)),
        step::straightAbsolute(-47.02, -30.38),
        step::cascadeTo(lowerGoal(2) - AUTON_CASCADE_SET_DOWN_DEG),
        step::claw(ClawDirection::Out),
        step::wait(AUTON_CLAW_RELEASE_MS),

        // take the cup pin at (-24, -24) from 45 and score it on the same goal from 270
        step::loose(step::straightAbsolute(-46.82, -37.38, false)),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG, false),
        step::loose(step::turnTo(263.4)),
        step::straightAbsolute(-35.65, -36.08, false),
        step::turnTo(45),
        step::straightAbsolute(-30.00, -30.42),
        step::claw(ClawDirection::In),
        step::wait(AUTON_CLAW_GRAB_MS),
        step::claw(ClawDirection::IdleIn),
        step::cascadeTo(lowerGoal(3), false),
        // back to path 3's start, its curve started from here tightens to a 2.6 in radius
        step::straightAbsolute(-31.41, -31.83, false),
        step::path(3),
        step::cascadeTo(lowerGoal(3) - AUTON_CASCADE_SET_DOWN_DEG),
        step::claw(ClawDirection::Out),
        step::wait(AUTON_CLAW_RELEASE_MS),

        // matchload A PIN (no cup) at the corner loader from 270 with the aligner tip on the wall
        step::loose(step::straightAbsolute(-33.42, -23.30, false)),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG, false),
        // one forward curve onto the loader line and 6 in straight in, instead of backing there facing away and
        // turning around (turn 19.2, back to (-45.70, -58.50), turn 270, straight in)
        step::loose(step::turnTo(200)),
        step::path(7),
        step::claw(ClawDirection::In),
        step::wait(AUTON_CLAW_GRAB_MS),
        step::claw(ClawDirection::IdleIn),

        // back across the field and score on the goal at (-47, 24) from 315
        step::loose(step::straightAbsolute(-50.70, -58.50, false)),
        step::loose(step::path(4)),
        step::cascadeTo(upperGoal(0), false),
        step::loose(step::turnTo(315)),
        step::straightAbsolute(-42.09, 18.91),
        step::cascadeTo(upperGoal(0) - AUTON_CASCADE_SET_DOWN_DEG),
        step::claw(ClawDirection::Out),
        step::wait(AUTON_CLAW_RELEASE_MS),

        // take the cup pin at (-24, 0) from 142 and score it on the same goal from 315
        step::loose(step::straightAbsolute(-36.44, 13.26, false)),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG, false),
        step::turnBy(-173.2),
        step::straightAbsolute(-30.59, 5.84),
        step::claw(ClawDirection::In),
        step::wait(AUTON_CLAW_GRAB_MS),
        step::claw(ClawDirection::IdleIn),
        step::loose(step::turnBy(-175.1)),
        step::cascadeTo(upperGoal(1), false),
        step::loose(step::straightAbsolute(-33.61, 10.43)),
        step::loose(step::turnTo(315)),
        step::straightAbsolute(-42.09, 18.91),
        step::cascadeTo(upperGoal(1) - AUTON_CASCADE_SET_DOWN_DEG),
        step::claw(ClawDirection::Out),
        step::wait(AUTON_CLAW_RELEASE_MS),

        // take the middle wall cup pin at (-70, 24) from 307.5 with the claw open, pushing the other two away
        step::loose(step::straightAbsolute(-36.44, 13.26, false)),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG, false),
        step::loose(step::turnTo(61.8)),
        step::loose(step::straightAbsolute(-50.00, 6.00, false)),
        step::loose(step::turnTo(330)),
        step::path(5),
        step::claw(ClawDirection::In),
        step::wait(AUTON_CLAW_GRAB_MS),
        step::claw(ClawDirection::IdleIn),

        // score it on the goal at (-47, 24) from 0
        step::loose(step::straightAbsolute(-57.60, 17.42, false)),
        step::loose(step::turnTo(319.6)),
        step::loose(step::straightAbsolute(-46.80, 4.72, false, true)),
        step::waitUntilFromEnd(6.0), // in left, about 0.4 s before the straight ends
        step::cascadeTo(upperGoal(2), false),
        step::waitUntilDone(),
        step::loose(step::turnTo(0)),
        step::straightAbsolute(-46.80, 16.72),
        step::cascadeTo(upperGoal(2) - AUTON_CASCADE_SET_DOWN_DEG),
        step::claw(ClawDirection::Out),
        step::wait(AUTON_CLAW_RELEASE_MS),

        // go to center zone
        step::straightAbsolute(-46.80, 9.72, false),
        step::claw(ClawDirection::IdleIn),
        step::cascadeTo(AUTON_CASCADE_FLOOR_DEG, false),
        step::path(6),
    }, alliance);
}
#endif
