#include "autonomous/autonStep.hpp"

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
std::vector<AutonStep> autonRoutine() {
    return {};
}
