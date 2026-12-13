#pragma once


#include "main.h"
#include "localization/odometry.hpp"
#include "config/constants.h"
#include "subsystems/drivetrain.hpp"
#include "subsystems/cascade.hpp"
#include "subsystems/toggle.hpp"
#include "subsystems/claw.hpp"
#include "protocol/serial.hpp"

inline pros::Controller controller(pros::E_CONTROLLER_MASTER);

inline pros::Rotation parallelTrackingWheel(PARALLEL_TRACKING_WHEEL_PORT);
inline pros::Rotation perpendicularTrackingWheel(PERPENDICULAR_TRACKING_WHEEL_PORT);

inline pros::MotorGroup leftMotors(LEFT_DRIVE_WHEEL_PORTS, pros::v5::MotorGears::blue);
inline pros::MotorGroup rightMotors(RIGHT_DRIVE_WHEEL_PORTS, pros::v5::MotorGears::blue);

// cascade lift motors, split by cartridge, the red group is green if CASCADE_MIXED_CARTRIDGES is false
inline pros::MotorGroup cascadeRedMotors(
    CASCADE_RED_PORTS, CASCADE_MIXED_CARTRIDGES ? pros::v5::MotorGears::red : pros::v5::MotorGears::green);
inline pros::MotorGroup cascadeGreenMotors(CASCADE_GREEN_PORTS, pros::v5::MotorGears::green);

// motor that spins the field toggles
inline pros::Motor toggleMotor(TOGGLE_PORT, pros::v5::MotorGears::green);

// claw motor, run like an intake
inline pros::Motor clawMotor(CLAW_PORT, pros::v5::MotorGears::green);

inline daydream::Drivetrain drivetrain(controller, leftMotors, rightMotors);

// hold L1 or L2 to raise or lower, if CASCADE_TAP_ENABLED is true a double tap goes to the top or bottom
inline daydream::Cascade cascade(
    controller, cascadeRedMotors, cascadeGreenMotors, pros::E_CONTROLLER_DIGITAL_L1, pros::E_CONTROLLER_DIGITAL_L2);

// tap B or down to turn the mech forward or back to the next end angle, hold to spin
inline daydream::Toggle toggle(
    controller, toggleMotor, pros::E_CONTROLLER_DIGITAL_B, pros::E_CONTROLLER_DIGITAL_DOWN);

// hold R1 to pull in or R2 to push out
inline daydream::Claw claw(
    controller, clawMotor, pros::E_CONTROLLER_DIGITAL_R1, pros::E_CONTROLLER_DIGITAL_R2);

// link to the Nano, which drives during autonomous. settings in config/constants.h ([NANO])
inline SerialLink nanoLink(BRAIN_LINK_PORT, NANO_LINK_BAUD, packets::buildLinkConfig(),
                           NANO_LINK_USE_USB ? SerialProtocol::Transport::USB : SerialProtocol::Transport::RS485);
