#pragma once


#include "main.h"
#include "localization/odometry.hpp"
#include "config/constants.h"
#include "subsystems/drivetrain.hpp"
#include "subsystems/pneumatics.hpp"
#include "subsystems/cascade.hpp"
#include "protocol/serial.hpp"

inline pros::Controller controller(pros::E_CONTROLLER_MASTER);

inline pros::Rotation parallelTrackingWheel(PARALLEL_TRACKING_WHEEL_PORT);
inline pros::Rotation perpendicularTrackingWheel(PERPENDICULAR_TRACKING_WHEEL_PORT);

inline pros::MotorGroup leftMotors(LEFT_DRIVE_WHEEL_PORTS, pros::v5::MotorGears::blue);
inline pros::MotorGroup rightMotors(RIGHT_DRIVE_WHEEL_PORTS, pros::v5::MotorGears::blue);

// inline pros::MotorGroup intake({INITIAL_INTAKE_PORT, INITIAL_INTAKE_PORT2});
// inline pros::MotorGroup lever({LEVER_ONE_PORT, LEVER_TWO_PORT}, pros::v5::MotorGears::red);

// cascade lift motors
inline pros::MotorGroup cascadeMotors(CASCADE_PORTS, pros::v5::MotorGears::green);

inline pros::IMU imu(IMU_PORT);

inline pros::adi::Pneumatics ballBlocker(BALL_BLOCKER_PORT, false);
inline pros::adi::Pneumatics scoringLifter(SCORING_LIFTER, false);
inline pros::adi::Pneumatics matchloader(MATCHLOADER_PORT, false);
inline pros::adi::Pneumatics descorer(DESCORE_PORT, false);

inline daydream::Drivetrain drivetrain(controller, leftMotors, rightMotors);
inline daydream::Pneumatics pneumatics(
    controller, ballBlocker, scoringLifter, matchloader, descorer);

// hold R1 or R2 to raise or lower, tap to go to the top or bottom
inline daydream::Cascade cascade(
    controller, cascadeMotors, pros::E_CONTROLLER_DIGITAL_R1, pros::E_CONTROLLER_DIGITAL_R2);

// link to the Nano, which drives during autonomous. settings in config/constants.h ([NANO])
inline SerialLink nanoLink(BRAIN_LINK_PORT, NANO_LINK_BAUD, packets::buildLinkConfig(),
                           NANO_LINK_USE_USB ? SerialProtocol::Transport::USB : SerialProtocol::Transport::RS485);
