#pragma once

// Robot device assignments shared by both ends of the link.
// tracking wheel ports, negative = reversed. set the signs so the parallel wheel counts up driving forward (+Y at
// heading 0) and the perpendicular wheel counts up moving right (+X at heading 0)
constexpr int PARALLEL_TRACKING_WHEEL_PORT = 6; // the wheel that rolls when the robot drives forward
constexpr int PERPENDICULAR_TRACKING_WHEEL_PORT = -5; // the wheel that rolls when the robot moves sideways
// drive ports, negative = reversed. positive voltage on both sides drives forward, the same front as the tracking wheels
#define LEFT_DRIVE_WHEEL_PORTS {-10, -9, -8, 7}
#define RIGHT_DRIVE_WHEEL_PORTS {1, 2, -3, 4}

// drive motor ports for the X and H drives (RobotDrive in config/robotDrive.hpp picks which drive the link configures)
// negative = reversed. set the signs so positive voltage drives each group its positive way (mpc/drivetrain.hpp):
// forward on every X drive wheel, forward on the H drive sides, and left on the H drive strafe wheel
// PLACEHOLDER ports until those drives are built
#define XDRIVE_FL_PORTS {-1}
#define XDRIVE_FR_PORTS {2}
#define XDRIVE_BL_PORTS {-3}
#define XDRIVE_BR_PORTS {4}
#define HDRIVE_LEFT_PORTS LEFT_DRIVE_WHEEL_PORTS
#define HDRIVE_RIGHT_PORTS RIGHT_DRIVE_WHEEL_PORTS
#define HDRIVE_STRAFE_PORTS {11}

#define CASCADE_RED_PORTS {-11, 13} // cascade motors that are red if CASCADE_MIXED_CARTRIDGES is true, negative reverses one
#define CASCADE_GREEN_PORTS {-12, 14} // cascade motors with green cartridges, negative reverses one
constexpr int TOGGLE_PORT = 15; // toggle spinner motor, negative reverses it
constexpr int CLAW_PORT = 19; // claw motor, negative reverses it
