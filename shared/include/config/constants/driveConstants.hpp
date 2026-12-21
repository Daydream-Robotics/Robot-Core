#pragma once

#include "config/constants/robotSelect.hpp"

#include <cstdint>

// the #else of each ROBOT_15IN block holds the 24 in bot's values, not tuned yet: the 15 in bot's values unless noted, so their comments describe the 15 in bot's measurements

#if defined(ROBOT_15IN)
constexpr int ROBOT_SIZE_IN = 15; // robot this build is for (in)
#else
constexpr int ROBOT_SIZE_IN = 24; // robot this build is for (in)
#endif

/* - - - - - - - - - - - - - - [PORTS] - - - - - - - - - - - - - - */

#if defined(ROBOT_15IN)
// MCL distance sensors (from dev/odomUpdates), the brain's rangeSensing.cpp reads them. 22 is no port, none are on the robot
constexpr int FRONT_DISTANCE_PORT = 22;
constexpr int LEFT_DISTANCE_PORT = 22;
constexpr int BACK_DISTANCE_PORT = 22;
constexpr int RIGHT_DISTANCE_PORT = 22;
#else
// MCL distance sensors (from dev/odomUpdates), the brain's rangeSensing.cpp reads them. 22 is no port, none are on the robot
constexpr int FRONT_DISTANCE_PORT = 22;
constexpr int LEFT_DISTANCE_PORT = 22;
constexpr int BACK_DISTANCE_PORT = 22;
constexpr int RIGHT_DISTANCE_PORT = 22;
#endif

// Robot device assignments shared by both ends of the link.
#if defined(ROBOT_15IN)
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
#else
// drive ports, negative = reversed. positive voltage on both sides drives forward, the same front as the tracking wheels (24 in bot wiring 2026-12-19)
#define LEFT_DRIVE_WHEEL_PORTS {7, -8, -9, -10}
#define RIGHT_DRIVE_WHEEL_PORTS {1, -2, 3, 4}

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
#endif

/* - - - - - - - - - - - - - - [ROBOT DIMS] - - - - - - - - - - - - - - */

#if defined(ROBOT_15IN)
constexpr double DRIVE_WHEEL_DIAMETER_INCHES = 3.25;
constexpr double DRIVE_GEAR_RATIO = 450.0/600.0; // 450 rpm wheel / 600 rpm cartridge
constexpr double TRACK_WIDTH = 11.56; // drive wheel track width (in), also used by the Nano's MPC, mean of 6 spin fits from the drive IMEs, 11.46 to 11.65 (15 in bot 2026-12-14)
#else
constexpr double DRIVE_WHEEL_DIAMETER_INCHES = 3.25;
constexpr double DRIVE_GEAR_RATIO = 450.0/600.0; // 450 rpm wheel / 600 rpm cartridge
constexpr double TRACK_WIDTH = 11.46; // drive wheel track width (in), also used by the Nano's MPC, mean of 2 spin fits from the drive IMEs, 11.47 and 11.46 (24 in bot 2026-12-20). the 11.61 and 11.62 fits of 2026-12-19 ran at NANO_IMU_HEADING_SCALE 1.0010, which read turns 0.6 percent short
#endif

/* - - - - - - - - - - - - - - [DRIVE] - - - - - - - - - - - - - - */

constexpr int DEADZONE = 2;

#if defined(ROBOT_15IN)
// current limit on every drive motor (mA), 2500 is the motor's max
// with more than 8 motors VEXos lowers every motor's cap, lower limits here give the unlimited motors like the cascade more
// the 15 in bot reached about 34 rad/s at the wheel on 12 V at 1500, 34-38 at 2000 (2026-12-14)
constexpr int DRIVE_CURRENT_LIMIT_MA = 2500;
#else
// current limit on every drive motor (mA), 2500 is the motor's max
// with more than 8 motors VEXos lowers every motor's cap, lower limits here give the unlimited motors like the cascade more
// the 15 in bot reached about 34 rad/s at the wheel on 12 V at 1500, 34-38 at 2000 (2026-12-14)
constexpr int DRIVE_CURRENT_LIMIT_MA = 2500;
#endif

constexpr int DRIVE_LCD_LINE = 1; // brain screen line for the left drive motors' faults and temperatures, the right ones go on the next line
constexpr uint32_t DRIVE_LCD_MS = 250; // minimum period between drive LCD prints (ms)

/* - - - - - - - - - - - - - - [GENERAL] - - - - - - - - - - - - - - */

constexpr int MAX_VOLTAGE = 127;
constexpr int HIGH_VOLTAGE = 100;
constexpr int MID_VOLTAGE = 60;
constexpr int LOW_VOLTAGE = 40;
constexpr int STOP = 0;

enum class DriveType {
    SPLIT_ARCADE,
    TANK
};
