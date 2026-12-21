#pragma once

#include "config/constants/robotSelect.hpp"

#include <cstdint>

// the #else of each ROBOT_15IN block holds the 24 in bot's values

#if defined(ROBOT_15IN)
constexpr int ROBOT_SIZE_IN = 15; // robot this build is for (in)
#else
constexpr int ROBOT_SIZE_IN = 24; // robot this build is for (in)
#endif

/* - - - - - - - - - - - - - - [PORTS] - - - - - - - - - - - - - - */

// Robot device assignments shared by both ends of the link.
#if defined(ROBOT_15IN)
// drive ports, negative = reversed
#define LEFT_DRIVE_WHEEL_PORTS {-10, -9, -8, 7}
#define RIGHT_DRIVE_WHEEL_PORTS {1, 2, -3, 4}

// drive motor ports for the X and H drives, negative = reversed, left on the H drive strafe wheel is positive
#define XDRIVE_FL_PORTS {-1}
#define XDRIVE_FR_PORTS {2}
#define XDRIVE_BL_PORTS {-3}
#define XDRIVE_BR_PORTS {4}
#define HDRIVE_LEFT_PORTS LEFT_DRIVE_WHEEL_PORTS
#define HDRIVE_RIGHT_PORTS RIGHT_DRIVE_WHEEL_PORTS
#define HDRIVE_STRAFE_PORTS {11}
#else
// drive ports, negative = reversed
#define LEFT_DRIVE_WHEEL_PORTS {-10, -9, -8, 7}
#define RIGHT_DRIVE_WHEEL_PORTS {1, 2, -3, 4}

// drive motor ports for the X and H drives, negative = reversed, left on the H drive strafe wheel is positive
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
constexpr double TRACK_WIDTH = 11.56; // drive wheel track width (in), came from mean of 6 spin fits from the drive IMEs
#else
constexpr double DRIVE_WHEEL_DIAMETER_INCHES = 3.25;
constexpr double DRIVE_GEAR_RATIO = 450.0/600.0; // 450 rpm wheel / 600 rpm cartridge
constexpr double TRACK_WIDTH = 11.56; // drive wheel track width (in), came from mean of 6 spin fits from the drive IMEs
#endif

/* - - - - - - - - - - - - - - [DRIVE] - - - - - - - - - - - - - - */

#if defined(ROBOT_15IN)
constexpr int DEADZONE = 2;
#else
constexpr int DEADZONE = 2;
#endif

#if defined(ROBOT_15IN)
// current limit on every drive motor (mA), 2500 is the motor's max
constexpr int DRIVE_CURRENT_LIMIT_MA = 2500;
#else
// current limit on every drive motor (mA), 2500 is the motor's max
constexpr int DRIVE_CURRENT_LIMIT_MA = 2500;
#endif

constexpr int DRIVE_LCD_LINE = 1; // brain screen line for the left drive motors' faults and temperatures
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
