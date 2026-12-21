#pragma once

#include "config/constants/robotSelect.hpp"

// the #else of each ROBOT_15IN block holds the 24 in bot's values, not tuned yet: the 15 in bot's values unless noted, so their comments describe the 15 in bot's measurements

/* - - - - - - - - - - - - - - [NANO] - - - - - - - - - - - - - - */
// brain <-> Nano link and Nano program settings, used by both sides. the link hardware isn't confirmed yet (docs/SERIAL_PROTOCOL_INTEGRATION_STATUS.md)

#if defined(ROBOT_15IN)
constexpr bool NANO_LINK_USE_USB = true; // true: brain USB port, false: RS-485
constexpr const char* NANO_LINK_DEVICE = "/dev/ttyACM1"; // brain USB port, or the RS-485 UART
constexpr const char* NANO_LINK_BY_ID_MATCH = "V5"; // if NANO_LINK_DEVICE can't be reopened, the link opens the /dev/serial/by-id entry with this in its name that ends in -if02 (the brain's user port)
#else
constexpr bool NANO_LINK_USE_USB = true; // true: brain USB port, false: RS-485
constexpr const char* NANO_LINK_DEVICE = "/dev/ttyACM1"; // brain USB port, or the RS-485 UART
constexpr const char* NANO_LINK_BY_ID_MATCH = "V5"; // if NANO_LINK_DEVICE can't be reopened, the link opens the /dev/serial/by-id entry with this in its name that ends in -if02 (the brain's user port)
#endif

constexpr int NANO_LINK_REOPEN_MS = 200; // wait between tries to reopen the link port after the brain went away (ms)

#if defined(ROBOT_15IN)
constexpr int NANO_LINK_BAUD = 921600; // RS-485 baud, ignored over USB
constexpr int NANO_DE_GPIO = -1; // sysfs GPIO for the RS-485 DE and /RE pins, -1 = none
#else
constexpr int NANO_LINK_BAUD = 921600; // RS-485 baud, ignored over USB
constexpr int NANO_DE_GPIO = -1; // sysfs GPIO for the RS-485 DE and /RE pins, -1 = none
#endif

// folder with the JerryIO path files. the Nano's CMake sets it to the full path of shared/26-27-paths
#ifndef ROBOTCORE_PATHS_DIR
#define ROBOTCORE_PATHS_DIR "../shared/26-27-paths"
#endif

#if defined(ROBOT_15IN)
constexpr const char* NANO_PATH_FILE = ROBOTCORE_PATHS_DIR "/PsychosisPath.txt"; // JerryIO path file the auton follows
#else
constexpr const char* NANO_PATH_FILE = ROBOTCORE_PATHS_DIR "/InsomniaPath.txt"; // JerryIO path file the auton follows
#endif
constexpr const char* NANO_TEST_PATH_FILE = "path.jerryio.txt"; // if this file is where the program runs the auton runs every path in it instead of the match routine
constexpr int NANO_START_RETRY_MS = 1000; // wait between tries when the link or IMU won't start (ms)
constexpr int NANO_IMU_START_TRIES = 5; // tries to start the IMU (on its own thread, the EKF and autons don't wait) before running without it, odom_ekf_ then uses the wheels only

#if defined(ROBOT_15IN)
constexpr int BRAIN_LINK_PORT = 0; // brain smart port of the RS-485 link, ignored over USB. not confirmed yet
#else
constexpr int BRAIN_LINK_PORT = 0; // brain smart port of the RS-485 link, ignored over USB. not confirmed yet
#endif

constexpr int BRAIN_ROTATION_DATA_RATE_MS = 5; // tracking wheel rotation sensors refresh this often, under the link's 10 ms so every state has a new reading (ms)

// Nano status on the brain's screen (STATUS packet, v5-brain/src/link/nanoStatusScreen.cpp)
constexpr int NANO_STATUS_PERIOD_MS = 250; // the Nano sends a status right after a command at most this often (ms)
constexpr int NANO_STATUS_TIMEOUT_MS = 1000; // if nothing comes from the Nano for this long the brain shows the link lost and the IMU and EKF unknown (ms)
constexpr int NANO_STATUS_LCD_MS = 250; // the brain redraws the status lines this often (ms)
constexpr int NANO_STATUS_LCD_LINE = 0; // brain screen line for the robot size, the link and EKF status, how far the robot is off its start pose and READY FOR AUTON
constexpr int NANO_STATUS_IMU_LCD_LINE = 3; // brain screen line for the IMU state and the LiDAR's pose, the "Nano link failed to open" line, which is only drawn when the status isn't
constexpr int NANO_STATUS_LIDAR_ACTIVE_MS = 1000; // the LiDAR shows active while a frame passed every gate within this (ms)
constexpr double NANO_STATUS_START_TOLERANCE_IN = 1.0; // READY FOR AUTON needs the LiDAR's pose within this of the start pose (in)
constexpr double NANO_STATUS_START_TOLERANCE_RAD = 0.0349; // and its heading within this (rad), about 2 deg

// red or blue button on the brain's screen (v5-brain/src/link/allianceSelector.cpp), on top of the status lines on the right
constexpr int ALLIANCE_SELECTOR_WIDTH_PX = 110; // button width (px), the screen is 480 wide
constexpr int ALLIANCE_SELECTOR_HEIGHT_PX = 50; // button height (px), the screen is 240 tall
constexpr int ALLIANCE_SELECTOR_X_PX = -6; // button offset from the screen's right edge (px), negative moves it left
constexpr int ALLIANCE_SELECTOR_Y_PX = 10; // button offset from the screen's vertical middle (px), positive moves it down
constexpr int ALLIANCE_SELECTOR_HIDE_CHECK_MS = 50; // how often LVGL's task checks whether hide() was called (ms)
