#pragma once

#include "config/constants/robotSelect.hpp"

#include <cstdint>

// the #else of each ROBOT_15IN block holds the 24 in bot's values, not tuned yet: the 15 in bot's values unless noted, so their comments describe the 15 in bot's measurements

/* - - - - - - - - - - - - - - [PORTS] - - - - - - - - - - - - - - */

#if defined(ROBOT_15IN)
#define CASCADE_PORTS {-11, 13, -12, 14} // cascade motors, all green, negative reverses one
constexpr int TOGGLE_PORT = 15; // toggle spinner motor, negative reverses it
constexpr int CLAW_PORT = 19; // claw motor, negative reverses it
#else
#define CASCADE_PORTS {-11, 13, -12, 14} // cascade motors, all green, negative reverses one
constexpr int TOGGLE_PORT = 15; // toggle spinner motor, negative reverses it
constexpr int CLAW_PORT = 16; // claw motor, negative reverses it. TODO: placeholder, 19 is the perpendicular tracking wheel, check the claw's real port (24 in bot 2026-12-20)
#endif

/* - - - - - - - - - - - - - - [CASCADE] - - - - - - - - - - - - - - */

#if defined(ROBOT_15IN)
constexpr double CASCADE_MIN_DEG = 0.0; // lowest height, motor degrees from where it sat at startup
constexpr double CASCADE_MAX_DEG = 950.0; // highest height (motor deg)
constexpr int CASCADE_RPM = 200; // speed of every cascade motor going up, held or moving to a height (rpm), the green cartridge's max
constexpr double CASCADE_DOWN_SCALE = 0.75; // speed going down as a share of going up, for holds, double taps and auton moves
#else
constexpr double CASCADE_MIN_DEG = 0.0; // lowest height, motor degrees from where it sat at startup
constexpr double CASCADE_MAX_DEG = 1490.0; // highest height on the 24" bot (motor deg)
constexpr int CASCADE_RPM = 200; // speed of every cascade motor going up, held or moving to a height (rpm), the green cartridge's max
constexpr double CASCADE_DOWN_SCALE = 0.75; // speed going down as a share of going up, for holds, double taps and auton moves
#endif

constexpr bool CASCADE_LIMITS_ENABLED = true; // if true holding a button stops at CASCADE_MIN_DEG and CASCADE_MAX_DEG
constexpr bool CASCADE_MAX_LIMIT_ENABLED = true; // if false holding up doesn't stop at CASCADE_MAX_DEG, a double tap still goes to it
constexpr bool CASCADE_TAP_ENABLED = true; // if true a double tap goes to max or min, if false it just moves while held
constexpr int CASCADE_TAP_MS = 180; // a press released before this is a tap (ms)
constexpr int CASCADE_DOUBLE_TAP_MS = 300; // a tap that starts this soon after the last tap ended is a double tap (ms)
constexpr int CASCADE_LCD_LINE = 4; // brain screen line the cascade height is shown on
constexpr uint32_t CASCADE_LCD_MS = 100; // minimum period between cascade LCD prints (ms)
constexpr int CASCADE_LOOP_MS = 10; // control loop period (ms)

/* - - - - - - - - - - - - - - [TOGGLE] - - - - - - - - - - - - - - */

#if defined(ROBOT_15IN)
constexpr int TOGGLE_MV = 12000; // voltage while a button is held (mV)
constexpr double TOGGLE_GEAR_RATIO = 2.0; // motor turns per toggle mech turn
constexpr double TOGGLE_START_DEG = 0.0; // mech angle a tap can end on (deg out of 360), 0 is where it sat at startup
constexpr double TOGGLE_END_DEG = 180.0; // other mech angle a tap can end on (deg out of 360)
constexpr double TOGGLE_STOP_TOLERANCE_DEG = 1.0; // mech within this of an end angle counts as on it (deg)
constexpr int TOGGLE_TAP_RPM = 200; // speed of a tap turn (rpm), the gearset's max: green 200, red 100, blue 600
#else
constexpr int TOGGLE_MV = 12000; // voltage while a button is held (mV)
constexpr double TOGGLE_GEAR_RATIO = 2.0; // motor turns per toggle mech turn
constexpr double TOGGLE_START_DEG = 0.0; // mech angle a tap can end on (deg out of 360), 0 is where it sat at startup
constexpr double TOGGLE_END_DEG = 180.0; // other mech angle a tap can end on (deg out of 360)
constexpr double TOGGLE_STOP_TOLERANCE_DEG = 1.0; // mech within this of an end angle counts as on it (deg)
constexpr int TOGGLE_TAP_RPM = 200; // speed of a tap turn (rpm), the gearset's max: green 200, red 100, blue 600
#endif

constexpr int TOGGLE_TAP_MS = 250; // a press released before this is a tap turn (ms)
constexpr int TOGGLE_LCD_LINE = 5; // brain screen line for toggle fault messages
constexpr uint32_t TOGGLE_LCD_MS = 100; // minimum period between toggle LCD prints (ms)
constexpr int TOGGLE_LOOP_MS = 10; // control loop period (ms)

#if defined(ROBOT_15IN)
constexpr int TOGGLE_CURRENT_LIMIT_MA = 1200; // current limit on the toggle motor (mA), 2500 is the motor's max, lower gives the cascade more
#else
constexpr int TOGGLE_CURRENT_LIMIT_MA = 1200; // current limit on the toggle motor (mA), 2500 is the motor's max, lower gives the cascade more
#endif

/* - - - - - - - - - - - - - - [CLAW] - - - - - - - - - - - - - - */

#if defined(ROBOT_15IN)
constexpr int CLAW_MV = 12000; // voltage while in or out is held (mV)
constexpr int CLAW_IDLE_MV = 3000; // voltage pulling in during driver control while neither button is held (mV)
#else
constexpr int CLAW_MV = 12000; // voltage while in or out is held (mV)
constexpr int CLAW_IDLE_MV = 3000; // voltage pulling in during driver control while neither button is held (mV)
#endif

constexpr int CLAW_LOOP_MS = 10; // control loop period (ms)

#if defined(ROBOT_15IN)
constexpr int CLAW_CURRENT_LIMIT_MA = 1500; // current limit on the claw motor (mA) while not spinning out, 2500 is the motor's max, lower gives the drive and cascade more
constexpr int CLAW_OUT_CURRENT_LIMIT_MA = 2500; // current limit on the claw motor while spinning out (mA), driver control and auton
#else
constexpr int CLAW_CURRENT_LIMIT_MA = 1500; // current limit on the claw motor (mA) while not spinning out, 2500 is the motor's max, lower gives the drive and cascade more
constexpr int CLAW_OUT_CURRENT_LIMIT_MA = 2500; // current limit on the claw motor while spinning out (mA), driver control and auton
#endif

/* - - - - - - - - - - - - - - [AUTON MECHANISM MOVES] - - - - - - - - - - - - - - */

#if defined(ROBOT_15IN)
// mechanism moves the Nano sends over the link
constexpr double AUTON_CASCADE_TOLERANCE_DEG = 20.0; // cascade within this of its target counts as there (motor deg)
constexpr int AUTON_CASCADE_TIMEOUT_MS = 2500; // longest a step waits for the cascade (ms)
constexpr int AUTON_TOGGLE_TIMEOUT_MS = 1500; // longest a step waits for a toggle turn (ms)
#else
// mechanism moves the Nano sends over the link
constexpr double AUTON_CASCADE_TOLERANCE_DEG = 20.0; // cascade within this of its target counts as there (motor deg)
constexpr int AUTON_CASCADE_TIMEOUT_MS = 2500; // longest a step waits for the cascade (ms)
constexpr int AUTON_TOGGLE_TIMEOUT_MS = 1500; // longest a step waits for a toggle turn (ms)
#endif
