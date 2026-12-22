#pragma once

#include "config/constants/robotSelect.hpp"

#include <cstdint>

// the #else of each ROBOT_15IN block holds the 24 in bot's values
/* - - - - - - - - - - - - - - [PORTS] - - - - - - - - - - - - - - */

#if defined(ROBOT_15IN)
#define CASCADE_PORTS {-11, 13, -12, 14} // cascade motors, all green, negative reverses one
constexpr int TOGGLE_PORT = 15; // toggle spinner motor, negative reverses it
constexpr int CLAW_PORT = 19; // claw motor, negative reverses it
#else
#define CASCADE_PORTS {-11, -12, 13, 14} // cascade motors, all green, negative reverses one (24 in bot wiring 2026-12-21)
constexpr int TOGGLE_PORT = -20; // toggle spinner motor, negative reverses it (24 in bot wiring 2026-12-21, reversed after the first auton runs)
constexpr int CLAW_PORT = 15; // claw motor, negative reverses it (24 in bot wiring 2026-12-21)
#endif

/* - - - - - - - - - - - - - - [CASCADE] - - - - - - - - - - - - - - */

#if defined(ROBOT_15IN)
constexpr double CASCADE_MIN_DEG = 0.0; // lowest height, motor degrees from where it sat at startup
constexpr double CASCADE_MAX_DEG = 950.0; // highest height (motor deg)
constexpr int CASCADE_RPM = 200; // speed of every cascade motor going up, held or moving to a height (rpm)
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
// driver wind-in, Y: winds the spool's slack in at CASCADE_WIND_MV until the cascade stops turning, then brakes. 2 V
// can't lift the carriage, so it stops once the string is taut (339-1779 ms in the Nano's wind-in test, 2026-12-22)
constexpr int CASCADE_WIND_MV = 2000; // wind-in voltage (mV)
constexpr uint32_t CASCADE_WIND_MIN_MS = 250; // winds at least this long before it can count as taut (ms)
constexpr uint32_t CASCADE_WIND_CHECK_MS = 100; // how often it checks whether it stopped turning (ms)
constexpr double CASCADE_WIND_STILL_DEG = 3.0; // less than this over a check counts as taut (motor deg)
constexpr uint32_t CASCADE_WIND_TIMEOUT_MS = 3000; // longest it winds before it stops anyway (ms)

/* - - - - - - - - - - - - - - [TOGGLE] - - - - - - - - - - - - - - */

#if defined(ROBOT_15IN)
constexpr int TOGGLE_MV = 12000; // voltage while a button is held (mV)
constexpr double TOGGLE_GEAR_RATIO = 2.0; // motor turns per toggle mech turn
constexpr double TOGGLE_START_DEG = 0.0; // mech angle a tap can end on (deg out of 360), 0 is where it sat at startup
constexpr double TOGGLE_END_DEG = 180.0; // other mech angle a tap can end on (deg out of 360)
constexpr double TOGGLE_STOP_TOLERANCE_DEG = 1.0; // mech within this of an end angle counts as on it (deg)
constexpr int TOGGLE_TAP_RPM = 200; // speed of a tap turn (rpm)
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
constexpr int TOGGLE_CURRENT_LIMIT_MA = 1200; // current limit on the toggle motor (mA)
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
constexpr int CLAW_CURRENT_LIMIT_MA = 1500; // current limit on the claw motor (mA) while not spinning out
constexpr int CLAW_OUT_CURRENT_LIMIT_MA = 2500; // current limit on the claw motor while spinning out (mA)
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
constexpr int AUTON_CASCADE_DOWN_RPM = 150; // auton cascade speed going down (rpm), CASCADE_RPM * CASCADE_DOWN_SCALE
constexpr double AUTON_CASCADE_TRIM_MAX_DEG = 0.0; // height trim off on the 15 in bot, see the 24 in bot's
constexpr double AUTON_CASCADE_TRIM_DEADBAND_DEG = 2.0;
constexpr double AUTON_CASCADE_TRIM_STILL_DEG = 1.0;
constexpr int AUTON_CASCADE_TRIM_PERIOD_MS = 150;
constexpr double AUTON_CASCADE_TRIM_MIN_TARGET_DEG = 40.0;
constexpr int AUTON_CASCADE_WIND_MV = 0; // slack wind-in off on the 15 in bot, see the 24 in bot's
constexpr int AUTON_CASCADE_WIND_MIN_MS = 250;
constexpr int AUTON_CASCADE_WIND_CHECK_MS = 100;
constexpr double AUTON_CASCADE_WIND_STILL_DEG = 3.0;
constexpr int AUTON_CASCADE_WIND_TIMEOUT_MS = 2000;
#else
// mechanism moves the Nano sends over the link
constexpr double AUTON_CASCADE_TOLERANCE_DEG = 20.0; // cascade within this of its target counts as there (motor deg)
constexpr int AUTON_CASCADE_DOWN_RPM = 200; // auton cascade speed going down (rpm), the green cartridge's max, not CASCADE_DOWN_SCALE (24 in bot 2026-12-21)
// height trim: the motors' own position control settles a few degrees short under the cascade's weight, more as they
// heat up (score 1 peaked 186.5 of 188 over six runs, then 181.3 and 179.4 back to back, 24 in bot 2026-12-22). while
// the cascade holds still off its target the Nano commands the target plus the error, so it lands on the real height
constexpr double AUTON_CASCADE_TRIM_MAX_DEG = 25.0; // most the command is moved off the target (motor deg, about 0.7 in), 0 turns the trim off
constexpr double AUTON_CASCADE_TRIM_DEADBAND_DEG = 2.0; // the trim leaves a cascade within this of its target alone (motor deg, about 0.05 in)
constexpr double AUTON_CASCADE_TRIM_STILL_DEG = 1.0; // the cascade counts as holding still once it moved less than this over a trim period (motor deg)
constexpr int AUTON_CASCADE_TRIM_PERIOD_MS = 150; // how often the trim checks the height (ms), long enough for the last trim to act
constexpr double AUTON_CASCADE_TRIM_MIN_TARGET_DEG = 40.0; // no trim on targets under this (motor deg), so the floor isn't pushed into its hard stop
constexpr int AUTON_CASCADE_TIMEOUT_MS = 2500; // longest a step waits for the cascade (ms)
constexpr int AUTON_TOGGLE_TIMEOUT_MS = 1500; // longest a step waits for a toggle turn (ms)
// slack wind-in: the spool's string has slack at the bottom, a different amount each run (13-187 deg below taut over
// five lift tests, 24 in bot 2026-12-22). at auton start the cascade winds in gently until the string goes taut and
// stops turning, and every cascade height after that is from there. it takes 0.3-1.8 s, too long for a match, so it's
// off: the slack is wound in on the brain before every auton and auton zeroes the cascade where it reads at the start
constexpr int AUTON_CASCADE_WIND_MV = 0; // wind-in voltage (mV), 2000 winds in without lifting the carriage, 0 turns it off and zeroes at auton start
constexpr int AUTON_CASCADE_WIND_MIN_MS = 250; // the wind-in runs at least this long before it can count as taut (ms)
constexpr int AUTON_CASCADE_WIND_CHECK_MS = 100; // how often the wind-in checks whether it stopped turning (ms)
constexpr double AUTON_CASCADE_WIND_STILL_DEG = 3.0; // less than this over a check counts as taut (motor deg)
constexpr int AUTON_CASCADE_WIND_TIMEOUT_MS = 2000; // longest the wind-in runs before it takes where it is as taut (ms)
#endif
