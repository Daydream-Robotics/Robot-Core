#pragma once

// math constants and unit conversions, the same for both robots
// _PER_ names so they don't clash with LVGL's DEG_TO_RAD and RAD_TO_DEG macros

/* - - - - - - - - - - - - - - [MATH] - - - - - - - - - - - - - - */

constexpr double PI = 3.14159265358979323846; ///< pi to 20 digits
constexpr double TWO_PI = 2.0 * PI; ///< one full turn (rad)
constexpr double HALF_PI = PI / 2.0; ///< a quarter turn (rad)

/* - - - - - - - - - - - - - - [ANGLES] - - - - - - - - - - - - - - */

constexpr double RAD_PER_DEG = PI / 180.0; ///< multiply degrees by this to get radians
constexpr double DEG_PER_RAD = 180.0 / PI; ///< multiply radians by this to get degrees
constexpr double RAD_S_PER_RPM = TWO_PI / 60.0; ///< multiply rpm by this to get rad/s
constexpr double RPM_PER_RAD_S = 60.0 / TWO_PI; ///< multiply rad/s by this to get rpm

/* - - - - - - - - - - - - - - [LENGTHS] - - - - - - - - - - - - - - */

constexpr double MM_PER_IN = 25.4; ///< multiply inches by this to get mm
constexpr double IN_PER_MM = 1.0 / MM_PER_IN; ///< multiply mm by this to get inches
constexpr double IN_PER_CM = 10.0 / MM_PER_IN; ///< multiply cm by this to get inches
constexpr double IN_PER_M = 1000.0 / MM_PER_IN; ///< multiply m by this to get inches
constexpr double M_PER_IN = MM_PER_IN / 1000.0; ///< multiply inches by this to get m
