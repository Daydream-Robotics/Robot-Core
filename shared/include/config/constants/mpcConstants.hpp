#pragma once

#include "config/constants/robotSelect.hpp"

#include <cstddef>

#include "config/constants/driveConstants.hpp"

// the #else of each ROBOT_15IN block holds the 24 in bot's values

/* - - - - - - - - - - - - - - [MPC] - - - - - - - - - - - - - - */
// used by the Nano's MPC. wheel size, track width and gear ratio come from [ROBOT DIMS]. tuning notes in docs/MPC_DOCS.md

#if defined(ROBOT_15IN)
// horizons (compile-time, the controller's matrix sizes depend on them)
constexpr std::size_t MPC_PREDICTION_HORIZON = 15; // F, steps
constexpr std::size_t MPC_CONTROL_HORIZON = 15; // V, steps
constexpr double MPC_SAMPLE_PERIOD = 0.02; // control step (s)
constexpr double MPC_COMMAND_DELAY = 0.06; // s from solving to the motors responding, motor_step fits about 50-60 ms plus the brain's speed reading lagging the IMEs. after #316 and the 2026-12-21 motor refit fwd_rev at 0.10 wobbled driving forward, turn rate sd 70 and 56 deg/s (peak 214) against 12-16 reversing, like the 24 in bot did (15 in bot 2026-12-21)
constexpr double MPC_OMEGA_OBSERVER_GAIN = 0.25; // share of each wheel speed reading the MPC's estimate takes, the rest is the motor model's step from the voltages sent, 1 uses the readings as they are. the gentle S tracked the same at 0.25 and 1 (15 in bot 2026-12-14)

// motor model at the wheel: omega_dot = -a*omega + b*V
// a doesn't depend on the gear ratio, b scales with it (identifyMotorModel fits b on motor speed * gear ratio)
// fit on the 450 rpm diff / H drive bot
// motor_step fits A and B with its own dead time, which is the motor's and not MPC_COMMAND_DELAY (15 in bot 2026-12-14, 2-8 V)
// refit 2026-12-21 at DRIVE_CURRENT_LIMIT_MA 2500 searching dead times to 160 ms: 2-8 V steps fit 48 ms dead, friction 1.00 V, rms 0.61 rad/s, so the old 48 ms wasn't the 50 ms search edge
// the 2026-12-14 fit at 1500 mA (searched to 50 ms): A 6.8 B 29.1 friction 0.70 V at 48 ms dead, rms 1.13-1.21 rad/s
constexpr double MPC_MOTOR_A = 7.0; // motor time-constant (1/s), 143 ms, motor_step fit with a 48 ms dead time and MPC_MOTOR_FRICTION_V (15 in bot 2026-12-21)
constexpr double MPC_MOTOR_FRICTION_V = 1.0; // voltage the drive's friction cancels while the wheels turn (V), the MPC adds it in the direction each group's ref speed turns, motor_step fit (15 in bot 2026-12-21), it needs 2.3-2.9 V to start from rest (2026-12-15). motor_step fits it as voltage taken off the command, the MPC uses this * tanh(group speed / MPC_MOTOR_FRICTION_SMOOTH_RAD_S), which also slows the wheels while they coast at 0 V
constexpr double MPC_MOTOR_FRICTION_SMOOTH_RAD_S = 1.0; // the MPC's friction voltage follows tanh(group speed / this) so it doesn't jump at 0 (rad/s)
constexpr double MPC_MOTOR_B = 32.1; // motor gain constant (rad/s^2 per V), 4.58 rad/s per V steady above the friction, motor_step fit at DRIVE_CURRENT_LIMIT_MA 2500 (15 in bot 2026-12-21), was 29.1 at 1500 mA

// reference generation
constexpr double MPC_A_MAX = 80.0; // max accel/decel of the reference (in/s^2)
constexpr double MPC_REF_WHEEL_FRAC = 0.76; // the reference plans each group up to this fraction of MPC_REF_WHEEL_TOP_RAD_S, the rest is left for steering
constexpr double MPC_REF_WHEEL_TOP_RAD_S = 41.0; // top speed a drive group reaches on the ground at 12 V (rad/s), the motor model fits up to about 8.5 V then flattens to 40-43, the model's 51 made the reference plan 39 and the outer group sat at 11.3 V and 30 rad/s on a curve exit (15 in bot 2026-12-15)
constexpr double MPC_REF_MAX_LAG_IN = 1.5; // robot more than this far behind the reference: move the trajectory clock back so the plan is only this far ahead (in), at 1.0 the 15 in bot froze 3 in off a reverse 2.6 in hook with heading and position pulling against each other, sim at 2.0 made reverse ends worse (2026-12-15)
constexpr double MPC_END_APPROACH_IN = 8.0; // within this of the path end the reference blends from the robot's sideways offset onto the path, arriving on the end point along the end heading (in), 0 turns it off. without it field_s_left ended 0.14 in forward and 0.72 in reverse, the reverse 0.71 sideways (15 in bot 2026-12-21)
constexpr double MPC_END_APPROACH_MAX_DEG = 15.0; // most the blend angles the reference off the path (deg), a larger offset is only partly blended in and the rest is left to the normal tracking
#else
// horizons (compile-time, the controller's matrix sizes depend on them)
constexpr std::size_t MPC_PREDICTION_HORIZON = 15; // F, steps
constexpr std::size_t MPC_CONTROL_HORIZON = 15; // V, steps
constexpr double MPC_SAMPLE_PERIOD = 0.02; // control step (s)
constexpr double MPC_COMMAND_DELAY = 0.06; // s from solving to the motors responding, rounded to whole MPC_SAMPLE_PERIOD steps. fwd_rev with MPC_P_THETA 1000 and MPC_Q_U 15: the forward legs' turn rate sd was 19 and 33 deg/s at 0.10, 4 and 15 at 0.08, 4 and 4-6 at 0.06 (2 runs, as calm as reverse), and the 96 in forward leg went to 1.03 in rms at 0.16. the body's turn follows the wheels' about 85 ms late as a first-order lag the MPC doesn't model, a longer delay predicts further with that wrong model (24 in bot 2026-12-19)
constexpr double MPC_OMEGA_OBSERVER_GAIN = 0.25; // share of each wheel speed reading the MPC's estimate takes, the rest is the motor model's step from the voltages sent, 1 uses the readings as they are. the gentle S tracked the same at 0.25 and 1 (15 in bot 2026-12-14)

// motor model at the wheel: omega_dot = -a*omega + b*V
// a doesn't depend on the gear ratio, b scales with it (identifyMotorModel fits b on motor speed * gear ratio)
// fit on the 450 rpm diff / H drive bot
// motor_step fits A and B with its own dead time, which is the motor's and not MPC_COMMAND_DELAY (15 in bot 2026-12-14, 2-8 V)
// the fits below searched dead times only up to 50 ms and the friction fit ended at 48 ms, refit with EKF_CALIB_MOTOR_DEAD_MAX_SEC
// dead 10 ms: A 6.3, B 23.5 / 30 ms: A 7.1, B 26.3 / 50 ms: A 8.1, B 29.7 / 70 ms: A 9.5, B 34.5 (without friction)
// with friction the 2-8 V steps fit 0.70 V on both runs, A 6.8 B 29.1 at 48 ms dead and A 4.8 B 21.4 at 16 ms, rms 1.13-1.21 rad/s against 1.64-1.70 without
constexpr double MPC_MOTOR_A = 6.4; // motor time-constant (1/s), 156 ms, motor_step fit of 2-8 V steps with a 36 ms dead time and friction, rms 0.55 rad/s (24 in bot 2026-12-19)
constexpr double MPC_MOTOR_FRICTION_V = 0.8; // voltage the drive's friction cancels while the wheels turn (V), the MPC adds it in the direction each group's ref speed turns, motor_step fit (24 in bot 2026-12-19). motor_step fits it as voltage taken off the command, the MPC uses this * tanh(group speed / MPC_MOTOR_FRICTION_SMOOTH_RAD_S), which also slows the wheels while they coast at 0 V
constexpr double MPC_MOTOR_FRICTION_SMOOTH_RAD_S = 1.0; // the MPC's friction voltage follows tanh(group speed / this) so it doesn't jump at 0 (rad/s)
constexpr double MPC_MOTOR_B = 28.9; // motor gain constant (rad/s^2 per V), 4.52 rad/s per V steady above the friction, motor_step fit at DRIVE_CURRENT_LIMIT_MA 2500 (24 in bot 2026-12-19)

// reference generation
constexpr double MPC_A_MAX = 120.0; // max accel/decel of the reference (in/s^2), at 100 fwd_rev's legs finished about 0.1 s sooner but the forward legs ran 0.25-0.27 in rms against 0.18-0.23 and the 48 in reverse leg stopped 11 deg off and 0.8 in to the side (24 in bot 2026-12-19). 120 for the 30 s auton, the last run's drives sat within 3 s of the 80 limit (24 in bot 2026-12-21), back to 80 if the ends drift
constexpr double MPC_REF_WHEEL_FRAC = 0.76; // the reference plans each group up to this fraction of MPC_REF_WHEEL_TOP_RAD_S, the rest is left for steering
constexpr double MPC_REF_WHEEL_TOP_RAD_S = 41.0; // top speed a drive group reaches on the ground at 12 V (rad/s), kept from the 15 in bot (its model gave 51, the ground 40-43). the 24 in bot's motor_step model gives 50.6 at 12 V but the steps stop at 8 V, so check the ground top speed before raising it (2026-12-19)
constexpr double MPC_REF_MAX_LAG_IN = 1.5; // robot more than this far behind the reference: move the trajectory clock back so the plan is only this far ahead (in), at 1.0 the 15 in bot froze 3 in off a reverse 2.6 in hook with heading and position pulling against each other, sim at 2.0 made reverse ends worse (2026-12-15)
constexpr double MPC_END_APPROACH_IN = 8.0; // within this of the path end the reference blends from the robot's sideways offset onto the path, arriving on the end point along the end heading (in), 0 turns it off. the 0.3 s horizon covers only 1-2 in while braking into the end, too little for a tank drive to close an offset, so the right S's reverse leg ended 1.2-1.3 in to the side (24 in bot 2026-12-20)
constexpr double MPC_END_APPROACH_MAX_DEG = 15.0; // most the blend angles the reference off the path (deg), a larger offset is only partly blended in and the rest is left to the normal tracking
#endif

constexpr double MPC_REF_REPLAN_DV = 15.0; // planned speed this far above the measured speed: replan from the robot's speed (in/s)

#if defined(ROBOT_15IN)
// the 15 in bot slides about 5x as far in forward left turns as in forward right turns whichever curve comes first, backward the two sides are closer and right turns slid more at higher turn rates (2026-12-15)
constexpr double MPC_SLIP_FORWARD_LEFT = 0.10; // tank drive sideways slide the MPC predicts driving forward in a left turn (s): outward speed (in/s) per in/s^2 of sideways accel, omni wheels, tight S and mirror fit 0.104-0.109 (15 in bot 2026-12-15)
constexpr double MPC_SLIP_FORWARD_RIGHT = 0.09; // tank drive sideways slide the MPC predicts driving forward in a right turn (s). after the 2026-12-21 motor refit and MPC_COMMAND_DELAY 0.06, 4 LiDAR-on s15 S runs fit 0.092 at no lag (0.159 at lag 0.24) and at 0.04 the right-first S ended 1.45-1.53 in outward after its last right turn. was 0.04 from 2026-12-15 fits of 0.005-0.055 (15 in bot 2026-12-21)
constexpr double MPC_SLIP_REVERSE_LEFT = 0.18; // tank drive sideways slide the MPC predicts driving backward in a left turn (counterclockwise) (s), 13 tight S runs fit 0.190 +- 0.019, the last 4 0.176 (15 in bot 2026-12-15)
constexpr double MPC_SLIP_RATE_FORWARD_LEFT = 0.0; // tank drive slip the MPC adds per rad/s of turn rate driving forward in a left turn (s per rad/s), each MPC_SLIP_* plus this * |turn rate| is the slip, at 0.065 with no constant part it predicted half the slide at the slow end of the tight S's last curve and ended 1.1-1.7 in outward (15 in bot 2026-12-15)
constexpr double MPC_SLIP_RATE_FORWARD_RIGHT = 0.0; // like MPC_SLIP_RATE_FORWARD_LEFT in a right turn (s per rad/s)
constexpr double MPC_SLIP_RATE_REVERSE_LEFT = 0.0; // like MPC_SLIP_RATE_FORWARD_LEFT driving backward in a left turn (s per rad/s), slip growing with turn rate didn't fit backward better than MPC_SLIP_REVERSE_LEFT alone (2026-12-15)
constexpr double MPC_SLIP_RATE_REVERSE_RIGHT = 0.0; // like MPC_SLIP_RATE_REVERSE_LEFT in a right turn (s per rad/s)
constexpr double MPC_SLIDE_LAG_FORWARD_S = 0.0; // time constant the MPC's predicted slide follows the slip term with driving forward (s), 17 tight S runs fit 0.08-0.13 but at 0.07 the 15 in bot turned 4-6 deg past the path heading in the last curve and ended 0.9-1.5 in outward (2026-12-15)
constexpr double MPC_SLIDE_LAG_REVERSE_S = 0.05; // time constant the MPC's predicted slide follows the slip term with driving backward (s), fits 0.07-0.10 and cut the reverse slide's rms 26-35 percent against no lag, at 0.08 sim ended 1.1 in off if the robot's lag was half (15 in bot 2026-12-15)
constexpr double MPC_SLIP_REVERSE_RIGHT = 0.17; // tank drive sideways slide the MPC predicts driving backward in a right turn (clockwise) (s). 4 LiDAR-on s15 S runs fit about 0.17 at MPC_SLIDE_LAG_REVERSE_S 0.05 (0.201 at lag 0.13) after the 2026-12-21 motor refit. was 0.14, 13 tight S runs fit 0.098 +- 0.036 (15 in bot 2026-12-15)
constexpr double MPC_A_LAT_MAX = 34.0; // max sideways accel in corners (in/s^2), every drive and heading mode: caps corner speed at sqrt(a_lat / curvature). at 80 the 15 in bot slid about 4 in wide on a 20 in radius at 39 in/s (2026-12-14), at 40 it pulled 47-64 in/s^2 while tracking and lost grip above about 50 on a 15 in radius, 34 costs about 0.1 s per path in sim (2026-12-15)

// cost weights
constexpr double MPC_P_X = 150.0; // output weight for x, field frame so keep it equal to MPC_P_Y
constexpr double MPC_P_Y = 150.0; // output weight for y
constexpr double MPC_P_THETA = 1000.0; // output weight for theta, 10 deg off costs about as much as 0.45 in off. at 2500 with MPC_COMMAND_DELAY 0.06 fwd_rev's forward legs still wobbled, turn rate sd 13-17 deg/s against 4-8 reversing, rms 0.16-0.29 in. at 1000 forward 5-6 and reverse 5-7 deg/s, rms 0.19-0.31 in, end headings within 0.3 deg, so MPC_Q_U stays 5 (15 in bot 2026-12-21)
constexpr double MPC_Q_U = 5.0; // input change penalty
constexpr double MPC_Q_ZERO_MULT = 2.0; // multiplier for the first input change penalty
constexpr double MPC_Q_FINAL_MULT = 1.0; // multiplier for the last input change penalty
constexpr double MPC_P_FINAL_MULT = 20.0; // multiplier for the last output weight
constexpr double MPC_END_THETA_MULT = 5.0; // heading weight multiplier for stages whose ref stopped at the path end, 20 made the commands chatter 4x in sim
constexpr double MPC_END_CROSS_MULT = 0.5; // multiplier for the position weight across the end heading for stages whose ref stopped at the path end, at 0.2 the 15 in bot straightened in the last 3 in and ended 0.5-1.3 in to the side (2026-12-14), at 1.0 reverse ends hooked 5-17 deg off the end heading for 0-0.35 in less side error (2026-12-15)
#else
// the 15 in bot slides about 5x as far in forward left turns as in forward right turns whichever curve comes first, backward the two sides are closer and right turns slid more at higher turn rates (2026-12-15)
constexpr double MPC_SLIP_FORWARD_LEFT = 0.10; // tank drive sideways slide the MPC predicts driving forward in a left turn (s): outward speed (in/s) per in/s^2 of sideways accel. LiDAR-off fits (0.059 on 4 tight S runs) are low because the perpendicular wheel misses the slide. With LiDAR in, a 1.5 lap ccw circle fit 0.137-0.15, but 0.14 ended 2.14 in outward and wobbled versus 1.64 at 0.10, the miss is the pose estimate lagging the slide between LiDAR frames, not this (24 in bot 2026-12-20)
constexpr double MPC_SLIP_FORWARD_RIGHT = 0.04; // tank drive sideways slide the MPC predicts driving forward in a right turn (s), 4 tight S runs with LiDAR off fit 0.056 at no lag. With LiDAR in, a 1.5 lap cw circle fit 0.142-0.155 and ended 1.12 in outward (tape about 2), no worse than left turns at 0.10, and raising the left toward its fit made it worse, so kept (24 in bot 2026-12-20)
constexpr double MPC_SLIP_REVERSE_LEFT = 0.18; // tank drive sideways slide the MPC predicts driving backward in a left turn (counterclockwise) (s), 4 tight S runs with LiDAR off fit 0.244 at lag 0.08 (tune fit slip prints -0.244), 0.269 +- 0.005 at the best lag 0.12, but 0.244 / 0.210 at lag 0.08 took the right S's reverse leg from rms 0.70-0.72 to 1.06-2.52 in and jumpier. LiDAR on runs placed the robot 2-4 in off in turns and can't be used to judge these (24 in bot 2026-12-20)
constexpr double MPC_SLIP_RATE_FORWARD_LEFT = 0.0; // tank drive slip the MPC adds per rad/s of turn rate driving forward in a left turn (s per rad/s), each MPC_SLIP_* plus this * |turn rate| is the slip, at 0.065 with no constant part it predicted half the slide at the slow end of the tight S's last curve and ended 1.1-1.7 in outward (15 in bot 2026-12-15)
constexpr double MPC_SLIP_RATE_FORWARD_RIGHT = 0.0; // like MPC_SLIP_RATE_FORWARD_LEFT in a right turn (s per rad/s)
constexpr double MPC_SLIP_RATE_REVERSE_LEFT = 0.0; // like MPC_SLIP_RATE_FORWARD_LEFT driving backward in a left turn (s per rad/s), slip growing with turn rate didn't fit backward better than MPC_SLIP_REVERSE_LEFT alone (2026-12-15)
constexpr double MPC_SLIP_RATE_REVERSE_RIGHT = 0.0; // like MPC_SLIP_RATE_REVERSE_LEFT in a right turn (s per rad/s)
constexpr double MPC_SLIDE_LAG_FORWARD_S = 0.0; // time constant the MPC's predicted slide follows the slip term with driving forward (s), 0.05 didn't stop the 24 in bot's forward yaw wobble (2026-12-19), 17 tight S runs fit 0.08-0.13 but at 0.07 the 15 in bot turned 4-6 deg past the path heading in the last curve and ended 0.9-1.5 in outward (2026-12-15)
constexpr double MPC_SLIDE_LAG_REVERSE_S = 0.05; // time constant the MPC's predicted slide follows the slip term with driving backward (s), 4 tight S runs with LiDAR off fit 0.12 (rms 2.25 in/s, 2.51 at 0.08, 4.32 at no lag) but 0.08 tracked worse, see MPC_SLIP_REVERSE_LEFT, like the 15 in bot's fit lags running past the path (24 in bot 2026-12-20)
constexpr double MPC_SLIP_REVERSE_RIGHT = 0.14; // tank drive sideways slide the MPC predicts driving backward in a right turn (clockwise) (s), 4 tight S runs with LiDAR off fit 0.210 at lag 0.08, kept with MPC_SLIP_REVERSE_LEFT (24 in bot 2026-12-20)
constexpr double MPC_A_LAT_MAX = 28.0; // max sideways accel in corners (in/s^2), every drive and heading mode: caps corner speed at sqrt(a_lat / curvature). on the 24 in bot's 24 in radius circles with LiDAR off 34 tracked at rms 0.60 ccw and 0.97 cw, 28 at 0.42-0.70 ccw and 0.73-0.87 cw, about 9 percent slower in curves (2026-12-20). at 80 the 15 in bot slid about 4 in wide on a 20 in radius at 39 in/s (2026-12-14), at 40 it pulled 47-64 in/s^2 while tracking and lost grip above about 50 on a 15 in radius, 34 costs about 0.1 s per path in sim (2026-12-15)

// cost weights
constexpr double MPC_P_X = 150.0; // output weight for x, field frame so keep it equal to MPC_P_Y
constexpr double MPC_P_Y = 150.0; // output weight for y
constexpr double MPC_P_THETA = 1000.0; // output weight for theta, 10 deg off costs about as much as 0.45 in off. the 15 in bot's 2500 wobbled the 24 in bot 4-5 Hz driving forward even at MPC_Q_U 15 (turn rate sd 33-43 deg/s, reverse 12-13), 1000 cut the start of each leg but the wobble still grew until MPC_COMMAND_DELAY 0.06 (2026-12-19)
constexpr double MPC_Q_U = 15.0; // input change penalty, at the 15 in bot's 5 the 24 in bot wobbled 3-5 Hz driving forward (turn rate sd 26-53 deg/s, reverse 6-28), 15 helped a little on its own, kept with MPC_P_THETA 1000 and MPC_COMMAND_DELAY 0.06 (2026-12-19)
constexpr double MPC_Q_ZERO_MULT = 2.0; // multiplier for the first input change penalty
constexpr double MPC_Q_FINAL_MULT = 1.0; // multiplier for the last input change penalty
constexpr double MPC_P_FINAL_MULT = 20.0; // multiplier for the last output weight
constexpr double MPC_END_THETA_MULT = 5.0; // heading weight multiplier for stages whose ref stopped at the path end, 20 made the commands chatter 4x in sim
constexpr double MPC_END_CROSS_MULT = 0.5; // multiplier for the position weight across the end heading for stages whose ref stopped at the path end, on the 24 in bot's left S 0.4 and 0.75 ended within run to run spread of 0.5 (reverse 1.1-1.4 in right), the reverse miss builds before this acts (2026-12-20). on the 15 in bot 0.2 straightened in the last 3 in and ended 0.5-1.3 in to the side (2026-12-14), at 1.0 reverse ends hooked 5-17 deg off the end heading for 0-0.35 in less side error (2026-12-15)
#endif

// limits
constexpr double MPC_V_MAX = 12.0; // max drive voltage (V)

#if defined(ROBOT_15IN)
constexpr double MPC_DELTA_U_MAX = 2.0; // max voltage increase per step (V)
constexpr double MPC_DELTA_U_MIN = -2.0; // max voltage decrease per step (V)
#else
constexpr double MPC_DELTA_U_MAX = 2.0; // max voltage increase per step (V)
constexpr double MPC_DELTA_U_MIN = -2.0; // max voltage decrease per step (V)
#endif

constexpr double MPC_X_FIELD_MAX = 200.0; // max |x| from field center (in), past the 72in field edge so the bound stays inactive
constexpr double MPC_Y_FIELD_MAX = 200.0; // max |y| from field center (in), past the 72in field edge so the bound stays inactive

#if defined(ROBOT_15IN)
constexpr double MPC_OMEGA_WHEEL_MAX = 45.0; // max wheel speed (rad/s), hard constraint, above the 42 measured at 12 V and under the 47.1 free speed of a 450 rpm wheel
#else
constexpr double MPC_OMEGA_WHEEL_MAX = 45.0; // max wheel speed (rad/s), hard constraint, above the 42 measured at 12 V and under the 47.1 free speed of a 450 rpm wheel
#endif

/* - - - - - - - - - - - - - - [MPC X DRIVE] - - - - - - - - - - - - - - */
#if defined(ROBOT_15IN)
// used by the Nano's MPC when it runs kinematics::XDrive. group order FL, FR, BL, BR (see mpc/drivetrain.hpp)
// PLACEHOLDERS until the X drive is built: measure the geometry, identify a and b per wheel
// the motor model is the diff drive's, geared from its ratio to XDRIVE_GEAR_RATIO
constexpr double XDRIVE_WHEEL_DIAMETER_INCHES = 3.25; // omni wheel diameter (in)
constexpr double XDRIVE_GEAR_RATIO = 450.0/600.0; // 450 rpm wheel / 600 rpm cartridge
constexpr double XDRIVE_RHO = 7.0; // robot center to each wheel's contact point (in)
constexpr double XDRIVE_MOTOR_A = MPC_MOTOR_A; // motor time-constant per wheel (1/s)
constexpr double XDRIVE_MOTOR_B = MPC_MOTOR_B * XDRIVE_GEAR_RATIO / DRIVE_GEAR_RATIO; // motor gain constant per wheel (rad/s^2 per V)
#else
// used by the Nano's MPC when it runs kinematics::XDrive. group order FL, FR, BL, BR (see mpc/drivetrain.hpp)
// PLACEHOLDERS until the X drive is built: measure the geometry, identify a and b per wheel
// the motor model is the diff drive's, geared from its ratio to XDRIVE_GEAR_RATIO
constexpr double XDRIVE_WHEEL_DIAMETER_INCHES = 3.25; // omni wheel diameter (in)
constexpr double XDRIVE_GEAR_RATIO = 450.0/600.0; // 450 rpm wheel / 600 rpm cartridge
constexpr double XDRIVE_RHO = 7.0; // robot center to each wheel's contact point (in)
constexpr double XDRIVE_MOTOR_A = MPC_MOTOR_A; // motor time-constant per wheel (1/s)
constexpr double XDRIVE_MOTOR_B = MPC_MOTOR_B * XDRIVE_GEAR_RATIO / DRIVE_GEAR_RATIO; // motor gain constant per wheel (rad/s^2 per V)
#endif

/* - - - - - - - - - - - - - - [MPC H DRIVE] - - - - - - - - - - - - - - */
#if defined(ROBOT_15IN)
// used by the Nano's MPC when it runs kinematics::HDrive. group order L, R, strafe (see mpc/drivetrain.hpp)
// positive strafe voltage must push the robot left, reverse the strafe motor on the brain if it doesn't
// side groups use the measured diff drive fit (same 450 rpm bot), the strafe group is still a PLACEHOLDER: identify a and b on the robot
// the motor model is the diff drive's, geared from its ratio to each group's ratio
constexpr double HDRIVE_WHEEL_DIAMETER_INCHES = 3.25; // side wheel diameter (in)
constexpr double HDRIVE_GEAR_RATIO = 450.0/600.0; // side wheel rpm / cartridge rpm
constexpr double HDRIVE_STRAFE_GEAR_RATIO = 600.0/600.0; // strafe wheel rpm / cartridge rpm
constexpr double HDRIVE_TRACK_WIDTH = 10.5; // side wheel track width (in)
constexpr double HDRIVE_STRAFE_WHEEL_DIAMETER_INCHES = 3.25; // strafe wheel diameter (in)
constexpr double HDRIVE_STRAFE_OFFSET = 0.0; // strafe wheel forward offset from the robot center (in)
constexpr double HDRIVE_SIDE_MOTOR_A = MPC_MOTOR_A; // side groups motor time-constant (1/s)
constexpr double HDRIVE_SIDE_MOTOR_B = MPC_MOTOR_B * HDRIVE_GEAR_RATIO / DRIVE_GEAR_RATIO; // side groups motor gain constant (rad/s^2 per V)
constexpr double HDRIVE_STRAFE_MOTOR_A = MPC_MOTOR_A; // strafe group motor time-constant (1/s), TODO: identify on the robot
constexpr double HDRIVE_STRAFE_MOTOR_B = MPC_MOTOR_B * HDRIVE_STRAFE_GEAR_RATIO / DRIVE_GEAR_RATIO; // strafe group motor gain constant (rad/s^2 per V), TODO: identify on the robot
#else
// used by the Nano's MPC when it runs kinematics::HDrive. group order L, R, strafe (see mpc/drivetrain.hpp)
// positive strafe voltage must push the robot left, reverse the strafe motor on the brain if it doesn't
// side groups use the measured diff drive fit (same 450 rpm bot), the strafe group is still a PLACEHOLDER: identify a and b on the robot
// the motor model is the diff drive's, geared from its ratio to each group's ratio
constexpr double HDRIVE_WHEEL_DIAMETER_INCHES = 3.25; // side wheel diameter (in)
constexpr double HDRIVE_GEAR_RATIO = 450.0/600.0; // side wheel rpm / cartridge rpm
constexpr double HDRIVE_STRAFE_GEAR_RATIO = 600.0/600.0; // strafe wheel rpm / cartridge rpm
constexpr double HDRIVE_TRACK_WIDTH = 10.5; // side wheel track width (in)
constexpr double HDRIVE_STRAFE_WHEEL_DIAMETER_INCHES = 3.25; // strafe wheel diameter (in)
constexpr double HDRIVE_STRAFE_OFFSET = 0.0; // strafe wheel forward offset from the robot center (in)
constexpr double HDRIVE_SIDE_MOTOR_A = MPC_MOTOR_A; // side groups motor time-constant (1/s)
constexpr double HDRIVE_SIDE_MOTOR_B = MPC_MOTOR_B * HDRIVE_GEAR_RATIO / DRIVE_GEAR_RATIO; // side groups motor gain constant (rad/s^2 per V)
constexpr double HDRIVE_STRAFE_MOTOR_A = MPC_MOTOR_A; // strafe group motor time-constant (1/s), TODO: identify on the robot
constexpr double HDRIVE_STRAFE_MOTOR_B = MPC_MOTOR_B * HDRIVE_STRAFE_GEAR_RATIO / DRIVE_GEAR_RATIO; // strafe group motor gain constant (rad/s^2 per V), TODO: identify on the robot
#endif