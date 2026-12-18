/**
 * \file constants.h
 *
 * Contains constants used throughout the robot.
 */

#ifndef CONSTANTS_H
#define CONSTANTS_H

#include "config/linkConstants.hpp"
#include <cstddef>
#include <cstdint>

/* - - - - - - - - - - - - - - [PORTS] - - - - - - - - - - - - - - */

// MCL distance sensors (from dev/odomUpdates).
constexpr int FRONT_DISTANCE_PORT = 3;
constexpr int LEFT_DISTANCE_PORT = 2;
constexpr int BACK_DISTANCE_PORT = 8;
constexpr int RIGHT_DISTANCE_PORT = 9;


/* - - - - - - - - - - - - - - [ODOMETRY] - - - - - - - - - - - - - - */

// diameter of tracking wheels in inches
constexpr double PARALLEL_TRACKING_WHEEL_DIAMETER = 2.0086; // rolling forward, new wheel, 3 forward pushes along 96 in read 96.39 in at 2.0167 (15 in bot 2026-12-14)
constexpr double PARALLEL_TRACKING_WHEEL_DIAMETER_BACK = 1.9840; // rolling backward, pushes read 0.94% more backward than forward, 3 tracking_repeat runs at 1.9820 read +0.10, -0.47, -0.54 in off the closure, mean 0.10% of the back travel too far forward (15 in bot 2026-12-14)
constexpr double PERPENDICULAR_TRACKING_WHEEL_DIAMETER = 2.0104; // 2 sideways pushes along 96 in read 97.54 in at 2.0425 (15 in bot 2026-12-14)

// distance from tracking center to wheels
constexpr double PARALLEL_TRACKING_WHEEL_OFFSET = -0.15; // positive is to the right of tracking center, spin fit (CW -0.02, CCW -0.28, 15 in bot 2026-12-14)
constexpr double PERPENDICULAR_TRACKING_WHEEL_OFFSET = 4.43; // positive is behind tracking center, spin fit (CW 4.21, CCW 4.66, 15 in bot 2026-12-14)

/* - - - - - - - - - - - - - - [ROBOT DIMS] - - - - - - - - - - - - - - */

constexpr double DRIVE_WHEEL_DIAMETER_INCHES = 3.25;
constexpr double DRIVE_GEAR_RATIO = 450.0/600.0; // 450 rpm wheel / 600 rpm cartridge
constexpr double TRACK_WIDTH = 11.56; // drive wheel track width (in), also used by the Nano's MPC, mean of 6 spin fits from the drive IMEs, 11.46 to 11.65 (15 in bot 2026-12-14)

/* - - - - - - - - - - - - - - [DRIVE] - - - - - - - - - - - - - - */

constexpr int DEADZONE = 2;
// current limit on every drive motor (mA), 2500 is the motor's max
// with more than 8 motors VEXos lowers every motor's cap, lower limits here give the unlimited motors like the cascade more
// the 15 in bot reached about 34 rad/s at the wheel on 12 V at 1500, 34-38 at 2000 (2026-12-14)
constexpr int DRIVE_CURRENT_LIMIT_MA = 2500;
constexpr int DRIVE_LCD_LINE = 1; // brain screen line for the left drive motors' faults and temperatures, the right ones go on the next line
constexpr uint32_t DRIVE_LCD_MS = 250; // minimum period between drive LCD prints (ms)

/* - - - - - - - - - - - - - - [CASCADE] - - - - - - - - - - - - - - */

constexpr double CASCADE_MIN_DEG = 0.0; // lowest height, motor degrees from where it sat at startup
constexpr double CASCADE_MAX_DEG = 950.0; // highest height (motor deg)
// constexpr double CASCADE_MAX_DEG = 1490.0; // highest height on the 24" bot (motor deg)
constexpr bool CASCADE_MIXED_CARTRIDGES = false; // if true the CASCADE_RED_PORTS motors are red cartridges, if false every cascade motor is green
constexpr int CASCADE_RPM = CASCADE_MIXED_CARTRIDGES ? 100 : 200; // speed of every cascade motor going up, held or moving to a height (rpm), the red max if mixed so the greens don't outrun the reds
constexpr double CASCADE_DOWN_SCALE = 0.75; // speed going down as a share of going up, for holds, double taps and auton moves
constexpr bool CASCADE_LIMITS_ENABLED = true; // if true holding a button stops at CASCADE_MIN_DEG and CASCADE_MAX_DEG
constexpr bool CASCADE_MAX_LIMIT_ENABLED = true; // if false holding up doesn't stop at CASCADE_MAX_DEG, a double tap still goes to it
constexpr bool CASCADE_TAP_ENABLED = true; // if true a double tap goes to max or min, if false it just moves while held
constexpr int CASCADE_TAP_MS = 180; // a press released before this is a tap (ms)
constexpr int CASCADE_DOUBLE_TAP_MS = 300; // a tap that starts this soon after the last tap ended is a double tap (ms)
constexpr int CASCADE_LCD_LINE = 4; // brain screen line the cascade height is shown on
constexpr uint32_t CASCADE_LCD_MS = 100; // minimum period between cascade LCD prints (ms)
constexpr int CASCADE_LOOP_MS = 10; // control loop period (ms)

/* - - - - - - - - - - - - - - [TOGGLE] - - - - - - - - - - - - - - */

constexpr int TOGGLE_MV = 12000; // voltage while a button is held (mV)
constexpr double TOGGLE_GEAR_RATIO = 2.0; // motor turns per toggle mech turn
constexpr double TOGGLE_START_DEG = 0.0; // mech angle a tap can end on (deg out of 360), 0 is where it sat at startup
constexpr double TOGGLE_END_DEG = 180.0; // other mech angle a tap can end on (deg out of 360)
constexpr double TOGGLE_STOP_TOLERANCE_DEG = 1.0; // mech within this of an end angle counts as on it (deg)
constexpr int TOGGLE_TAP_RPM = 200; // speed of a tap turn (rpm), the gearset's max: green 200, red 100, blue 600
constexpr int TOGGLE_TAP_MS = 250; // a press released before this is a tap turn (ms)
constexpr int TOGGLE_LCD_LINE = 5; // brain screen line for toggle fault messages
constexpr uint32_t TOGGLE_LCD_MS = 100; // minimum period between toggle LCD prints (ms)
constexpr int TOGGLE_LOOP_MS = 10; // control loop period (ms)
constexpr int TOGGLE_CURRENT_LIMIT_MA = 1200; // current limit on the toggle motor (mA), 2500 is the motor's max, lower gives the cascade more

/* - - - - - - - - - - - - - - [CLAW] - - - - - - - - - - - - - - */

constexpr int CLAW_MV = 12000; // voltage while in or out is held (mV)
constexpr int CLAW_IDLE_MV = 3000; // voltage pulling in during driver control while neither button is held (mV)
constexpr int CLAW_LOOP_MS = 10; // control loop period (ms)
constexpr int CLAW_CURRENT_LIMIT_MA = 1500; // current limit on the claw motor (mA) while not spinning out, 2500 is the motor's max, lower gives the drive and cascade more
constexpr int CLAW_OUT_CURRENT_LIMIT_MA = 2500; // current limit on the claw motor while spinning out (mA), driver control and auton

/* - - - - - - - - - - - - - - [GENERAL] - - - - - - - - - - - - - - */

constexpr int MAX_VOLTAGE = 127;
constexpr int HIGH_VOLTAGE = 100;
constexpr int MID_VOLTAGE = 60;
constexpr int LOW_VOLTAGE = 40;
constexpr int STOP = 0;
constexpr double MM_TO_IN = 1.0 / 25.4;

/* - - - - - - - - - - - - - - [PIDS] - - - - - - - - - - - - - - */

constexpr double DISTANCE_KP = 4.25;
constexpr double DISTANCE_KI = 0.0; 
constexpr double DISTANCE_KD = 0.0; 
constexpr double DISTANCE_KI_THRESHOLD = 1.0;

constexpr double HEADING_KP = 0.01; 
constexpr double HEADING_KI = 0.0;
constexpr double HEADING_KD = 0.0;  
constexpr double HEADING_KI_THRESHOLD = 0.0;

constexpr double TURN_KP = 1.2; 
constexpr double TURN_KI = 0.01; 
constexpr double TURN_KD = 0.001; 
constexpr double TURN_KI_THRESHOLD = 15.0;


/* - - - - - - - - - - - - - - [Motion Controllers] - - - - - - - - - - - - - - */
constexpr double END_TOLERANCE = 0.5;

/* - - - - - - - - - - - - - - [NANO IMU] - - - - - - - - - - - - - - */
// BNO085 on the Nano's I2C bus (jetson-nano/src/localization/imu/bno085.cpp)

constexpr int NANO_IMU_RATE_HZ = 100; // game rotation vector report rate requested from the chip (Hz)
constexpr double NANO_IMU_HISTORY_SEC = 1.0; // how far back headingIncrement() can look (s)
constexpr double NANO_IMU_HEADING_SCALE = 1.00396; // each heading change is multiplied by this, true turn / IMU turn from imu_turns (13 turns CW 1.00412, 12 turns CCW 1.00381, 15 in bot 2026-12-13)
constexpr int NANO_IMU_MAX_READ_ERRORS = 10; // consecutive read errors before recover()
constexpr int NANO_IMU_RESET_ATTEMPTS = 3; // chip resets tried in a row by recover() before giving up until the next error streak
constexpr int NANO_IMU_POLL_HZ = 400; // how often the read thread checks for a packet, sample times are good to about half of 1 / this
constexpr int NANO_IMU_REPORT_TIMEOUT_MS = 200; // no heading report for this long means the chip is stuck, so recover()
constexpr std::size_t NANO_IMU_SYNC_WINDOW = 100; // heading reports the clock sync fits over, 1 s at 100 Hz
constexpr std::size_t NANO_IMU_SYNC_MIN_SAMPLES = 10; // reports before the clock sync is used, until then each report keeps its poll-period guess, held to at most its read time
constexpr int NANO_IMU_MAX_EXTRAPOLATE_US = 15000; // minimum extrapolation window past the newest sample (us), thetaAt() scales it up for a slower rateHz or pollHz
constexpr double NANO_IMU_MIN_EXTRAPOLATE_SPAN = 0.5; // shortest span thetaAt() takes the extrapolation rate over, in report periods. closer samples would multiply a tiny step many times
constexpr unsigned NANO_IMU_ACCURACY_TRUSTED = 2; // report accuracy needed for valid data (0 unreliable, 1 low, 2 medium, 3 high)
constexpr bool NANO_IMU_SAVE_CALIBRATION = true; // save the chip's calibration to its own flash once it's trusted
constexpr int NANO_IMU_SAVE_ATTEMPTS = 3; // calibration saves tried per run before giving up
constexpr int NANO_IMU_SAVE_RETRY_S = 10; // wait between calibration save attempts (s)
constexpr int NANO_IMU_DRAIN_MAX_PACKETS = 32; // most queued packets read and dropped before a soft reset
constexpr int NANO_IMU_RESET_SETTLE_MS = 50; // wait after sending the soft reset before looking for its reset complete (ms), the first boot's reset complete answered the wait before the reset ran and the calibration setup and save then failed (2026-12-15)

/* - - - - - - - - - - - - - - [PATH FOLLOWING] - - - - - - - - - - - - - - */
constexpr double PATH_SEARCH_AHEAD = 6.0; // in, how far past the last progress the closest-point search looks
constexpr double PATH_KICK_S = 0.2; // a path's robot counts as stuck once its measured pose hasn't moved PATH_KICK_MOVE_IN or turned PATH_KICK_TURN_RAD for this long (s)
constexpr double PATH_KICK_MOVE_IN = 0.15; // least move that counts as not stuck for PATH_KICK_S (in)
constexpr double PATH_KICK_TURN_RAD = 0.02; // least turn that counts as not stuck for PATH_KICK_S (rad, about 1.1 deg)
constexpr double PATH_KICK_MV = 2600.0; // a stuck tank drive's MPC command is scaled up so its larger side gets at least this, growing by PATH_SETTLE_RAMP_MV_PER_S (mV), the 15 in bot sat at -1.1 / +2.1 V in a 2.6 in hook and breaks free at 2300-2900 (2026-12-15)
constexpr double PATH_ABORT_S = 1.5; // a path stops if its progress doesn't grow by PATH_ABORT_PROGRESS_IN for this long before the end settle (s), the 15 in bot sat 8 s below breakaway voltage in a 2.6 in hook (2026-12-14)
constexpr double PATH_ABORT_PROGRESS_IN = 0.5; // least growth in progress along the path that counts as moving for PATH_ABORT_S (in)
constexpr double PATH_SEARCH_MARGIN_IN = 1.0; // the search also looks no further than the robot moved since the last step plus this (in), the 15 in bot's search jumped 11.7 in across a hook tip in 2 steps on the sharp curves path (2026-12-14)

/* - - - - - - - - - - - - - - [NANO] - - - - - - - - - - - - - - */
// brain <-> Nano link and Nano program settings, used by both sides. the link hardware isn't confirmed yet (docs/SERIAL_PROTOCOL_INTEGRATION_STATUS.md)

constexpr bool NANO_LINK_USE_USB = true; // true: brain USB port, false: RS-485
constexpr const char* NANO_LINK_DEVICE = "/dev/ttyACM1"; // brain USB port, or the RS-485 UART
constexpr const char* NANO_LINK_BY_ID_MATCH = "V5"; // if NANO_LINK_DEVICE can't be reopened, the link opens the /dev/serial/by-id entry with this in its name that ends in -if02 (the brain's user port)
constexpr int NANO_LINK_REOPEN_MS = 200; // wait between tries to reopen the link port after the brain went away (ms)
constexpr int NANO_LINK_BAUD = 921600; // RS-485 baud, ignored over USB
constexpr int NANO_DE_GPIO = -1; // sysfs GPIO for the RS-485 DE and /RE pins, -1 = none
constexpr const char* NANO_PATH_FILE = "path.jerryio.txt"; // JerryIO path file, relative to where the program runs
constexpr int NANO_START_RETRY_MS = 1000; // wait between tries when the link or IMU won't start (ms)
constexpr int NANO_IMU_START_TRIES = 5; // tries to start the IMU (on its own thread, the EKF and autons don't wait) before running without it, odom_ekf_ then uses the wheels only
constexpr int BRAIN_LINK_PORT = 0; // brain smart port of the RS-485 link, ignored over USB. not confirmed yet
constexpr int BRAIN_ROTATION_DATA_RATE_MS = 5; // tracking wheel rotation sensors refresh this often, under the link's 10 ms so every state has a new reading (ms)

// Nano status on the brain's screen (STATUS packet, v5-brain/src/link/nanoStatusScreen.cpp)
constexpr int NANO_STATUS_PERIOD_MS = 250; // the Nano sends a status right after a command at most this often (ms)
constexpr int NANO_STATUS_TIMEOUT_MS = 1000; // if nothing comes from the Nano for this long the brain shows the link lost and the IMU and EKF unknown (ms)
constexpr int NANO_STATUS_LCD_MS = 250; // the brain redraws the status lines this often (ms)
constexpr int NANO_STATUS_LCD_LINE = 0; // brain screen line for the link and EKF status
constexpr int NANO_STATUS_IMU_LCD_LINE = 3; // brain screen line for the IMU status, the "Nano link failed to open" line, which is only drawn when the status isn't

/* - - - - - - - - - - - - - - [MPC] - - - - - - - - - - - - - - */
// used by the Nano's MPC. wheel size, track width and gear ratio come from [ROBOT DIMS]. tuning notes in docs/MPC_DOCS.md

// horizons (compile-time, the controller's matrix sizes depend on them)
constexpr std::size_t MPC_PREDICTION_HORIZON = 15; // F, steps
constexpr std::size_t MPC_CONTROL_HORIZON = 15; // V, steps
constexpr double MPC_SAMPLE_PERIOD = 0.02; // control step (s)
constexpr double MPC_COMMAND_DELAY = 0.10; // s from solving to the motors responding, motor_step fits about 50-60 ms plus the brain's speed reading lagging the IMEs, sim of the sharp curves run matched at about 90, smooth S with slip tracked best in sim at 0.10 (15 in bot 2026-12-14, retune after #314)
constexpr double MPC_OMEGA_OBSERVER_GAIN = 0.25; // share of each wheel speed reading the MPC's estimate takes, the rest is the motor model's step from the voltages sent, 1 uses the readings as they are. the gentle S tracked the same at 0.25 and 1 (15 in bot 2026-12-14)

// motor model at the wheel: omega_dot = -a*omega + b*V
// a doesn't depend on the gear ratio, b scales with it (identifyMotorModel fits b on motor speed * gear ratio)
// fit on the 450 rpm diff / H drive bot
// motor_step fits A and B with its own dead time, which is the motor's and not MPC_COMMAND_DELAY (15 in bot 2026-12-14, 2-8 V)
// the fits below searched dead times only up to 50 ms and the friction fit ended at 48 ms, refit with EKF_CALIB_MOTOR_DEAD_MAX_SEC
// dead 10 ms: A 6.3, B 23.5 / 30 ms: A 7.1, B 26.3 / 50 ms: A 8.1, B 29.7 / 70 ms: A 9.5, B 34.5 (without friction)
// with friction the 2-8 V steps fit 0.70 V on both runs, A 6.8 B 29.1 at 48 ms dead and A 4.8 B 21.4 at 16 ms, rms 1.13-1.21 rad/s against 1.64-1.70 without
constexpr double MPC_MOTOR_A = 6.8; // motor time-constant (1/s), 147 ms, the 48 ms dead time fit with MPC_MOTOR_FRICTION_V
constexpr double MPC_MOTOR_FRICTION_V = 0.7; // voltage the drive's friction cancels while the wheels turn (V), the MPC adds it in the direction each group's ref speed turns, the 15 in bot needs 2.3-2.9 V to start from rest (2026-12-15). motor_step fits it as voltage taken off the command, the MPC uses this * tanh(group speed / MPC_MOTOR_FRICTION_SMOOTH_RAD_S), which also slows the wheels while they coast at 0 V
constexpr double MPC_MOTOR_FRICTION_SMOOTH_RAD_S = 1.0; // the MPC's friction voltage follows tanh(group speed / this) so it doesn't jump at 0 (rad/s)
constexpr double MPC_MOTOR_B = 29.1; // motor gain constant (rad/s^2 per V), 4.3 rad/s per V steady above the friction, fit at a 1500 mA current limit where 12 V only reached about 30 rad/s on the ground, DRIVE_CURRENT_LIMIT_MA is 2500 now

// reference generation
constexpr double MPC_A_MAX = 80.0; // max accel/decel of the reference (in/s^2)
constexpr double MPC_REF_WHEEL_FRAC = 0.76; // the reference plans each group up to this fraction of MPC_REF_WHEEL_TOP_RAD_S, the rest is left for steering
constexpr double MPC_REF_WHEEL_TOP_RAD_S = 41.0; // top speed a drive group reaches on the ground at 12 V (rad/s), the motor model fits up to about 8.5 V then flattens to 40-43, the model's 51 made the reference plan 39 and the outer group sat at 11.3 V and 30 rad/s on a curve exit (15 in bot 2026-12-15)
constexpr double MPC_REF_MAX_LAG_IN = 1.5; // robot more than this far behind the reference: move the trajectory clock back so the plan is only this far ahead (in), at 1.0 the 15 in bot froze 3 in off a reverse 2.6 in hook with heading and position pulling against each other, sim at 2.0 made reverse ends worse (2026-12-15)
constexpr double MPC_REF_REPLAN_DV = 15.0; // planned speed this far above the measured speed: replan from the robot's speed (in/s)
// the 15 in bot slides about 5x as far in forward left turns as in forward right turns whichever curve comes first, backward the two sides are closer and right turns slid more at higher turn rates (2026-12-15)
constexpr double MPC_SLIP_FORWARD_LEFT = 0.10; // tank drive sideways slide the MPC predicts driving forward in a left turn (s): outward speed (in/s) per in/s^2 of sideways accel, omni wheels, tight S and mirror fit 0.104-0.109 (15 in bot 2026-12-15)
constexpr double MPC_SLIP_FORWARD_RIGHT = 0.04; // tank drive sideways slide the MPC predicts driving forward in a right turn (s), first curves fit 0.005-0.027 but the mirrored S's last curve fit 0.021-0.055 over 5 runs and at 0.02 it ended 0.7-1.5 in outward (15 in bot 2026-12-15)
constexpr double MPC_SLIP_REVERSE_LEFT = 0.18; // tank drive sideways slide the MPC predicts driving backward in a left turn (counterclockwise) (s), 13 tight S runs fit 0.190 +- 0.019, the last 4 0.176 (15 in bot 2026-12-15)
constexpr double MPC_SLIP_RATE_FORWARD_LEFT = 0.0; // tank drive slip the MPC adds per rad/s of turn rate driving forward in a left turn (s per rad/s), each MPC_SLIP_* plus this * |turn rate| is the slip, at 0.065 with no constant part it predicted half the slide at the slow end of the tight S's last curve and ended 1.1-1.7 in outward (15 in bot 2026-12-15)
constexpr double MPC_SLIP_RATE_FORWARD_RIGHT = 0.0; // like MPC_SLIP_RATE_FORWARD_LEFT in a right turn (s per rad/s)
constexpr double MPC_SLIP_RATE_REVERSE_LEFT = 0.0; // like MPC_SLIP_RATE_FORWARD_LEFT driving backward in a left turn (s per rad/s), slip growing with turn rate didn't fit backward better than MPC_SLIP_REVERSE_LEFT alone (2026-12-15)
constexpr double MPC_SLIP_RATE_REVERSE_RIGHT = 0.0; // like MPC_SLIP_RATE_REVERSE_LEFT in a right turn (s per rad/s)
constexpr double MPC_SLIDE_LAG_FORWARD_S = 0.0; // time constant the MPC's predicted slide follows the slip term with driving forward (s), 17 tight S runs fit 0.08-0.13 but at 0.07 the 15 in bot turned 4-6 deg past the path heading in the last curve and ended 0.9-1.5 in outward (2026-12-15)
constexpr double MPC_SLIDE_LAG_REVERSE_S = 0.05; // time constant the MPC's predicted slide follows the slip term with driving backward (s), fits 0.07-0.10 and cut the reverse slide's rms 26-35 percent against no lag, at 0.08 sim ended 1.1 in off if the robot's lag was half (15 in bot 2026-12-15)
constexpr double MPC_SLIP_REVERSE_RIGHT = 0.14; // tank drive sideways slide the MPC predicts driving backward in a right turn (clockwise) (s), 13 tight S runs fit 0.098 +- 0.036 but 0.138 and 0.203 at 2.2-2.5 rad/s, the last 4 0.139 (15 in bot 2026-12-15)
constexpr double MPC_A_LAT_MAX = 34.0; // max sideways accel in corners (in/s^2), every drive and heading mode: caps corner speed at sqrt(a_lat / curvature). at 80 the 15 in bot slid about 4 in wide on a 20 in radius at 39 in/s (2026-12-14), at 40 it pulled 47-64 in/s^2 while tracking and lost grip above about 50 on a 15 in radius, 34 costs about 0.1 s per path in sim (2026-12-15)

// cost weights
constexpr double MPC_P_X = 150.0; // output weight for x, field frame so keep it equal to MPC_P_Y
constexpr double MPC_P_Y = 150.0; // output weight for y
constexpr double MPC_P_THETA = 2500.0; // output weight for theta, 10 deg off costs about as much as 0.7 in off
constexpr double MPC_Q_U = 5.0; // input change penalty
constexpr double MPC_Q_ZERO_MULT = 2.0; // multiplier for the first input change penalty
constexpr double MPC_Q_FINAL_MULT = 1.0; // multiplier for the last input change penalty
constexpr double MPC_P_FINAL_MULT = 20.0; // multiplier for the last output weight
constexpr double MPC_END_THETA_MULT = 5.0; // heading weight multiplier for stages whose ref stopped at the path end, 20 made the commands chatter 4x in sim
constexpr double MPC_END_CROSS_MULT = 0.5; // multiplier for the position weight across the end heading for stages whose ref stopped at the path end, at 0.2 the 15 in bot straightened in the last 3 in and ended 0.5-1.3 in to the side (2026-12-14), at 1.0 reverse ends hooked 5-17 deg off the end heading for 0-0.35 in less side error (2026-12-15)

// limits
constexpr double MPC_V_MAX = 12.0; // max drive voltage (V)
constexpr double MPC_DELTA_U_MAX = 2.0; // max voltage increase per step (V)
constexpr double MPC_DELTA_U_MIN = -2.0; // max voltage decrease per step (V)
constexpr double MPC_X_FIELD_MAX = 200.0; // max |x| from field center (in), past the 72in field edge so the bound stays inactive
constexpr double MPC_Y_FIELD_MAX = 200.0; // max |y| from field center (in), past the 72in field edge so the bound stays inactive
constexpr double MPC_OMEGA_WHEEL_MAX = 45.0; // max wheel speed (rad/s), hard constraint, above the 42 measured at 12 V and under the 47.1 free speed of a 450 rpm wheel

/* - - - - - - - - - - - - - - [AUTON] - - - - - - - - - - - - - - */
// turns in place (PathFollower::setTurn) and straights (PathFollower::setStraight) on the Nano
constexpr double AUTON_TURN_OMEGA_MAX = 7.5; // fastest turn rate of the turn profile (rad/s)
constexpr double AUTON_TURN_ALPHA_MAX = 14.0; // turn accel and decel of the profile (rad/s^2)
constexpr double AUTON_TURN_FRICTION_V = 1.4; // friction voltage for turning in place (V), higher than MPC_MOTOR_FRICTION_V because all wheels scrub laterally
constexpr double AUTON_TURN_TOLERANCE_RAD = 0.0175; // heading within this of the target counts as there (rad, about 1.0 deg)
constexpr double AUTON_TURN_SETTLE_RAD_S = 0.2; // turn rate under this counts as stopped (rad/s)
constexpr double AUTON_TURN_TIMEOUT_S = 1.0; // a turn ends this long after its profile does even if it isn't there (s)
constexpr double AUTON_TURN_SETTLE_HANDOVER_S = 0.25; // a tank drive turn that isn't there this long after its profile ends hands over to the path settle (s)
constexpr double AUTON_TURN_PUSH_MAX_RAD = 0.5; // a tank drive turn gets at least PATH_SETTLE_MIN_MV per side while its heading error is under this (rad, about 29 deg)
constexpr double AUTON_TURN_COAST_LEAD_S = 0.065; // that least voltage stops once the turn rate reaches the target within this (s)
constexpr double PATH_SETTLE_TOLERANCE_RAD = 0.014; // a path ends once its measured heading is within this of the end heading (rad, about 0.8 deg), until then the MPC turns in place to it
constexpr double PATH_SETTLE_FLIP_TOLERANCE_RAD = 0.0175; // if the settle's turning direction flipped once a stop within this of the end heading also ends the path (rad, about 1.0 deg), the 15 in bot rocked 1-2.4 deg each way for 1.2 s at PATH_SETTLE_TOLERANCE_RAD (2026-12-15)
constexpr double PATH_SETTLE_STALL_IN = 1.5; // the settle also starts if the robot stopped within this of the path end (in), the 15 in bot sat 0.3 s at 1 in short with too little voltage to move (2026-12-14)
constexpr double PATH_SETTLE_STALL_S = 0.3; // the robot counts as stopped for PATH_SETTLE_STALL_IN once its distance to the end hasn't dropped for this long (s), wheel speed noise kept a 0.5 rad/s check from seeing a 1.7 s stall (2026-12-14)
constexpr double PATH_SETTLE_STALL_PROGRESS_IN = 0.25; // least drop in the distance to the end that counts as still moving (in), the path samples are 0.25 in apart
constexpr double PATH_SETTLE_RATE_RAD_S = 0.1; // a path ends only once its measured turn rate is under this (rad/s)
constexpr double PATH_SETTLE_MIN_MV = 1850.0; // least voltage each tank drive side gets in the turning direction when a settle starts or flips direction (mV), the 15 in bot stalled 9 deg off at 800 and 5-8 deg off at 1500, starts turning in place at 1860-1980 and turned at 3000 (2026-12-15)
constexpr double PATH_SETTLE_RAMP_MV_PER_S = 6000.0; // how fast the settle's least voltage grows while the heading isn't there (mV/s), from PATH_SETTLE_MIN_MV it reaches 3000 after about 0.19 s and 3350 after 0.25 s
constexpr double PATH_SETTLE_LEAD_S = 0.12; // the settle stops pushing once the turn rate reaches the end heading within this (s), at 0.1 it rocked 1.5 deg each way for 0.8 s (2026-12-14), with the friction model it coasts 0.6-1.1 deg from 20 deg/s and at 0.2 stopped 1 deg short and needed a second push (2026-12-15)
constexpr double PATH_SETTLE_LEAD_SLOW_S = 0.1; // the settle's turn lead when it turns slower than PATH_SETTLE_LEAD_SLOW_RAD_S (s), the 15 in bot coasted 0.4-1.0 deg from 10-17 deg/s and stopped 1 deg short at 0.2 (2026-12-14)
constexpr double PATH_SETTLE_PULSE_RAD = 0.052; // under this heading error the settle stops its push once the turn rate passes PATH_SETTLE_PULSE_RATE_RAD_S (rad, about 3 deg), the 15 in bot's least push reached 31-42 deg/s and coasted 1.7-2.6 deg past a 1.2 deg error 6 times in 1.1 s (2026-12-15)
constexpr double PATH_SETTLE_PULSE_RATE_RAD_S = 0.15; // turn rate toward the end heading that ends a push under PATH_SETTLE_PULSE_RAD (rad/s, about 9 deg/s)
constexpr double PATH_SETTLE_PULSE_S = 0.06; // longest push under PATH_SETTLE_PULSE_RAD (s), 3 steps, the 15 in bot only started turning at the third step and pushes cut by PATH_SETTLE_PULSE_RATE_RAD_S still coasted 2.3-3 deg (2026-12-15)
constexpr double PATH_SETTLE_PULSE_WAIT_S = 0.12; // least coast after a pulse before the next push (s), about the command delay so the pulse acts first
constexpr double PATH_SETTLE_LEAD_SLOW_RAD_S = 0.15; // turn rate under this uses PATH_SETTLE_LEAD_SLOW_S (rad/s, about 9 deg/s), at 0.35 the 15 in bot broke free at 2.2-2.4 V and coasted 1-2.4 deg past the end heading (2026-12-15)
constexpr double PATH_SETTLE_TIMEOUT_S = 1.2; // a path ends this long after reaching its end even if the robot isn't on the end point and heading (s), long enough to drive the last inch, turn about 25 deg in place and settle under 1 deg
constexpr double PATH_SETTLE_ALONG_TOLERANCE_IN = 0.3; // the settle drives forward or back until the robot is within this of the end point along the end heading (in), the 15 in bot stopped 0.8-1.2 in short without it, rocked 0.6-0.9 in each way at 0.25 before the slide lead (2026-12-14) and stopped 0.1-0.4 in short at 0.5 (2026-12-15)
constexpr double PATH_SETTLE_ALONG_FORWARD_MV = 2600.0; // least voltage both tank drive sides get forward when the along push starts (mV), the 15 in bot breaks free at 2850-3200 forward (2026-12-14)
constexpr double PATH_SETTLE_ALONG_REVERSE_MV = 2000.0; // least voltage both tank drive sides get back when the along push starts (mV), the 15 in bot breaks free at 2250-2350 back (2026-12-14)
constexpr double PATH_SETTLE_ALONG_ROLL_IN_S = 4.0; // the settle starts once the robot closes on the end slower than this within PATH_SETTLE_STALL_IN, and a robot coasting in slower than this gets the least along push so it doesn't stop short (in/s), the 15 in bot slows about 70 in/s^2 at low voltage, responds about 50 ms late and stopped 1 in short 0.15-0.2 s before the stall rule fired (2026-12-14)
constexpr double PATH_SETTLE_ALONG_OVERSHOOT_IN = 0.75; // a robot stopped within this past the end point in the direction of the last along push counts as on it (in), the 15 in bot slid 0.53-0.8 in after a push (2026-12-14)
constexpr double PATH_SETTLE_ALONG_SLIDE_IN = 0.3; // the along push also stops this much early once the robot moves (in), the 15 in bot slid 0.43-0.6 in after a push stopped (2026-12-14)
constexpr double PATH_SETTLE_ALONG_STOPPED_IN_S = 1.0; // speed along the end heading under this counts as stopped on the end point (in/s)
constexpr double AUTON_STRAIGHT_SPACING_IN = 0.25; // sample spacing of the path a straight builds (in)
constexpr int AUTON_TRACK_WIDTH_SETTLE_MS = 250; // step::measureTrackWidth() holds still this long before and after each turn (ms)

// mechanism moves the Nano sends over the link
constexpr double AUTON_CASCADE_TOLERANCE_DEG = 20.0; // cascade within this of its target counts as there (motor deg)
constexpr int AUTON_CASCADE_TIMEOUT_MS = 2500; // longest a step waits for the cascade (ms)
constexpr int AUTON_TOGGLE_TIMEOUT_MS = 1500; // longest a step waits for a toggle turn (ms)

/* - - - - - - - - - - - - - - [MPC X DRIVE] - - - - - - - - - - - - - - */
// used by the Nano's MPC when it runs kinematics::XDrive. group order FL, FR, BL, BR (see mpc/drivetrain.hpp)
// PLACEHOLDERS until the X drive is built: measure the geometry, identify a and b per wheel
// the motor model is the diff drive's, geared from its ratio to XDRIVE_GEAR_RATIO
constexpr double XDRIVE_WHEEL_DIAMETER_INCHES = 3.25; // omni wheel diameter (in)
constexpr double XDRIVE_GEAR_RATIO = 450.0/600.0; // 450 rpm wheel / 600 rpm cartridge
constexpr double XDRIVE_RHO = 7.0; // robot center to each wheel's contact point (in)
constexpr double XDRIVE_MOTOR_A = MPC_MOTOR_A; // motor time-constant per wheel (1/s)
constexpr double XDRIVE_MOTOR_B = MPC_MOTOR_B * XDRIVE_GEAR_RATIO / DRIVE_GEAR_RATIO; // motor gain constant per wheel (rad/s^2 per V)

/* - - - - - - - - - - - - - - [MPC H DRIVE] - - - - - - - - - - - - - - */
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

enum class DriveType {
    SPLIT_ARCADE,
    TANK
};

/* - - - - - - - - - - - - - - [ODOM EKF] - - - - - - - - - - - - - - */
// starting values from the EKF design doc, tune with robot logs (jetson-nano/src/localization/ekf/odomEkf.cpp)

// process noise, how fast the velocities can change between cycles
constexpr double ODOM_EKF_ACCEL_SIGMA = 600.0; // linear acceleration std dev (in/s^2)
constexpr double ODOM_EKF_ANG_ACCEL_SIGMA = 200.0; // angular acceleration std dev (rad/s^2)
constexpr double ODOM_EKF_OMEGA_DECAY_SEC = 0.1; // time constant omega decays toward 0 with when no accepted row depended on it the cycle before (s)
constexpr double ODOM_EKF_MAX_DT = 0.1; // longer gap between cycles or since last step is a link stall (s), velocity uncertainty is reopened

// measurement noise per row, sigma = SIGMA_PER_IN * |ds| + FLOOR (+ IME turn term)
constexpr double ODOM_EKF_TRACKING_SIGMA_PER_IN = 0.026; // tracking wheel error per inch of travel, rms of 3 tracking_repeat fits 0.0045, 0.0289, 0.0337 with the split forward and back diameters (15 in bot 2026-12-14)
constexpr double ODOM_EKF_TRACKING_SIGMA_FLOOR = 0.001; // tracking wheel error when still (in), rms of 3 tracking_repeat fits 0.00072, 0.00094, 0.00132 (15 in bot 2026-12-14)
constexpr double ODOM_EKF_IME_SIGMA_PER_IN = 0.077; // drive IME error per inch of travel, drive wheels slip, ime_slip fit (15 in bot 2026-12-14)
constexpr double ODOM_EKF_IME_SIGMA_PER_OMEGA = 0.001; // extra IME error per rad/s of turn rate (in), wheel scrub in turns, ime_slip fit 0 kept small (15 in bot 2026-12-14)
constexpr double ODOM_EKF_IME_SIGMA_FLOOR = 0.0031; // drive IME error when still (in), ime_slip fit (15 in bot 2026-12-14)
constexpr double ODOM_EKF_IME_SIGMA_PER_ACCEL = 7.2e-5; // extra IME error per in/s^2 of forward acceleration (in), ime_slip fit (15 in bot 2026-12-14)
constexpr double ODOM_EKF_IMU_NOISE_DENSITY = 2.62901e-5; // IMU increment noise (rad/sqrt(s)), heading sigma = this * sqrt(dt), imu_still 718 s still (15 in bot 2026-12-14)
constexpr double ODOM_EKF_IMU_BIAS_SIGMA = 4.23439e-6; // IMU heading drift (rad/s), heading sigma += this * dt, imu_still Allan deviation bottom at 41 s (15 in bot 2026-12-14)

// per-row outlier gate on nu^2 / S, chi-squared 1 DOF at 99%
constexpr double ODOM_EKF_ROW_GATE = 6.63;

/* - - - - - - - - - - - - - - [ODOM INPUTS] - - - - - - - - - - - - - - */
// link sample -> OdomInputs (jetson-nano/src/localization/ekf/odomInputs.cpp)

// slots in the link config, TODO: confirm against the config the Nano sends the brain
constexpr int ODOM_LEFT_GROUP = 0; // left drive motor group
constexpr int ODOM_RIGHT_GROUP = 1; // right drive motor group
constexpr int ODOM_PAR_WHEEL = 0; // parallel tracking wheel rotation sensor
constexpr int ODOM_PERP_WHEEL = 1; // perpendicular tracking wheel rotation sensor

// sanity limits, faster than this can't be real motion
constexpr double ODOM_INPUT_MAX_SPEED = 200.0; // in/s, 2 in per 10 ms
constexpr double ODOM_INPUT_MAX_OMEGA = 20.0; // rad/s
constexpr double ODOM_INPUT_STALL_DT = 0.8 * NANO_IMU_HISTORY_SEC; // s, longest gap the adapter bridges


/* - - - - - - - - - - - - - - [FULL EKF] - - - - - - - - - - - - - - */
// starting guesses, tune with robot logs (jetson-nano/src/localization/ekf/fullEkf.cpp)

// extra process noise per predict, for what odometry can't see (collisions, being pushed)
constexpr double FULL_EKF_Q_EXTRA_XY_SIGMA = 0.01; // per-cycle position std dev (in)
constexpr double FULL_EKF_Q_EXTRA_THETA_SIGMA = 0.0005; // per-cycle heading std dev (rad)

// update gate on d^2 = nu^T S^-1 nu, chi-squared 3 DOF at 99%
constexpr double FULL_EKF_GATE = 11.34;

// floor on the KISS-ICP measurement covariance
constexpr double FULL_EKF_ICP_MIN_XY_SIGMA = 0.25; // position std dev (in)
constexpr double FULL_EKF_ICP_MIN_THETA_SIGMA = 0.005; // heading std dev (rad), about 0.3 deg

// recovery: after this many consecutive gate rejections, P is raised to the recovery covariance
constexpr int FULL_EKF_RECOVERY_REJECTS = 5; // about 0.5 s of ICP
constexpr double FULL_EKF_RECOVERY_XY_SIGMA = 12.0; // recovery position std dev (in)
constexpr double FULL_EKF_RECOVERY_THETA_SIGMA = 0.26; // recovery heading std dev (rad)

// history for late measurements, about 1 s at 10 ms cycles
constexpr int FULL_EKF_HISTORY_SIZE = 100;

// most measurements waiting for a predict() that reaches their stamp, the longest waiting is dropped past this.
// normally 0 or 1 wait, this only fills if predict() stops (link down) while measurements keep arriving
constexpr int FULL_EKF_PENDING_MAX = 50; // about 5 s of ICP at 10 Hz

// start pose covariance for setPose() at a known start position
constexpr double FULL_EKF_INIT_XY_SIGMA = 1.0; // start position std dev (in)
constexpr double FULL_EKF_INIT_THETA_SIGMA = 0.035; // start heading std dev (rad), about 2 deg

/* - - - - - - - - - - - - - - [EKF LOOP] - - - - - - - - - - - - - - */
// runs both EKFs on the Nano and feeds main_ekf_ to the MPC (jetson-nano/src/localization/ekf/ekfLoop.cpp)

constexpr int EKF_SAMPLE_WAIT_MS = 20; // the EKF thread steps once per link sample, and wakes at least this often to check for stop() (ms)
constexpr std::size_t EKF_SAMPLE_QUEUE_MAX = 50; // link samples waiting for the EKF thread, the oldest is dropped past this (0.5 s at 100 Hz)
constexpr int64_t EKF_POSE_MAX_AGE_US = 30000; // normal pose age: link latency + up to one 10 ms state period since the last step (us). the MPC moves the pose forward over its age
constexpr int64_t EKF_POSE_AGE_WARN_US = 1000000; // at most one pose-age warning per this long (us)
constexpr int64_t EKF_STALE_US = 100000; // no sample, or no main_ekf_ update, for this long means unhealthy, so the MPC stops (us)
constexpr int EKF_PREDICT_ONLY_MAX_CYCLES = 10; // odom_ekf_ cycles in a row with no measurement applied before main_ekf_'s pose is unhealthy, so the MPC stops (100 ms at 100 Hz)

/* - - - - - - - - - - - - - - [EKF LOG] - - - - - - - - - - - - - - */
// Phase E logging, replay and consistency checks (jetson-nano/src/localization/ekf/log/, common-utils/ekf/ekfReplay.cpp)

constexpr const char* EKF_LOG_ROOT = "logs/ekf"; // each run gets its own folder under this, relative to the working directory
constexpr double EKF_CALIB_LEG_GAP_SEC = 0.1; // ekf_calib ends a tracking_repeat leg after the wheel is still this long (s)
constexpr double EKF_CALIB_MOTOR_SKIP_SEC = 0.1; // ekf_calib's motor_step fit leaves out this much of each leg's start, the drive's slack makes the wheels jump there (s)
constexpr double EKF_CALIB_MOTOR_FRICTION_MAX_V = 1.5; // largest friction voltage ekf_calib's motor_step fit tries (V)
constexpr double EKF_CALIB_MOTOR_DEAD_MAX_SEC = 0.16; // longest dead time ekf_calib's motor_step fit tries, in 4 ms steps (s)
constexpr double EKF_CALIB_MOTOR_GLITCH_RAD_S = 3.0; // ekf_calib's motor_step fit drops a wheel speed this far from the median of its 5 neighbours (rad/s)
constexpr double EKF_CALIB_MOTOR_MIN_LEG_SEC = 0.3; // ekf_calib's motor_step fit skips voltage legs shorter than this (s)
constexpr int EKF_CALIB_SEARCH_RUNS = 10; // ekf_calib without a folder searches this many of the newest runs for one with the routine armed
constexpr int EKF_CALIB_SLIP_RUNS = 4; // ekf_calib's slip fit without folders uses this many of the newest runs with turns at speed
constexpr double EKF_CALIB_SLIP_MIN_SPEED = 8.0; // ekf_calib's slip fit leaves out rows slower than this (in/s)
constexpr double EKF_CALIB_SLIP_MIN_TURN = 0.3; // ekf_calib's slip fit counts a row as turning if its turn rate is over this, a run needs EKF_CALIB_SLIP_MIN_ROWS of them (rad/s)
constexpr int EKF_CALIB_SLIP_MIN_ROWS = 100; // ekf_calib's slip fit skips a run with fewer turning rows at speed than this
constexpr double EKF_CALIB_SLIP_MAX_LAG_S = 0.25; // largest slide lag ekf_calib's slip fit tries, in 0.01 s steps (s)
constexpr double EKF_CALIB_SLIP_GAP_SEC = 0.1; // ekf_calib's slip fit splits main.csv at a time gap this long (s)
constexpr double EKF_CALIB_SLIP_RESET_IN = 5.0; // ekf_calib's slip fit splits main.csv at a pose jump this far (in)
constexpr int EKF_CALIB_SLIP_DERIV_HALF = 3; // ekf_calib's slip fit takes speeds from a line fit over this many rows each side
constexpr std::size_t EKF_LOG_QUEUE_MAX = 8192; // lines waiting for the writer thread, more are dropped and counted
constexpr uint64_t EKF_LOG_MAX_BYTES = 300ull * 1024 * 1024; // one run folder stops growing past this, about 25 min of enabled logging
constexpr int EKF_LOG_FLUSH_MS = 200; // writer thread flushes the files at least this often (ms)
constexpr int EKF_POSE_DOF = 3; // degrees of freedom of a pose measurement and of main_ekf_'s state (x, y, theta)
constexpr double EKF_CONSISTENCY_CONFIDENCE = 0.95; // two-sided confidence for the NIS and NEES mean bounds

/* - - - - - - - - - - - - - - [TUNING] - - - - - - - - - - - - - - */
// on-robot EKF tuning routines, armed on the brain's screen (v5-brain/src/tuning/) and run by the Nano in the
// next auton (jetson-nano/src/tuning/, fits in common-utils/ekf/ekfCalib.cpp). starting values unless noted

constexpr bool TUNING_MENU_ENABLED = true; // false hides the brain's tuning menu, auton then always runs the paths
constexpr int TUNING_LCD_LINE = 6; // brain screen line the menu is drawn on, the button hints go on the next one, below CASCADE_LCD_LINE and TOGGLE_LCD_LINE
constexpr double TUNING_IMU_WAIT_SEC = 15.0; // how long a routine waits for the IMU to start before it doesn't run, the IMU starts on its own thread (s)
constexpr double TUNING_IMU_STILL_SEC = 600.0; // how long the IMU still test holds the robot still (s)
constexpr int TUNING_DRIVE_MV = 6000; // drive voltage for the straight and spin routines (mV)
constexpr double TUNING_DRIVE_SEC = 1.5; // how long each straight leg drives (s)
constexpr int TUNING_REPEATS = 5; // legs per routine, the spin routine uses TUNING_SPIN_TURNS
constexpr double TUNING_SETTLE_SEC = 1.0; // still time between legs, so each leg starts from rest (s)
constexpr int TUNING_SLIP_MV[] = {3000, 6000, 9000}; // step voltages for the IME slip fit (mV), 12000 tips the robot when it brakes
constexpr double TUNING_SLIP_STEP_SEC = 1.0; // longest each slip step drives out, the return gets twice this (s)
constexpr double TUNING_SLIP_MAX_IN = 30.0; // slip steps stop driving out once the parallel wheel moves this far, then drive back to where they started (in)
constexpr double TUNING_SLIP_STOP_SEC = 0.5; // slip steps ramp their voltage down to 0 over this long before they brake, so the robot doesn't tip (s)
constexpr int TUNING_MOTOR_STEP_MV[] = {2000, 4000, 6000, 8000}; // straight step voltages for the motor model fit (mV), 10000 and 12000 tipped the 15 in bot braking on the return
constexpr double TUNING_MOTOR_STEP_SEC = 1.5; // longest each motor step drives out, long enough for the speed to level off, the return gets twice this (s)
constexpr double TUNING_MOTOR_STEP_MAX_IN = 40.0; // motor steps stop driving out once the parallel wheel moves this far, then drive back to where they started (in)
constexpr double TUNING_MOTOR_STEP_STOP_SEC = 0.8; // motor steps ramp their voltage down to 0 over this long before they brake, longer than ime_slip's (s)
constexpr double TUNING_FACE_KP = 100.0; // turning in place back to a heading uses this per degree off (mV/deg)
constexpr int TUNING_FACE_MIN_MV = 1500; // smallest voltage turning in place uses, enough to get the robot turning (mV)
constexpr int TUNING_FACE_MAX_MV = 4000; // largest voltage turning in place uses (mV)
constexpr double TUNING_FACE_TOL_DEG = 1.0; // turning in place stops this close to the heading (deg)
constexpr double TUNING_FACE_TIMEOUT_SEC = 3.0; // turning in place gives up after this long (s)
constexpr int TUNING_LATENCY_STEPS = 20; // voltage steps the latency probe sends
constexpr int TUNING_LATENCY_MV = 4000; // latency probe step voltage (mV)
constexpr int TUNING_SPIN_TURNS = 4; // full turns the spin routine makes each way
constexpr int TUNING_SPIN_MV = 4000; // spin voltage until TUNING_SPIN_SLOW_DEG before the target (mV)
constexpr double TUNING_SPIN_SLOW_DEG = 45.0; // the spin drops to TUNING_SPIN_SLOW_MV this far before its target (deg)
constexpr double TUNING_SPIN_STOP_LEAD_DEG = 7.0; // the spin brakes this far before its target, how far it slides after braking at TUNING_SPIN_SLOW_MV (6.4 CW, 8.5 CCW on the 15 in bot 2026-12-14) (deg)
constexpr int TUNING_SPIN_SLOW_MV = 2500; // spin voltage close to the target, so it stops near it (mV)
constexpr double TUNING_SPIN_HOLD_SEC = 15.0; // brake time after each spin, long enough to check the robot against the tile seam (s)
constexpr double TUNING_SPIN_TIMEOUT_SEC = 30.0; // the spin stops early if one way takes longer than this (s)
constexpr double TUNING_IMU_READ_LAG_SEC = 0.05; // the spin and imu_turns read the IMU this far in the past, past NANO_IMU_MAX_EXTRAPOLATE_US so late reports are in (s)
constexpr double IMU_TURNS_PRINT_PERIOD_SEC = 0.1; // how often imu_turns prints its running total (s)
constexpr int IMU_TURNS_START_TRIES = 3; // tries imu_turns makes to start the BNO085 before giving up
constexpr double TUNING_SPIN_RATE_ALPHA = 0.3; // smoothing of the spin's turn rate, the share of each new IMU rate taken in, used to predict the heading over TUNING_IMU_READ_LAG_SEC (0 to 1)
constexpr double TUNING_SPIN_IMU_GAP_SEC = 0.9; // the spin brakes while the IMU has no heading and stops early after this long, under NANO_IMU_HISTORY_SEC (s)
constexpr double TUNING_TRACKING_SLOW_IN = 12.0; // tracking_repeat's back leg drops to TUNING_TRACKING_SLOW_MV this far before the start reading (in)
constexpr double TUNING_BACK_STOP_LEAD_IN = 2.3; // back legs brake this far before the start reading, the robot slides the rest (in)
constexpr double TUNING_STRAIGHT_RAMP_SEC = 0.3; // straight legs ramp their voltage up from 0 over this long so both sides start together (s)
constexpr double TUNING_TRACKING_STOP_SEC = 0.6; // tracking_repeat's forward leg ramps its voltage down to 0 over this before braking, a hard brake tipped the 15 in bot at 2500 mA (s)
constexpr int TUNING_TRACKING_SLOW_MV = 2500; // tracking_repeat's back leg voltage close to the start reading (mV)
constexpr double TUNING_STRAIGHT_KP = 150.0; // straight legs steer by this per degree off their start heading, by the IMU (mV/deg)
constexpr int TUNING_STRAIGHT_MAX_MV = 1500; // largest steering voltage a straight leg adds to one side and takes from the other (mV)
constexpr double TUNING_BACK_BRAKE_SEC = 0.3; // tracking_repeat and latency brake this long once a back leg is TUNING_BACK_STOP_LEAD_IN from its start reading (s)
constexpr double TUNING_TRACKING_TIMEOUT_SEC = 10.0; // tracking_repeat stops early if a back leg takes longer than this (s)
constexpr double TUNING_TRACKING_MIN_OUT_IN = 1.0; // tracking_repeat stops if a forward leg moves the parallel wheel forward by this or less (in)
constexpr double TUNING_LATENCY_TIMEOUT_SEC = 0.5; // a latency step that hasn't moved the wheels by then is skipped (s)
constexpr double TUNING_LATENCY_MOVE_RAD = 0.002; // drive IME change on either side that counts as moving (rad of output shaft)
constexpr double TUNING_LATENCY_DRIVE_SEC = 0.2; // how long a latency step keeps driving once it moved (s)
constexpr double TUNING_LATENCY_BRAKE_SEC = 0.3; // how long a latency step brakes before driving back to its start reading (s)
constexpr double TUNING_LATENCY_MIN_OUT_IN = 0.25; // latency stops if a step moves the parallel wheel forward by this or less (in)
constexpr double TUNING_STOP_GO_SEC = 0.4; // fwd_rev_stop_go's short drives and stops each last this long (s)


/* - - - - - - - - - - - - - - [LIDAR] - - - - - - - - - - - - - - */
// starting values from the LiDAR plan's parameter table; tune with the simulator and robot logs

constexpr std::size_t LIDAR_NUM_SENSORS = 2; // LidarSensor::A and LidarSensor::B

constexpr double LIDAR_TAU_0 = 6.0;       // starting ICP max match distance before any data (in)
constexpr double LIDAR_THRESHOLD_DECAY = 0.1; // weight of each new correction in the adaptive threshold, ~1/frames it remembers
constexpr double LIDAR_TAU_MIN = 3.0;     // floor on the ICP max match distance (in), the P_hat cell size beta * v
constexpr double LIDAR_TAU_MAX = 12.0;    // ceiling on the ICP max match distance (in), LIDAR_RELOC_TAU_IN; past it is re-localization's job
constexpr double LIDAR_R_MAX = 204.0;     // max range considered, ~ diagonal of a 12 ft field (in)

constexpr int LIDAR_ICP_MIN_CORRESPONDENCES = 3; // fewer matches than this and the 3×3 system isn't solved
constexpr double LIDAR_ICP_MIN_RELATIVE_PIVOT = 1e-3; // eigenvalues of the scaled H below this fraction of the largest are left out as degenerate, must match LIDAR_DEGENERATE_EIGEN_RATIO
constexpr double LIDAR_ICP_KERNEL_MIN_IN = 0.75; // floor on the Geman-McClure kernel width sigma / 3 (in), about the residual left by map and wall offsets, the C1's own range noise is ~0.05 in. 1.0 made the heading check AMBIGUOUS on ~20% of frames near the field center
constexpr double LIDAR_ICP_MAX_STEP_FRACTION = 0.5; // largest x, y move per ICP iteration, as a fraction of tau
constexpr int LIDAR_ICP_MAX_ITERS = 32; // ICP iteration cap for real-time safety
constexpr double LIDAR_ICP_CONVERGENCE = 1e-4; // stop when |delta| is below this (in, rad)

// robot footprint for the self-filter, from the EKF origin (in), measured approximately on the 15 in bot
constexpr double LIDAR_FOOTPRINT_FRONT_IN = 10.5;
constexpr double LIDAR_FOOTPRINT_REAR_IN = 7.5;
constexpr double LIDAR_FOOTPRINT_LEFT_IN = 6.5;
constexpr double LIDAR_FOOTPRINT_RIGHT_IN = 6.5;
constexpr double LIDAR_FOOTPRINT_MARGIN_IN = 1.0; // extra clearance around the footprint (in)

// C1 usable range (in), 2.5 drops the standoffs around each C1
constexpr double LIDAR_R_MIN_IN = 2.5;

constexpr double LIDAR_MASK_EPSILON_RAD = 1e-12; // tolerance on bearing mask edges (rad)

// bearings each C1 sees the robot on, {start, end} in the sensor frame (deg, CW+), clockwise from start to end, may wrap across 180
constexpr double LIDAR_0_MASKS_DEG[][2] = {{-135.0, -96.0}, {-91.0, -78.0}, {173.0, -161.0}, {-6.0, 3.0}}; // sensor A, back-left C1
constexpr double LIDAR_1_MASKS_DEG[][2] = {{-122.0, -117.0}, {-107.0, -95.0}, {-89.0, -80.0}, {-70.0, -62.0}, {170.0, -166.0}}; // sensor B, front-right C1

// driver sweep building and sync fit
constexpr std::size_t LIDAR_MAX_SCAN_SAMPLES = 1024; // most samples kept in one sweep, the robot health runs needed 764
constexpr std::size_t LIDAR_SYNC_FIT_WINDOW = 16; // sync times fitted over this many sweeps, ~1.6 s at 10 Hz
constexpr double LIDAR_SYNC_MAX_SLOPE_ERROR = 0.02; // fitted sample period must stay this close to us_per_sample (fraction)
constexpr double LIDAR_SYNC_RESYNC_US = 3000.0; // resync after two early or two late observations beyond this tolerance (us)

// sensor A mount (LidarSensor::A), back-left facing backwards, robot frame, x sideways (+X at heading 0), y forward (+Y at heading 0), yaw CW+, from lidar_bench spin (15 in bot 2026-12-15)
constexpr double LIDAR_0_X_IN = -5.0;
constexpr double LIDAR_0_Y_IN = -5.16;
constexpr bool LIDAR_0_INVERTED = false; // true when mounted upside down
constexpr double LIDAR_0_PSI_RAD = -3.0874; // mount yaw plus the C1's 0 deg offset (-176.9 deg)
constexpr double LIDAR_0_HEIGHT_IN = 5.55; // scan plane height from the tile top, below the field wall top, measured 5.5 to 5.6 in on the 15 in bot

// sensor B mount (LidarSensor::B), front-right facing forwards, robot frame, x sideways (+X at heading 0), y forward (+Y at heading 0), yaw CW+, from lidar_bench spin (15 in bot 2026-12-15)
constexpr double LIDAR_1_X_IN = 5.08;
constexpr double LIDAR_1_Y_IN = 5.87;
constexpr bool LIDAR_1_INVERTED = false; // true when mounted upside down
constexpr double LIDAR_1_PSI_RAD = 0.0211; // mount yaw plus the C1's 0 deg offset (+1.2 deg)
constexpr double LIDAR_1_HEIGHT_IN = 5.55; // scan plane height from the tile top, below the field wall top, measured 5.5 to 5.6 in on the 15 in bot

// both scans are merged and matched against one static map slice, so the mounts have to be at the same height
static_assert(LIDAR_0_HEIGHT_IN == LIDAR_1_HEIGHT_IN, "both LiDARs must be at the same height");

// sensor ports and driver settings, used by main.cpp
constexpr bool LIDAR_ENABLED = true; // false runs without LiDAR localization even when the static map loads
constexpr const char* LIDAR_0_DEVICE = "/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_121c191d631df11196bbc6e40f0f12f8-if00-port0"; // sensor A's port, its /dev/serial/by-id/ link (follows the C1's adapter, not the hub port), "" skips sensor A
constexpr const char* LIDAR_1_DEVICE = "/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_9e24d300ea31f111999f8f5f30d20014-if00-port0"; // sensor B's port, its /dev/serial/by-id/ link, "" skips sensor B
constexpr const char* LIDAR_0_SERIAL = "EC95FC8DC4E09DCAB7939AF76F345071"; // sensor A's C1 serial (32 hex digits, not the USB adapter's), the driver refuses another C1, "" skips the check
constexpr const char* LIDAR_1_SERIAL = "57B2FC8DC4E09DCBB7949EF9D414547E"; // sensor B's C1 serial, "" skips the check
constexpr int LIDAR_BAUD = 460800; // C1 UART baud
constexpr uint64_t LIDAR_0_LATENCY_US = 5900; // sensor A's UART latency from the bench's latency test (us), both sensors fit together (15 in bot 2026-12-15)
constexpr uint64_t LIDAR_1_LATENCY_US = 5900; // sensor B's UART latency from the bench's latency test (us), both sensors fit together (15 in bot 2026-12-15)

// odom_ekf_ pose buffer
constexpr int LIDAR_POSE_BUFFER_CAPACITY = 200; // poses kept, 1 s at 200 Hz
constexpr int64_t LIDAR_POSE_EXTRAPOLATE_US = 5000; // poseAt() extrapolates at constant velocity up to this far past the newest pose (us)
constexpr int64_t LIDAR_POSE_GAP_US = 30000; // gap between odom poses that gets logged, poseAt() doesn't blend across it or extrapolate from it (us)
constexpr int64_t LIDAR_POSE_GAP_LOG_US = 1000000; // at most one odom gap log per this long (us)
constexpr double LIDAR_POSE_MIN_HZ = 50.0; // odom rate below this gets logged once (Hz)

// static field map limits, StaticLayer::load rejects a file past them
constexpr double LIDAR_STATIC_MAX_COORD_IN = 10000.0; // largest |x| or |y| a map coordinate can have (in)
constexpr double LIDAR_STATIC_MAX_SAMPLES = 100000.0; // most points one wall or element can sample to
constexpr double LIDAR_STATIC_VOXEL_IN = 1.0; // static map grid cell size (in), its nearest-distance table reaches max(LIDAR_TAU_MAX, LIDAR_RELOC_TAU_IN) plus a cell
constexpr int64_t LIDAR_STATIC_MAX_GRID_CELLS = 1000000; // most cells the static map grid can have, load fails past it. the field is about 30000 at 1 in cells
constexpr double LIDAR_STATIC_SPACING_IN = 0.5; // largest gap between static map samples (in)
constexpr double LIDAR_STATIC_EDGE_WARN_IN = 1.0; // load and field_map_tool slice warn if the scan height is this close to its slice's edge (in), mount height error may see the next slice
constexpr double LIDAR_STATIC_TILT_WARN_DEG = 0.5; // load warns if a scan plane tilted this much leaves its slice within LIDAR_R_MAX (deg), TODO: measure the mount tilt
constexpr const char* LIDAR_STATIC_MAP_FILE = "config/field_3d_2026_2027.yaml"; // 3D static field map, loaded as the slice at the LiDAR height, relative to where the program runs or to the program's folder or a folder above it
constexpr const char* LIDAR_STATIC_VENUE_FILE = ""; // venue wall offsets (config/field_overrides/<venue>.yaml), "" for none

/* - - - - - - - - - - - - - - [MOCK EKF] - - - - - - - - - - - - - - */
// stand-in odom_ekf_ for LiDAR tests and the simulator, with a real FullEkf as main_ekf_ (jetson-nano/src/localization/ekf/mockEkf.cpp)

constexpr double MOCK_EKF_ODOM_RATE_HZ = 100.0; // default odom_ekf_ publish rate (A2)

// fixed covariance put on every mock odom_ekf_ pose
constexpr double MOCK_EKF_POSE_SIGMA_IN = 0.5; // position std dev (in)
constexpr double MOCK_EKF_POSE_SIGMA_RAD = 0.01; // heading std dev (rad)

// floor on each step's increment std dev fed to main_ekf_, so drift-free odometry still has a valid covariance
constexpr double MOCK_EKF_STEP_SIGMA_IN = 0.001; // position (in)
constexpr double MOCK_EKF_STEP_SIGMA_RAD = 1e-5; // heading (rad)

// deskew and scan merge
constexpr uint64_t LIDAR_SWEEP_US = 100000; // one C1 sweep at 10 Hz (us)
constexpr int LIDAR_STALE_SWEEPS = 3; // a sensor is stale after this many missed sweeps

// double voxel downsampling parameters
constexpr double LIDAR_VOXEL_IN = 2.0; // map voxel size v (in), 1.5 to 2.0, above the C1's point noise
constexpr double LIDAR_VOXEL_ALPHA = 0.5; // P_merge cell size is alpha * v, in (0, 1]
constexpr double LIDAR_VOXEL_BETA = 1.5; // P_hat cell size is beta * v, in [1, 2]

// pipeline gating and publishing
constexpr bool LIDAR_PUBLISH_ENABLED = true; // publish measurements to main_ekf_ at startup, setPublishing() changes it at runtime
constexpr double LIDAR_STATS_PRINT_SEC = 5.0; // prints how the registration frames ended this often (s), 0 turns it off
constexpr double LIDAR_GATE_MAX_CORRECTION_IN = 8.0; // reject if ICP moved the guess further than this (in)
constexpr double LIDAR_GATE_MAX_CORRECTION_RAD = 0.1745; // reject if ICP turned the guess more than this (rad), about 10 deg
constexpr int LIDAR_GATE_MIN_STATIC = 30; // reject if fewer correspondences than this hit the static layer
constexpr double LIDAR_GATE_MIN_INLIER_RATIO = 0.3; // reject if fewer than this share of P_hat matched a map point, TODO: tune with robot logs
constexpr double LIDAR_NOT_CONVERGED_COV_SCALE = 4.0; // covariance multiplier for an ICP result that stopped before converging, 2x the std dev
constexpr double LIDAR_THRESHOLD_WIDEN = 0.3; // per guess-off rejection, how far the adaptive threshold's average moves toward LIDAR_TAU_MAX, ~5 rejections to reach 11 in from the floor
constexpr int LIDAR_RECOVERY_FRAMES = 5; // consecutive agreeing CORRECTION_TOO_LARGE frames that start a track from their pose, about 0.5 s
constexpr double LIDAR_RECOVERY_AGREE_IN = 2.0; // a too-large frame agrees with the last one if their poses, moved by odom, are this close (in)
constexpr double LIDAR_RECOVERY_AGREE_RAD = 0.035; // same for heading (rad), about 2 deg
constexpr double LIDAR_DEGENERATE_EIGEN_RATIO = 1e-3; // inflate the covariance along eigenvectors of H weaker than this fraction of the largest
// ICP leaves out the same directions the covariance inflates
static_assert(LIDAR_ICP_MIN_RELATIVE_PIVOT == LIDAR_DEGENERATE_EIGEN_RATIO, "ICP's degenerate cutoff must match the covariance's");
constexpr double LIDAR_DEGENERATE_SIGMA_IN = 24.0; // std dev put on a degenerate direction (in), so main_ekf_ ignores it
constexpr double LIDAR_COV_FLOOR_XY_IN = 0.35; // smallest x and y std dev a LiDAR measurement is submitted with (in), tune with the NIS of LiDAR updates. the one LiDAR floor, FullEkf's ICP floor should be removed or kept below it
constexpr double LIDAR_COV_FLOOR_RAD = 0.012; // smallest heading std dev a LiDAR measurement is submitted with (rad), about 0.7 deg
constexpr bool LIDAR_RELOC_ENABLED = true; // re-localization from nearby seeds after repeated rejections, the search takes up to 224 ms on the Nano (about 2 sweeps of LIDAR_SWEEP_US with no LiDAR frames)
constexpr int LIDAR_RELOC_REJECTS = 10; // guess-off rejections before re-localization is tried, about 1 s
constexpr double LIDAR_RELOC_STEP_IN = 11.3; // seed spacing around the guess in x and y (in)
constexpr double LIDAR_RELOC_STEP_RAD = 0.35; // seed spacing around the guess in heading (rad), about 20 deg
constexpr double LIDAR_RELOC_AMBIGUOUS_IN = 8.0; // a seed fit ending further than this from the best one that scores within LIDAR_AMBIGUITY_MARGIN of it makes the search ambiguous (in), kept apart from the seed spacing
constexpr double LIDAR_RELOC_AMBIGUOUS_RAD = 0.26; // same for heading (rad), about 15 deg
constexpr double LIDAR_RELOC_TAU_IN = 12.0; // max correspondence distance for the wide seed alignments (in)
constexpr double LIDAR_RELOC_SIGMA_IN = 6.0; // adaptive threshold for the wide seed alignments (in), the true pose is at most half a seed step (5.65 in) from the nearest seed in x and in y
constexpr double LIDAR_RELOC_MIN_SCORE = 0.8; // best refined seed's fit score must reach this to start a track
constexpr int LIDAR_RELOC_TRACK_FRAMES = 20; // frames to keep tracking from a re-localized pose before going back to main_ekf_'s guess, about 2 s
constexpr double LIDAR_WIDE_RETRY_STATIC_SHARE = 0.7; // below this share of static matches a frame is aligned again wide on the static layer, right fits went down to 0.81 in the sim, check robot logs
constexpr double LIDAR_WIDE_RETRY_MOVE_IN = 1.0; // keep the static-only fit if it ends further than this from the frame's fit (in), the local map was holding it off
constexpr double LIDAR_WIDE_RETRY_MOVE_RAD = 0.02; // same for heading (rad), about 1 deg
constexpr int LIDAR_WARMUP_FRAMES = 10; // passing frames after startup, a pose reset or a re-localization that align wide then static-only and skip the local map, about 1 s
constexpr double LIDAR_AMBIGUITY_MARGIN = 0.02; // the guessed heading's fit score must lead every other 90 deg rotation's by this
constexpr double LIDAR_AMBIGUITY_RESIDUAL_WEIGHT = 0.05; // fit score lost per inch of mean residual, breaks ties between equal inlier ratios
constexpr int LIDAR_AMBIGUITY_EVERY_FRAMES = 10; // re-check the heading this often once it passed, about 1 s at 10 Hz
constexpr int LIDAR_HEADING_WRONG_CHECKS = 3; // heading checks in a row that must find WRONG before it's latched until the next pose reset, about 0.3 s

/* - - - - - - - - - - - - - - [LIDAR DYNAMIC MAP] - - - - - - - - - - - - - - */
// dynamic local map (#145), voxel size is LIDAR_VOXEL_IN
constexpr std::size_t LIDAR_DYN_MAX_PER_VOXEL = 20;     // N_max, new points ignored when full
constexpr double LIDAR_DYN_STATIC_SKIP_MULT = 2.0;      // skip points within this × v of the static layer
constexpr double LIDAR_DYN_RANGE_MAX_IN = 120.0;        // r_max, prune voxels farther than this (in)
constexpr uint64_t LIDAR_DYN_TTL_US = 3000000;          // drop a voxel not re-observed for this long (us)

#endif
