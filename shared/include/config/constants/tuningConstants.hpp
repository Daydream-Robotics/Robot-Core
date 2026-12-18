#pragma once

#include "config/constants/robotSelect.hpp"

// the #else of each ROBOT_15IN block holds the 24 in bot's values, not tuned yet: the 15 in bot's values unless noted, so their comments describe the 15 in bot's measurements

/* - - - - - - - - - - - - - - [TUNING] - - - - - - - - - - - - - - */
// on-robot EKF tuning routines, armed on the brain's screen (v5-brain/src/tuning/) and run by the Nano in the
// next auton (jetson-nano/src/tuning/, fits in common-utils/ekf/ekfCalib.cpp). starting values unless noted

constexpr bool TUNING_MENU_ENABLED = true; // false hides the brain's tuning menu, auton then always runs the paths
constexpr int TUNING_LCD_LINE = 6; // brain screen line the menu is drawn on, the button hints go on the next one, below CASCADE_LCD_LINE and TOGGLE_LCD_LINE
constexpr double TUNING_IMU_WAIT_SEC = 15.0; // how long a routine waits for the IMU to start before it doesn't run, the IMU starts on its own thread (s)
constexpr double TUNING_IMU_STILL_SEC = 600.0; // how long the IMU still test holds the robot still (s)

#if defined(ROBOT_15IN)
constexpr int TUNING_DRIVE_MV = 6000; // drive voltage for the straight and spin routines (mV)
constexpr double TUNING_DRIVE_SEC = 1.5; // how long each straight leg drives (s)
#else
constexpr int TUNING_DRIVE_MV = 6000; // drive voltage for the straight and spin routines (mV)
constexpr double TUNING_DRIVE_SEC = 1.5; // how long each straight leg drives (s)
#endif

constexpr int TUNING_REPEATS = 5; // legs per routine, the spin routine uses TUNING_SPIN_TURNS
constexpr double TUNING_SETTLE_SEC = 1.0; // still time between legs, so each leg starts from rest (s)

#if defined(ROBOT_15IN)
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
#else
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
#endif

constexpr int TUNING_LATENCY_STEPS = 20; // voltage steps the latency probe sends

#if defined(ROBOT_15IN)
constexpr int TUNING_LATENCY_MV = 4000; // latency probe step voltage (mV)
#else
constexpr int TUNING_LATENCY_MV = 4000; // latency probe step voltage (mV)
#endif

constexpr int TUNING_SPIN_TURNS = 4; // full turns the spin routine makes each way

#if defined(ROBOT_15IN)
constexpr int TUNING_SPIN_MV = 4000; // spin voltage until TUNING_SPIN_SLOW_DEG before the target (mV)
constexpr double TUNING_SPIN_SLOW_DEG = 45.0; // the spin drops to TUNING_SPIN_SLOW_MV this far before its target (deg)
constexpr double TUNING_SPIN_STOP_LEAD_DEG = 7.0; // the spin brakes this far before its target, how far it slides after braking at TUNING_SPIN_SLOW_MV (6.4 CW, 8.5 CCW on the 15 in bot 2026-12-14) (deg)
constexpr int TUNING_SPIN_SLOW_MV = 2500; // spin voltage close to the target, so it stops near it (mV)
constexpr double TUNING_SPIN_HOLD_SEC = 15.0; // brake time after each spin, long enough to check the robot against the tile seam (s)
constexpr double TUNING_SPIN_TIMEOUT_SEC = 30.0; // the spin stops early if one way takes longer than this (s)
#else
constexpr int TUNING_SPIN_MV = 4000; // spin voltage until TUNING_SPIN_SLOW_DEG before the target (mV)
constexpr double TUNING_SPIN_SLOW_DEG = 45.0; // the spin drops to TUNING_SPIN_SLOW_MV this far before its target (deg)
constexpr double TUNING_SPIN_STOP_LEAD_DEG = 7.0; // the spin brakes this far before its target, how far it slides after braking at TUNING_SPIN_SLOW_MV (6.4 CW, 8.5 CCW on the 15 in bot 2026-12-14) (deg)
constexpr int TUNING_SPIN_SLOW_MV = 2500; // spin voltage close to the target, so it stops near it (mV)
constexpr double TUNING_SPIN_HOLD_SEC = 15.0; // brake time after each spin, long enough to check the robot against the tile seam (s)
constexpr double TUNING_SPIN_TIMEOUT_SEC = 30.0; // the spin stops early if one way takes longer than this (s)
#endif

constexpr double TUNING_IMU_READ_LAG_SEC = 0.05; // the spin and imu_turns read the IMU this far in the past, past NANO_IMU_MAX_EXTRAPOLATE_US so late reports are in (s)
constexpr double IMU_TURNS_PRINT_PERIOD_SEC = 0.1; // how often imu_turns prints its running total (s)
constexpr int IMU_TURNS_START_TRIES = 3; // tries imu_turns makes to start the BNO085 before giving up
constexpr double TUNING_SPIN_RATE_ALPHA = 0.3; // smoothing of the spin's turn rate, the share of each new IMU rate taken in, used to predict the heading over TUNING_IMU_READ_LAG_SEC (0 to 1)
constexpr double TUNING_SPIN_IMU_GAP_SEC = 0.9; // the spin brakes while the IMU has no heading and stops early after this long, under NANO_IMU_HISTORY_SEC (s)

#if defined(ROBOT_15IN)
constexpr double TUNING_TRACKING_SLOW_IN = 12.0; // tracking_repeat's back leg drops to TUNING_TRACKING_SLOW_MV this far before the start reading (in)
constexpr double TUNING_BACK_STOP_LEAD_IN = 2.3; // back legs brake this far before the start reading, the robot slides the rest (in)
constexpr double TUNING_STRAIGHT_RAMP_SEC = 0.3; // straight legs ramp their voltage up from 0 over this long so both sides start together (s)
constexpr double TUNING_TRACKING_STOP_SEC = 0.6; // tracking_repeat's forward leg ramps its voltage down to 0 over this before braking, a hard brake tipped the 15 in bot at 2500 mA (s)
constexpr int TUNING_TRACKING_SLOW_MV = 2500; // tracking_repeat's back leg voltage close to the start reading (mV)
constexpr double TUNING_STRAIGHT_KP = 150.0; // straight legs steer by this per degree off their start heading, by the IMU (mV/deg)
constexpr int TUNING_STRAIGHT_MAX_MV = 1500; // largest steering voltage a straight leg adds to one side and takes from the other (mV)
constexpr double TUNING_BACK_BRAKE_SEC = 0.3; // tracking_repeat and latency brake this long once a back leg is TUNING_BACK_STOP_LEAD_IN from its start reading (s)
#else
constexpr double TUNING_TRACKING_SLOW_IN = 12.0; // tracking_repeat's back leg drops to TUNING_TRACKING_SLOW_MV this far before the start reading (in)
constexpr double TUNING_BACK_STOP_LEAD_IN = 2.3; // back legs brake this far before the start reading, the robot slides the rest (in)
constexpr double TUNING_STRAIGHT_RAMP_SEC = 0.3; // straight legs ramp their voltage up from 0 over this long so both sides start together (s)
constexpr double TUNING_TRACKING_STOP_SEC = 0.6; // tracking_repeat's forward leg ramps its voltage down to 0 over this before braking, a hard brake tipped the 15 in bot at 2500 mA (s)
constexpr int TUNING_TRACKING_SLOW_MV = 2500; // tracking_repeat's back leg voltage close to the start reading (mV)
constexpr double TUNING_STRAIGHT_KP = 150.0; // straight legs steer by this per degree off their start heading, by the IMU (mV/deg)
constexpr int TUNING_STRAIGHT_MAX_MV = 1500; // largest steering voltage a straight leg adds to one side and takes from the other (mV)
constexpr double TUNING_BACK_BRAKE_SEC = 0.3; // tracking_repeat and latency brake this long once a back leg is TUNING_BACK_STOP_LEAD_IN from its start reading (s)
#endif

constexpr double TUNING_TRACKING_TIMEOUT_SEC = 10.0; // tracking_repeat stops early if a back leg takes longer than this (s)

#if defined(ROBOT_15IN)
constexpr double TUNING_TRACKING_MIN_OUT_IN = 1.0; // tracking_repeat stops if a forward leg moves the parallel wheel forward by this or less (in)
#else
constexpr double TUNING_TRACKING_MIN_OUT_IN = 1.0; // tracking_repeat stops if a forward leg moves the parallel wheel forward by this or less (in)
#endif

constexpr double TUNING_LATENCY_TIMEOUT_SEC = 0.5; // a latency step that hasn't moved the wheels by then is skipped (s)
constexpr double TUNING_LATENCY_MOVE_RAD = 0.002; // drive IME change on either side that counts as moving (rad of output shaft)
constexpr double TUNING_LATENCY_DRIVE_SEC = 0.2; // how long a latency step keeps driving once it moved (s)
constexpr double TUNING_LATENCY_BRAKE_SEC = 0.3; // how long a latency step brakes before driving back to its start reading (s)

#if defined(ROBOT_15IN)
constexpr double TUNING_LATENCY_MIN_OUT_IN = 0.25; // latency stops if a step moves the parallel wheel forward by this or less (in)
#else
constexpr double TUNING_LATENCY_MIN_OUT_IN = 0.25; // latency stops if a step moves the parallel wheel forward by this or less (in)
#endif

constexpr double TUNING_STOP_GO_SEC = 0.4; // fwd_rev_stop_go's short drives and stops each last this long (s)
