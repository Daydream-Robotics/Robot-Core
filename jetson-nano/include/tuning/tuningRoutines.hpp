#pragma once

#include <cstddef>
#include <functional>

#include "localization/ekf/ekfLoop.hpp"
#include "localization/imu/headingSource.hpp"
#include "protocol/serial.hpp"
#include "tuning/tuningIds.hpp"

/**
 * @brief What a tuning routine drives and watches.
 */
struct TuningContext {
    SerialLink& link; ///< drive commands and the brain's samples
    EkfLoop& ekf; ///< both EKFs, logged to the run folder while the brain is enabled
    const HeadingSource& imu; ///< the BNO085's heading increments, for routines that turn to a heading
    std::function<bool()> over; ///< true once the autonomous period is over, shutdown was requested or the brain link dropped
};

/**
 * @brief A tuning routine. Drives the robot and lets the EKF log record it.
 *
 * @param ctx What the routine drives and watches.
 * @return bool false if the routine stopped early because ctx.over() was true.
 */
using TuningFn = bool (*)(TuningContext& ctx);

/**
 * @brief One entry in the tuning jump table.
 */
struct TuningRoutine {
    TuningId id; ///< id the brain's screen arms it with, its name is tuningName(id)
    const char* tunes; ///< constants/ values the run's log is fit for
    TuningFn run; ///< the routine
};

/**
 * @brief Holds the robot still for TUNING_IMU_STILL_SEC so the IMU heading drift can be fit.
 *
 * @param ctx What the routine drives and watches.
 * @return bool false if it stopped early.
 */
bool tuneImuStill(TuningContext& ctx);

/**
 * @brief Drives TUNING_REPEATS legs forward, each back to the parallel wheel's start reading.
 *
 * How far the robot ends from its taped start mark, against the wheel travel, is the tracking wheel noise.
 *
 * @param ctx What the routine drives and watches.
 * @return bool false if it stopped early.
 */
bool tuneTrackingRepeat(TuningContext& ctx);

/**
 * @brief Spins TUNING_SPIN_TURNS turns clockwise and back by the IMU heading at TUNING_SPIN_MV, braking at each
 * target for TUNING_SPIN_HOLD_SEC.
 *
 * Prints the IMU heading at each hold. The robot should be back on its start mark both times, how far off it
 * is shows the IMU's heading scale error. The log is also fit for the track width and the IMU against the wheels.
 *
 * @param ctx What the routine drives and watches.
 * @return bool false if it stopped early.
 */
bool tuneSpin(TuningContext& ctx);

/**
 * @brief Steps the drive through TUNING_SLIP_MV, straight and turning, so the IMEs can be fit against the tracking wheels.
 *
 * Each step starts at full voltage and drives out until the parallel wheel moves TUNING_SLIP_MAX_IN or
 * TUNING_SLIP_STEP_SEC is up, then drives back to where it started, so the robot stays within about TUNING_SLIP_MAX_IN
 * of its start. Each leg ramps down over TUNING_SLIP_STOP_SEC before it brakes. Straight legs keep the heading from
 * the start and the robot turns back to it before each step.
 *
 * @param ctx What the routine drives and watches.
 * @return bool false if it stopped early.
 */
bool tuneImeSlip(TuningContext& ctx);

/**
 * @brief Steps the drive straight through TUNING_MOTOR_STEP_MV so the MPC motor model can be fit against command.csv.
 *
 * Each step starts at full voltage from rest and drives out until the parallel wheel moves TUNING_MOTOR_STEP_MAX_IN or
 * TUNING_MOTOR_STEP_SEC is up, then drives back to where it started at the same voltage. Each leg ramps down over
 * TUNING_MOTOR_STEP_STOP_SEC before it brakes. The robot turns back to its start heading before each step.
 *
 * @param ctx What the routine drives and watches.
 * @return bool false if it stopped early.
 */
bool tuneMotorStep(TuningContext& ctx);

/**
 * @brief Sends TUNING_LATENCY_STEPS voltage steps and times when the wheels start moving.
 *
 * After each step it brakes and drives back to the parallel wheel's reading from before the step.
 *
 * @param ctx What the routine drives and watches.
 * @return bool false if it stopped early.
 */
bool tuneLatency(TuningContext& ctx);

/**
 * @brief Drives the #193 forward/reverse and stop/go runs for the NIS consistency sweeps.
 *
 * The log is replayed with ekf_sweep, which sweeps only FULL_EKF_Q_EXTRA_* and needs LiDAR (ICP) updates in the
 * log, which main.cpp doesn't feed yet. ODOM_EKF_ACCEL_SIGMA and ODOM_EKF_ANG_ACCEL_SIGMA are set by editing
 * odomConstants.hpp and rerunning ekf_sweep.
 *
 * @param ctx What the routine drives and watches.
 * @return bool false if it stopped early.
 */
bool tuneFwdRevStopGo(TuningContext& ctx);

/**
 * @brief Stops every drive group.
 *
 * @param ctx What the routine drives.
 */
void stopDrive(TuningContext& ctx);

/**
 * @brief Brakes both drive sides with a 0 rpm command, which stops them in the drive groups' brake mode (BRAKE in the
 * link config).
 *
 * @param ctx What the routine drives.
 */
void brakeDrive(TuningContext& ctx);

/// @brief every tuning routine, in menu order
extern const TuningRoutine TUNING_ROUTINES[];

/// @brief number of entries in TUNING_ROUTINES
extern const std::size_t TUNING_ROUTINE_COUNT;
