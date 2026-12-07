#include "tuning/tuningRoutines.hpp"

#include <iterator>

#include "config/constants.h"
#include "utils/helpers.hpp"

namespace {

/**
 * @brief Sends a voltage to the left and right drive groups.
 *
 * @param ctx What the routine drives.
 * @param leftMv Left side voltage (mV).
 * @param rightMv Right side voltage (mV).
 */
void driveTank(TuningContext& ctx, int leftMv, int rightMv) {
    // TODO(#193): X and H drives, this only drives ODOM_LEFT_GROUP and ODOM_RIGHT_GROUP
    ctx.link.setGroup(ODOM_LEFT_GROUP, packets::GroupMode::VOLTAGE, static_cast<float>(leftMv));
    ctx.link.setGroup(ODOM_RIGHT_GROUP, packets::GroupMode::VOLTAGE, static_cast<float>(rightMv));
}

/**
 * @brief Stops every drive group.
 *
 * @param ctx What the routine drives.
 */
void stopDrive(TuningContext& ctx) {
    for (std::size_t j = 0; j < packets::DRIVE_GROUPS; ++j) {
        ctx.link.setGroup(packets::driveSlot(j), packets::GroupMode::STOP, 0);
    }
}

/**
 * @brief Drives at a voltage for a time, then stops.
 *
 * @param ctx What the routine drives and watches.
 * @param leftMv Left side voltage (mV).
 * @param rightMv Right side voltage (mV).
 * @param seconds How long to drive (s), 0 mV holds still.
 * @return bool false if ctx.over() turned true first.
 */
bool driveFor(TuningContext& ctx, int leftMv, int rightMv, double seconds) {
    Ticker ticker(MPC_SAMPLE_PERIOD);
    const int ticks = static_cast<int>(seconds / MPC_SAMPLE_PERIOD);

    // resend the voltage every tick until the time is up
    for (int i = 0; i < ticks; ++i) {
        if (ctx.over()) {
            stopDrive(ctx);
            return false;
        }
        driveTank(ctx, leftMv, rightMv);
        ticker.wait();
    }

    stopDrive(ctx);
    return true;
}

}

bool tuneImuStill(TuningContext& ctx) {
    // hold still for TUNING_IMU_STILL_SEC while the log records the IMU heading
    // fit: Allan variance of the heading -> ODOM_EKF_IMU_NOISE_DENSITY, ODOM_EKF_IMU_BIAS_SIGMA
    return driveFor(ctx, 0, 0, TUNING_IMU_STILL_SEC);
}

bool tuneTrackingRepeat(TuningContext& ctx) {
    // TODO(#193): 1. for TUNING_REPEATS legs drive forward TUNING_DRIVE_MV for TUNING_DRIVE_SEC
    // TODO(#193): 2. settle TUNING_SETTLE_SEC, drive back the same way, settle again
    // TODO(#193): 3. tape the start mark, the fit compares each leg's wheel travel against the others
    // fit: leg to leg spread -> ODOM_EKF_TRACKING_SIGMA_PER_IN, ODOM_EKF_TRACKING_SIGMA_FLOOR
    (void)ctx;
    return true;
}

bool tuneSpin(TuningContext& ctx) {
    // TODO(#193): 1. spin TUNING_REPEATS times one way with driveTank(ctx, mv, -mv), settling between
    // TODO(#193): 2. the same the other way
    // fit: wheel heading against IMU heading -> TRACK_WIDTH, PARALLEL_TRACKING_WHEEL_OFFSET, PERPENDICULAR_TRACKING_WHEEL_OFFSET
    (void)ctx;
    return true;
}

bool tuneImeSlip(TuningContext& ctx) {
    // TODO(#193): 1. for each TUNING_SLIP_MV drive straight from rest for TUNING_SLIP_STEP_SEC, then settle
    // TODO(#193): 2. repeat each step as a turn with one side at half voltage
    // fit: IME minus tracking wheel travel per step -> ODOM_EKF_IME_SIGMA_PER_IN, _PER_OMEGA, _PER_ACCEL, _FLOOR
    (void)ctx;
    return true;
}

bool tuneLatency(TuningContext& ctx) {
    // TODO(#193): 1. for TUNING_LATENCY_STEPS steps send TUNING_LATENCY_MV and note the Nano time it was sent
    // TODO(#193): 2. watch link samples for the first wheelStepRad change and record the gap
    // TODO(#193): 3. stop and settle between steps, print the median and max gap
    // fit: worst gap -> EKF_POSE_MAX_AGE_US, EKF_STALE_US
    (void)ctx;
    return true;
}

bool tuneFwdRevStopGo(TuningContext& ctx) {
    // TODO(#193): 1. fwd_rev: TUNING_REPEATS forward and back legs with no settle
    // TODO(#193): 2. stop_go: short drives with hard stops between them
    // fit: replay with ekfSweep -> ODOM_EKF_ACCEL_SIGMA, ODOM_EKF_ANG_ACCEL_SIGMA, FULL_EKF_Q_EXTRA_*
    (void)ctx;
    return true;
}

const TuningRoutine TUNING_ROUTINES[] = {
    {TuningId::IMU_STILL, "ODOM_EKF_IMU_NOISE_DENSITY, ODOM_EKF_IMU_BIAS_SIGMA", &tuneImuStill},
    {TuningId::TRACKING_REPEAT, "ODOM_EKF_TRACKING_SIGMA_*", &tuneTrackingRepeat},
    {TuningId::SPIN, "TRACK_WIDTH, *_TRACKING_WHEEL_OFFSET", &tuneSpin},
    {TuningId::IME_SLIP, "ODOM_EKF_IME_SIGMA_*", &tuneImeSlip},
    {TuningId::LATENCY, "EKF_POSE_MAX_AGE_US, EKF_STALE_US", &tuneLatency},
    {TuningId::FWD_REV_STOP_GO, "ODOM_EKF_ACCEL_SIGMA, ODOM_EKF_ANG_ACCEL_SIGMA, FULL_EKF_Q_EXTRA_*", &tuneFwdRevStopGo},
};

const std::size_t TUNING_ROUTINE_COUNT = std::size(TUNING_ROUTINES);

// one routine per TuningId except NONE
static_assert(std::size(TUNING_ROUTINES) + 1 == static_cast<std::size_t>(TuningId::COUNT),
              "TUNING_ROUTINES needs one entry per TuningId");
