#include "tuning/tuningRoutines.hpp"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <optional>

#include "config/constants.h"
#include "utils/helpers.hpp"

void stopDrive(TuningContext& ctx) {
    for (std::size_t j = 0; j < packets::DRIVE_GROUPS; ++j) {
        ctx.link.setGroup(packets::driveSlot(j), packets::GroupMode::STOP, 0);
    }
}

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

/**
 * @brief Current Nano steady_clock time, the same clock as the IMU history.
 *
 * @return int64_t Time (us).
 */
int64_t nowUs() {
    return std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

/**
 * @class ImuTurn
 * @brief Adds up the IMU heading increments since it was made, without wrapping at 360 deg.
 */
class ImuTurn {
public:
    /**
     * @param imu Heading increments to add up.
     */
    explicit ImuTurn(const HeadingSource& imu) : m_imu(imu), m_lastUs(nowUs()) {}

    /**
     * @brief Adds the increment from the last update to now.
     *
     * @return bool false if the IMU has had no heading for TUNING_SPIN_IMU_GAP_SEC.
     */
    bool update() {
        const int64_t now = nowUs();
        const std::optional<double> step = m_imu.headingIncrement(m_lastUs, now);

        // if there's no increment keep the last time so the next update covers the gap
        if (!step) {
            return static_cast<double>(now - m_lastUs) * 1e-6 < TUNING_SPIN_IMU_GAP_SEC;
        }

        m_turnedRad += *step;
        m_lastUs = now;
        return true;
    }

    /**
     * @brief Heading turned since this was made, CW+.
     *
     * @return double Turned (deg).
     */
    double deg() const {
        return m_turnedRad * 180.0 / M_PI;
    }

private:
    const HeadingSource& m_imu; ///< heading increments
    int64_t m_lastUs; ///< end of the last increment added (us)
    double m_turnedRad = 0.0; ///< heading turned so far, CW+ (rad)
};

/**
 * @brief Holds the drive still for a time while turn keeps adding up the IMU heading.
 *
 * @param ctx What the routine drives and watches.
 * @param turn Heading turned so far.
 * @param seconds How long to hold (s).
 * @return bool false if ctx.over() turned true or the IMU stopped giving a heading.
 */
bool holdStill(TuningContext& ctx, ImuTurn& turn, double seconds) {
    Ticker ticker(MPC_SAMPLE_PERIOD);
    const int ticks = static_cast<int>(seconds / MPC_SAMPLE_PERIOD);

    for (int i = 0; i < ticks; ++i) {
        if (ctx.over()) {
            stopDrive(ctx);
            return false;
        }
        if (!turn.update()) {
            stopDrive(ctx);
            std::cout << "Spin: the IMU stopped giving a heading" << std::endl;
            return false;
        }
        driveTank(ctx, 0, 0);
        ticker.wait();
    }

    return true;
}

/**
 * @brief Spins in place until turn reaches a heading, slowing to TUNING_SPIN_SLOW_MV for the last TUNING_SPIN_SLOW_DEG.
 *
 * @param ctx What the routine drives and watches.
 * @param turn Heading turned so far.
 * @param targetDeg Heading to stop at, in turn's frame, CW+ (deg).
 * @return bool false if ctx.over() turned true, the IMU stopped giving a heading or it took longer than TUNING_SPIN_TIMEOUT_SEC.
 */
bool spinTo(TuningContext& ctx, ImuTurn& turn, double targetDeg) {
    Ticker ticker(MPC_SAMPLE_PERIOD);
    const int maxTicks = static_cast<int>(TUNING_SPIN_TIMEOUT_SEC / MPC_SAMPLE_PERIOD);

    // if the target is clockwise of the heading turn clockwise, otherwise counterclockwise
    int dir;
    if (targetDeg > turn.deg()) {
        dir = 1;
    }
    else {
        dir = -1;
    }
    const double startDeg = turn.deg();

    for (int i = 0; i < maxTicks; ++i) {
        if (ctx.over()) {
            stopDrive(ctx);
            return false;
        }
        if (!turn.update()) {
            stopDrive(ctx);
            std::cout << "Spin: the IMU stopped giving a heading" << std::endl;
            return false;
        }

        // if the IMU turns the other way by more than TUNING_SPIN_SLOW_DEG stop
        if ((turn.deg() - startDeg) * dir < -TUNING_SPIN_SLOW_DEG) {
            stopDrive(ctx);
            std::cout << "Spin: the IMU turned the wrong way, check the drive port signs in LEFT_DRIVE_WHEEL_PORTS and RIGHT_DRIVE_WHEEL_PORTS" << std::endl;
            return false;
        }

        // if the target is reached stop
        const double remainingDeg = (targetDeg - turn.deg()) * dir;
        if (remainingDeg <= 0.0) {
            stopDrive(ctx);
            return true;
        }

        // full voltage until TUNING_SPIN_SLOW_DEG before the target, then slow, left forward turns clockwise
        int mv;
        if (remainingDeg > TUNING_SPIN_SLOW_DEG) {
            mv = TUNING_DRIVE_MV;
        }
        else {
            mv = TUNING_SPIN_SLOW_MV;
        }
        driveTank(ctx, dir * mv, -dir * mv);
        ticker.wait();
    }

    stopDrive(ctx);
    std::cout << "Spin: didn't reach " << targetDeg << " deg in " << TUNING_SPIN_TIMEOUT_SEC << " s" << std::endl;
    return false;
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
    // fit: wheel heading against IMU heading -> TRACK_WIDTH, PARALLEL_TRACKING_WHEEL_OFFSET, PERPENDICULAR_TRACKING_WHEEL_OFFSET
    // check: the robot back on its start mark after each way -> the IMU heading scale
    const double turnsDeg = 360.0 * TUNING_SPIN_TURNS;
    ImuTurn turn(ctx.imu);
    std::cout << std::fixed << std::setprecision(2);

    // start from rest
    if (!holdStill(ctx, turn, TUNING_SETTLE_SEC)) {
        return false;
    }

    // clockwise to TUNING_SPIN_TURNS turns, then hold so the start mark can be checked
    if (!spinTo(ctx, turn, turn.deg() + turnsDeg)) {
        return false;
    }
    std::cout << "Spin: clockwise done, the IMU turned " << turn.deg() << " deg of " << turnsDeg
              << ", check the robot against its start mark now" << std::endl;
    if (!holdStill(ctx, turn, TUNING_SPIN_HOLD_SEC)) {
        return false;
    }
    std::cout << "Spin: still after " << TUNING_SPIN_HOLD_SEC << " s, the IMU says " << turn.deg() << " deg" << std::endl;

    // counterclockwise back to 0, then hold again
    if (!spinTo(ctx, turn, 0.0)) {
        return false;
    }
    std::cout << "Spin: counterclockwise done, the IMU is at " << turn.deg()
              << " deg from the start, check the robot against its start mark now" << std::endl;
    if (!holdStill(ctx, turn, TUNING_SPIN_HOLD_SEC)) {
        return false;
    }
    std::cout << "Spin: still after " << TUNING_SPIN_HOLD_SEC << " s, the IMU says " << turn.deg() << " deg" << std::endl;
    std::cout << std::defaultfloat;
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
