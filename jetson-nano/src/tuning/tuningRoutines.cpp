#include "tuning/tuningRoutines.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <optional>
#include <vector>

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
        const std::optional<double> step = m_imu.headingIncrement(m_lastUs, now, m_chain);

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
    HeadingSource::Chain m_chain; ///< this turn's last heading answer, so its increments add up exactly
};

/**
 * @brief Brakes both drive sides by holding them at 0 rpm with the motors' own velocity control.
 *
 * @param ctx What the routine drives.
 */
void brakeDrive(TuningContext& ctx) {
    ctx.link.setGroup(ODOM_LEFT_GROUP, packets::GroupMode::VELOCITY, 0.0f);
    ctx.link.setGroup(ODOM_RIGHT_GROUP, packets::GroupMode::VELOCITY, 0.0f);
}

/**
 * @brief Brakes both drive sides for a time, resending the brake every tick.
 *
 * @param ctx What the routine drives and watches.
 * @param seconds How long to brake (s).
 * @return bool false if ctx.over() turned true first.
 */
bool brakeFor(TuningContext& ctx, double seconds) {
    Ticker ticker(MPC_SAMPLE_PERIOD);
    const int ticks = static_cast<int>(seconds / MPC_SAMPLE_PERIOD);

    for (int i = 0; i < ticks; ++i) {
        if (ctx.over()) {
            stopDrive(ctx);
            return false;
        }
        brakeDrive(ctx);
        ticker.wait();
    }
    return true;
}

/**
 * @brief Holds the robot at a heading for a time, steering back by the IMU and braking once it's close.
 *
 * @param ctx What the routine drives and watches.
 * @param turn Heading turned so far.
 * @param targetDeg Heading to hold, in turn's frame, CW+ (deg).
 * @param seconds How long to hold (s).
 * @return bool false if ctx.over() turned true or the IMU stopped giving a heading.
 */
bool holdHeading(TuningContext& ctx, ImuTurn& turn, double targetDeg, double seconds) {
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

        // if the heading is within TUNING_SPIN_HOLD_TOL_DEG brake, otherwise steer back, left forward turns clockwise
        const double errorDeg = targetDeg - turn.deg();
        if (std::abs(errorDeg) <= TUNING_SPIN_HOLD_TOL_DEG) {
            brakeDrive(ctx);
        }
        else {
            const double mv = std::clamp(std::abs(errorDeg) * TUNING_SPIN_HOLD_KP,
                                         static_cast<double>(TUNING_SPIN_HOLD_MIN_MV),
                                         static_cast<double>(TUNING_SPIN_HOLD_MAX_MV));
            const int signedMv = static_cast<int>(std::copysign(mv, errorDeg));
            driveTank(ctx, signedMv, -signedMv);
        }
        ticker.wait();
    }

    brakeDrive(ctx);
    return true;
}

/**
 * @brief Spins in place until turn reaches a heading, slowing to TUNING_SPIN_SLOW_MV for the last TUNING_SPIN_SLOW_DEG, then brakes.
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

        // if the target is reached brake
        const double remainingDeg = (targetDeg - turn.deg()) * dir;
        if (remainingDeg <= 0.0) {
            brakeDrive(ctx);
            return true;
        }

        // TUNING_SPIN_MV until TUNING_SPIN_SLOW_DEG before the target, then slow, left forward turns clockwise
        int mv;
        if (remainingDeg > TUNING_SPIN_SLOW_DEG) {
            mv = TUNING_SPIN_MV;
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

/**
 * @brief A wheel position read from the newest link sample, tagged with its position epoch.
 */
struct WheelReading {
    double rad = 0.0; ///< position since the config was applied (rad)
    uint32_t epoch = 0; ///< positions from different epochs can't be compared
};

/**
 * @brief Parallel tracking wheel position from the newest sample.
 *
 * @param ctx What the routine watches.
 * @return std::optional<WheelReading> Nothing if there's no sample, the positions aren't known or the wheel is missing.
 */
std::optional<WheelReading> parWheel(TuningContext& ctx) {
    const std::optional<SerialLink::Sample> s = ctx.link.latestSample();
    if (!s || !s->positionsKnown || ODOM_PAR_WHEEL >= static_cast<int>(s->wheelRad.size())) {
        return std::nullopt;
    }
    return WheelReading{s->wheelRad[ODOM_PAR_WHEEL], s->positionEpoch};
}

/**
 * @brief Drives backward until the parallel tracking wheel is back at a reading, slowing for the last TUNING_TRACKING_SLOW_IN.
 *
 * @param ctx What the routine drives and watches.
 * @param start Wheel reading to drive back to.
 * @param routine Routine name its messages start with, such as "Tracking".
 * @return bool false if ctx.over() turned true, the wheel reading was lost or it took longer than TUNING_TRACKING_TIMEOUT_SEC.
 */
bool driveBackTo(TuningContext& ctx, const WheelReading& start, const char* routine) {
    Ticker ticker(MPC_SAMPLE_PERIOD);
    const int maxTicks = static_cast<int>(TUNING_TRACKING_TIMEOUT_SEC / MPC_SAMPLE_PERIOD);

    for (int i = 0; i < maxTicks; ++i) {
        if (ctx.over()) {
            stopDrive(ctx);
            return false;
        }

        // if the wheel reading is gone or restarted stop
        const std::optional<WheelReading> now = parWheel(ctx);
        if (!now || now->epoch != start.epoch) {
            stopDrive(ctx);
            std::cout << routine << ": lost the parallel wheel reading" << std::endl;
            return false;
        }

        // if the wheel is back at the start reading stop
        const double aheadIn = (now->rad - start.rad) * PARALLEL_TRACKING_WHEEL_DIAMETER / 2.0;
        if (aheadIn <= 0.0) {
            stopDrive(ctx);
            return true;
        }

        // full voltage until TUNING_TRACKING_SLOW_IN from the start reading, then slow
        int mv;
        if (aheadIn > TUNING_TRACKING_SLOW_IN) {
            mv = TUNING_DRIVE_MV;
        }
        else {
            mv = TUNING_TRACKING_SLOW_MV;
        }
        driveTank(ctx, -mv, -mv);
        ticker.wait();
    }

    stopDrive(ctx);
    std::cout << routine << ": driving back took longer than " << TUNING_TRACKING_TIMEOUT_SEC << " s" << std::endl;
    return false;
}

/**
 * @brief Both drive sides' IME positions from one sample.
 */
struct DriveImes {
    std::optional<double> left; ///< left output shaft position (rad), nothing if missing
    std::optional<double> right; ///< right output shaft position (rad), nothing if missing
};

/**
 * @brief Both drive sides' IME positions from a sample.
 *
 * @param s Link sample.
 * @return DriveImes Each side's position, nothing for a side if the positions aren't known or its group is missing.
 */
DriveImes driveImes(const SerialLink::Sample& s) {
    // one side's position, nothing if it isn't in the sample
    const auto side = [&s](int group) -> std::optional<double> {
        if (!s.positionsKnown || group >= static_cast<int>(s.imeRad.size())) {
            return std::nullopt;
        }
        return s.imeRad[group];
    };
    return DriveImes{side(ODOM_LEFT_GROUP), side(ODOM_RIGHT_GROUP)};
}

/**
 * @brief Whether either drive side moved at least TUNING_LATENCY_MOVE_RAD since base.
 *
 * @param base Positions before the step.
 * @param now Positions now.
 * @return bool true if a side with a reading in both moved far enough.
 */
bool imesMoved(const DriveImes& base, const DriveImes& now) {
    const auto moved = [](const std::optional<double>& a, const std::optional<double>& b) {
        return a && b && std::abs(*b - *a) >= TUNING_LATENCY_MOVE_RAD;
    };
    return moved(base.left, now.left) || moved(base.right, now.right);
}

}

bool tuneImuStill(TuningContext& ctx) {
    // hold still for TUNING_IMU_STILL_SEC while the log records the IMU heading
    // fit: Allan variance of the heading -> ODOM_EKF_IMU_NOISE_DENSITY, ODOM_EKF_IMU_BIAS_SIGMA
    return driveFor(ctx, 0, 0, TUNING_IMU_STILL_SEC);
}

bool tuneTrackingRepeat(TuningContext& ctx) {
    // fit: how far the robot ends from its start mark after driving back to the wheel's start reading,
    // against the wheel travel -> ODOM_EKF_TRACKING_SIGMA_PER_IN, still jitter -> ODOM_EKF_TRACKING_SIGMA_FLOOR
    std::cout << std::fixed << std::setprecision(2);

    // start from rest
    if (!driveFor(ctx, 0, 0, TUNING_SETTLE_SEC)) {
        return false;
    }

    // the wheel reading every back leg returns to
    const std::optional<WheelReading> start = parWheel(ctx);
    if (!start) {
        std::cout << "Tracking: no parallel wheel reading" << std::endl;
        return false;
    }

    for (int leg = 1; leg <= TUNING_REPEATS; ++leg) {
        // forward for TUNING_DRIVE_SEC, then settle
        if (!driveFor(ctx, TUNING_DRIVE_MV, TUNING_DRIVE_MV, TUNING_DRIVE_SEC) ||
            !driveFor(ctx, 0, 0, TUNING_SETTLE_SEC)) {
            return false;
        }
        const std::optional<WheelReading> out = parWheel(ctx);
        if (!out || out->epoch != start->epoch) {
            std::cout << "Tracking: lost the parallel wheel reading" << std::endl;
            return false;
        }

        // if the wheel didn't move forward by more than TUNING_TRACKING_MIN_OUT_IN stop
        const double outIn = (out->rad - start->rad) * PARALLEL_TRACKING_WHEEL_DIAMETER / 2.0;
        if (outIn <= TUNING_TRACKING_MIN_OUT_IN) {
            stopDrive(ctx);
            std::cout << "Tracking: the parallel wheel moved " << outIn << " in on a forward leg, check its sign and port in "
                      << "PARALLEL_TRACKING_WHEEL_PORT" << std::endl;
            return false;
        }

        // back until the wheel reads its start again, then settle
        if (!driveBackTo(ctx, *start, "Tracking") || !driveFor(ctx, 0, 0, TUNING_SETTLE_SEC)) {
            return false;
        }
        std::cout << "Tracking: leg " << leg << " of " << TUNING_REPEATS << ", out " << outIn << " in and back" << std::endl;
    }

    std::cout << "Tracking: done, measure how far the robot is from its start mark along the drive direction, "
              << "+ if it's ahead of the mark and - if it's behind, then run "
              << "ekf_calib tracking_repeat <logDir> --closure-in <that distance>" << std::endl;
    std::cout << std::defaultfloat;
    return true;
}

bool tuneSpin(TuningContext& ctx) {
    // fit: wheel heading against IMU heading -> TRACK_WIDTH, PARALLEL_TRACKING_WHEEL_OFFSET, PERPENDICULAR_TRACKING_WHEEL_OFFSET
    // check: the robot back on its start mark after each way -> the IMU heading scale
    const double turnsDeg = 360.0 * TUNING_SPIN_TURNS;
    ImuTurn turn(ctx.imu);
    std::cout << std::fixed << std::setprecision(2);

    // start from rest at the start heading
    if (!holdHeading(ctx, turn, 0.0, TUNING_SETTLE_SEC)) {
        return false;
    }

    // clockwise to TUNING_SPIN_TURNS turns, then hold there by the IMU so the start mark can be checked
    if (!spinTo(ctx, turn, turnsDeg)) {
        return false;
    }
    std::cout << "Spin: clockwise done, the IMU turned " << turn.deg() << " deg of " << turnsDeg
              << ", holding at " << turnsDeg << " deg for " << TUNING_SPIN_HOLD_SEC
              << " s, check the robot against its start mark" << std::endl;
    if (!holdHeading(ctx, turn, turnsDeg, TUNING_SPIN_HOLD_SEC)) {
        return false;
    }
    std::cout << "Spin: hold done, the IMU says " << turn.deg() << " deg" << std::endl;

    // counterclockwise back to 0, then hold again
    if (!spinTo(ctx, turn, 0.0)) {
        return false;
    }
    std::cout << "Spin: counterclockwise done, the IMU is at " << turn.deg() << " deg from the start, holding at 0 deg for "
              << TUNING_SPIN_HOLD_SEC << " s, check the robot against its start mark" << std::endl;
    if (!holdHeading(ctx, turn, 0.0, TUNING_SPIN_HOLD_SEC)) {
        return false;
    }
    std::cout << "Spin: hold done, the IMU says " << turn.deg() << " deg" << std::endl;
    stopDrive(ctx);
    std::cout << std::defaultfloat;
    return true;
}

bool tuneImeSlip(TuningContext& ctx) {
    // fit: IME travel against the tracking wheels and IMU per cycle -> ODOM_EKF_IME_SIGMA_PER_IN, _PER_OMEGA, _PER_ACCEL, _FLOOR
    for (const int mv : TUNING_SLIP_MV) {
        // straight from rest out and back, then an arc with the right side at half voltage out and back
        const int legs[4][2] = {{mv, mv}, {-mv, -mv}, {mv, mv / 2}, {-mv, -mv / 2}};
        for (const auto& leg : legs) {
            if (!driveFor(ctx, 0, 0, TUNING_SETTLE_SEC) ||
                !driveFor(ctx, leg[0], leg[1], TUNING_SLIP_STEP_SEC)) {
                return false;
            }
        }
        std::cout << "IME slip: " << mv << " mV done" << std::endl;
    }
    return driveFor(ctx, 0, 0, TUNING_SETTLE_SEC);
}

bool tuneLatency(TuningContext& ctx) {
    // fit: gap from sending a voltage to the first sample that shows the wheels moving -> EKF_POSE_MAX_AGE_US, EKF_STALE_US
    std::vector<int64_t> gaps;
    for (int step = 0; step < TUNING_LATENCY_STEPS; ++step) {
        // start each step from rest
        if (!driveFor(ctx, 0, 0, TUNING_SETTLE_SEC)) {
            return false;
        }
        const std::optional<SerialLink::Sample> before = ctx.link.latestSample();
        const DriveImes base = before ? driveImes(*before) : DriveImes{};
        if (!base.left && !base.right) {
            std::cout << "Latency: no drive IME reading" << std::endl;
            return false;
        }

        // the wheel reading the step drives back to
        const std::optional<WheelReading> home = parWheel(ctx);
        if (!home) {
            std::cout << "Latency: no parallel wheel reading" << std::endl;
            return false;
        }

        // send the voltage every tick until a newer sample shows either side moved
        const int64_t sentUs = nowUs();
        std::optional<int64_t> gapUs;
        Ticker ticker(MPC_SAMPLE_PERIOD);
        const int maxTicks = static_cast<int>(TUNING_LATENCY_TIMEOUT_SEC / MPC_SAMPLE_PERIOD);
        for (int i = 0; i < maxTicks && !gapUs; ++i) {
            if (ctx.over()) {
                stopDrive(ctx);
                return false;
            }
            driveTank(ctx, TUNING_LATENCY_MV, TUNING_LATENCY_MV);
            ticker.wait();

            const std::optional<SerialLink::Sample> s = ctx.link.latestSample();
            if (s && s->tNanoUs > sentUs && imesMoved(base, driveImes(*s))) {
                gapUs = s->tNanoUs - sentUs;
            }
        }

        // drive a little further, then brake
        if (!driveFor(ctx, TUNING_LATENCY_MV, TUNING_LATENCY_MV, TUNING_LATENCY_DRIVE_SEC) ||
            !brakeFor(ctx, TUNING_LATENCY_BRAKE_SEC)) {
            return false;
        }

        // if the parallel wheel didn't move forward by more than TUNING_LATENCY_MIN_OUT_IN stop
        const std::optional<WheelReading> out = parWheel(ctx);
        const double outIn = (out && out->epoch == home->epoch)
            ? (out->rad - home->rad) * PARALLEL_TRACKING_WHEEL_DIAMETER / 2.0
            : 0.0;
        if (outIn <= TUNING_LATENCY_MIN_OUT_IN) {
            stopDrive(ctx);
            std::cout << "Latency: the parallel wheel moved " << outIn << " in on step " << step + 1
                      << ", check its sign and port in PARALLEL_TRACKING_WHEEL_PORT" << std::endl;
            return false;
        }

        // back until the parallel wheel reads what it did before the step
        if (!driveBackTo(ctx, *home, "Latency")) {
            return false;
        }

        // if the wheels didn't move in time skip the step
        if (!gapUs) {
            std::cout << "Latency: step " << step + 1 << " didn't move in " << TUNING_LATENCY_TIMEOUT_SEC << " s" << std::endl;
            continue;
        }
        gaps.push_back(*gapUs);
        std::cout << "Latency: step " << step + 1 << " moved after " << *gapUs / 1000.0 << " ms" << std::endl;
    }

    if (gaps.empty()) {
        std::cout << "Latency: no step moved the wheels" << std::endl;
        return false;
    }

    // median and worst gap against the EKF's pose age limits
    std::sort(gaps.begin(), gaps.end());
    std::cout << "Latency: " << gaps.size() << " steps, median " << gaps[gaps.size() / 2] / 1000.0 << " ms, max "
              << gaps.back() / 1000.0 << " ms. EKF_POSE_MAX_AGE_US is " << EKF_POSE_MAX_AGE_US / 1000.0
              << " ms, EKF_STALE_US is " << EKF_STALE_US / 1000.0 << " ms. The gap includes the motors starting to turn, "
              << "a sample can't be later than one 10 ms link period" << std::endl;
    return true;
}

bool tuneFwdRevStopGo(TuningContext& ctx) {
    // fit: replay with ekf_sweep -> FULL_EKF_Q_EXTRA_*, it needs LiDAR (ICP) updates in the log and main.cpp doesn't feed them yet
    // ODOM_EKF_ACCEL_SIGMA and ODOM_EKF_ANG_ACCEL_SIGMA are set by editing constants.h and rerunning ekf_sweep
    if (!driveFor(ctx, 0, 0, TUNING_SETTLE_SEC)) {
        return false;
    }

    // fwd_rev: forward and straight back with no settle, the hardest accelerations the drive makes
    for (int i = 0; i < TUNING_REPEATS; ++i) {
        if (!driveFor(ctx, TUNING_DRIVE_MV, TUNING_DRIVE_MV, TUNING_DRIVE_SEC / 2.0) ||
            !driveFor(ctx, -TUNING_DRIVE_MV, -TUNING_DRIVE_MV, TUNING_DRIVE_SEC / 2.0)) {
            return false;
        }
    }
    std::cout << "Fwd/rev: done" << std::endl;
    if (!driveFor(ctx, 0, 0, TUNING_SETTLE_SEC)) {
        return false;
    }

    // stop_go: short drives with hard stops between them, forward then back so the robot stays put
    for (int i = 0; i < 2 * TUNING_REPEATS; ++i) {
        const int mv = (i < TUNING_REPEATS) ? TUNING_DRIVE_MV : -TUNING_DRIVE_MV;
        if (!driveFor(ctx, mv, mv, TUNING_STOP_GO_SEC) || !driveFor(ctx, 0, 0, TUNING_STOP_GO_SEC)) {
            return false;
        }
    }
    std::cout << "Stop/go: done, replay the log with ekf_sweep" << std::endl;
    return true;
}

const TuningRoutine TUNING_ROUTINES[] = {
    {TuningId::IMU_STILL, "ODOM_EKF_IMU_NOISE_DENSITY, ODOM_EKF_IMU_BIAS_SIGMA", &tuneImuStill},
    {TuningId::TRACKING_REPEAT, "ODOM_EKF_TRACKING_SIGMA_*", &tuneTrackingRepeat},
    {TuningId::SPIN, "TRACK_WIDTH, *_TRACKING_WHEEL_OFFSET", &tuneSpin},
    {TuningId::IME_SLIP, "ODOM_EKF_IME_SIGMA_*", &tuneImeSlip},
    {TuningId::LATENCY, "EKF_POSE_MAX_AGE_US, EKF_STALE_US", &tuneLatency},
    {TuningId::FWD_REV_STOP_GO, "FULL_EKF_Q_EXTRA_* (ekf_sweep, needs ICP in the log)", &tuneFwdRevStopGo},
};

const std::size_t TUNING_ROUTINE_COUNT = std::size(TUNING_ROUTINES);

// one routine per TuningId except NONE
static_assert(std::size(TUNING_ROUTINES) + 1 == static_cast<std::size_t>(TuningId::COUNT),
              "TUNING_ROUTINES needs one entry per TuningId");
