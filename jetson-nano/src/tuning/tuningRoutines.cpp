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

#include "config/constants/driveConstants.hpp"
#include "config/constants/odomConstants.hpp"
#include "config/constants/mpcConstants.hpp"
#include "config/constants/ekfConstants.hpp"
#include "config/constants/tuningConstants.hpp"
#include "utils/helpers.hpp"
#include "config/constants/mathConstants.hpp"

void stopDrive(TuningContext& ctx) {
    for (std::size_t j = 0; j < packets::DRIVE_GROUPS; ++j) {
        ctx.link.setGroup(packets::driveSlot(j), packets::GroupMode::STOP, 0);
    }
}

void brakeDrive(TuningContext& ctx) {
    ctx.link.setGroup(ODOM_LEFT_GROUP, packets::GroupMode::VELOCITY, 0.0f);
    ctx.link.setGroup(ODOM_RIGHT_GROUP, packets::GroupMode::VELOCITY, 0.0f);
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
 * @brief Drives at a voltage for a time, then brakes.
 *
 * @param ctx What the routine drives and watches.
 * @param leftMv Left side voltage (mV).
 * @param rightMv Right side voltage (mV).
 * @param seconds How long to drive (s), 0 mV on both sides brakes the whole time.
 * @return bool false if ctx.over() turned true first.
 */
bool driveFor(TuningContext& ctx, int leftMv, int rightMv, double seconds) {
    Ticker ticker(MPC_SAMPLE_PERIOD);
    const int ticks = static_cast<int>(seconds / MPC_SAMPLE_PERIOD);

    // resend the voltage every tick until the time is up, if both sides are 0 mV brake instead
    for (int i = 0; i < ticks; ++i) {
        if (ctx.over()) {
            stopDrive(ctx);
            return false;
        }
        if (leftMv == 0 && rightMv == 0) {
            brakeDrive(ctx);
        }
        else {
            driveTank(ctx, leftMv, rightMv);
        }
        ticker.wait();
    }

    brakeDrive(ctx);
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
 * @brief Time to read the IMU at, TUNING_IMU_READ_LAG_SEC before now so a late report is already in.
 *
 * @return int64_t Nano steady_clock time (us).
 */
int64_t readUs() {
    return nowUs() - static_cast<int64_t>(TUNING_IMU_READ_LAG_SEC * 1e6);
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
    explicit ImuTurn(const HeadingSource& imu) : m_imu(imu), m_lastUs(readUs()) {}

    /**
     * @brief Adds the increment from the last update to TUNING_IMU_READ_LAG_SEC before now.
     *
     * @return bool false if the IMU has had no heading for TUNING_SPIN_IMU_GAP_SEC.
     */
    bool update() {
        const int64_t now = readUs();
        const std::optional<double> step = m_imu.headingIncrement(m_lastUs, now, m_chain);

        // if there's no increment keep the last time so the next update covers the gap
        if (!step) {
            m_fresh = false;
            m_rateDegS = 0.0;
            return static_cast<double>(now - m_lastUs) * 1e-6 < TUNING_SPIN_IMU_GAP_SEC;
        }

        // turn rate from this increment, smoothed by TUNING_SPIN_RATE_ALPHA
        const double dtSec = static_cast<double>(now - m_lastUs) * 1e-6;
        if (dtSec > 0.0) {
            const double rateDegS = *step * DEG_PER_RAD / dtSec;
            m_rateDegS += TUNING_SPIN_RATE_ALPHA * (rateDegS - m_rateDegS);
        }

        m_turnedRad += *step;
        m_lastUs = now;
        m_fresh = true;
        return true;
    }

    /**
     * @brief Heading now, deg() carried forward over TUNING_IMU_READ_LAG_SEC at the smoothed turn rate when fresh.
     *
     * @return double Predicted heading turned since this was made, CW+ (deg), or deg() during an IMU gap.
     */
    double nowDeg() const {
        if (!m_fresh) {
            return deg();
        }
        return deg() + m_rateDegS * TUNING_IMU_READ_LAG_SEC;
    }

    /**
     * @brief Whether the last update() added an increment.
     *
     * @return bool false while the IMU has no heading, deg() is then from before the gap.
     */
    bool fresh() const {
        return m_fresh;
    }

    /**
     * @brief Heading turned since this was made, CW+.
     *
     * @return double Turned (deg).
     */
    double deg() const {
        return m_turnedRad * DEG_PER_RAD;
    }

private:
    const HeadingSource& m_imu; ///< heading increments
    int64_t m_lastUs; ///< end of the last increment added (us)
    double m_turnedRad = 0.0; ///< heading turned so far, CW+ (rad)
    bool m_fresh = false; ///< the last update() added an increment
    double m_rateDegS = 0.0; ///< smoothed turn rate, CW+ (deg/s)
    HeadingSource::Chain m_chain; ///< this turn's last heading answer, so its increments add up exactly
};

/**
 * @brief Brakes the drive for a time while turn keeps adding up the IMU heading.
 *
 * @param ctx What the routine drives and watches.
 * @param turn Heading turned so far.
 * @param seconds How long to brake (s).
 * @return bool false if ctx.over() turned true or the IMU stopped giving a heading.
 */
bool brakeHold(TuningContext& ctx, ImuTurn& turn, double seconds) {
    Ticker ticker(MPC_SAMPLE_PERIOD);
    const int ticks = static_cast<int>(seconds / MPC_SAMPLE_PERIOD);

    for (int i = 0; i < ticks; ++i) {
        if (ctx.over()) {
            stopDrive(ctx);
            return false;
        }
        if (!turn.update()) {
            stopDrive(ctx);
            std::cout << "Spin: the IMU had no heading for " << TUNING_SPIN_IMU_GAP_SEC << " s" << std::endl;
            return false;
        }
        brakeDrive(ctx);
        ticker.wait();
    }
    return true;
}

/**
 * @brief A straight leg's voltage some ticks after it started, ramped up from 0 over TUNING_STRAIGHT_RAMP_SEC.
 *
 * @param mv Voltage after the ramp (mV).
 * @param tick Ticks of MPC_SAMPLE_PERIOD since the leg started.
 * @return int Voltage for this tick (mV).
 */
int rampedMv(int mv, int tick) {
    const double share = std::min(1.0, (tick + 1) * MPC_SAMPLE_PERIOD / TUNING_STRAIGHT_RAMP_SEC);
    return static_cast<int>(mv * share);
}

/**
 * @brief Drives both sides at one voltage, steering by the IMU to keep a heading.
 *
 * @param ctx What the routine drives.
 * @param turn Heading turned so far, updated by the caller this tick.
 * @param holdDeg Heading to keep, in turn's frame, CW+ (deg).
 * @param mv Voltage of both sides before steering (mV).
 */
void driveStraight(TuningContext& ctx, const ImuTurn& turn, double holdDeg, int mv) {
    // left more turns clockwise, so a heading short of holdDeg adds to the left side, clamped to TUNING_STRAIGHT_MAX_MV
    const double steerMv = std::clamp((holdDeg - turn.nowDeg()) * TUNING_STRAIGHT_KP,
                                      -static_cast<double>(TUNING_STRAIGHT_MAX_MV),
                                      static_cast<double>(TUNING_STRAIGHT_MAX_MV));
    driveTank(ctx, static_cast<int>(mv + steerMv), static_cast<int>(mv - steerMv));
}

/**
 * @brief Drives for a time while turn keeps adding up the IMU heading, then brakes. Equal voltages on both sides
 * drive straight, holding a heading.
 *
 * @param ctx What the routine drives and watches.
 * @param turn Heading turned so far.
 * @param leftMv Left side voltage (mV).
 * @param rightMv Right side voltage (mV).
 * @param seconds How long to drive (s), 0 mV on both sides brakes the whole time.
 * @param holdDeg Heading a straight leg keeps, in turn's frame, CW+ (deg), the heading at the start if left out.
 * @param ramp Whether a straight leg ramps its voltage up over TUNING_STRAIGHT_RAMP_SEC, false starts at full voltage.
 * @return bool false if ctx.over() turned true or the IMU stopped giving a heading.
 */
bool driveImu(TuningContext& ctx, ImuTurn& turn, int leftMv, int rightMv, double seconds,
              std::optional<double> holdDeg = std::nullopt, bool ramp = true) {
    Ticker ticker(MPC_SAMPLE_PERIOD);
    const int ticks = static_cast<int>(seconds / MPC_SAMPLE_PERIOD);
    const double keepDeg = holdDeg.value_or(turn.deg());

    for (int i = 0; i < ticks; ++i) {
        if (ctx.over()) {
            stopDrive(ctx);
            return false;
        }
        if (!turn.update()) {
            stopDrive(ctx);
            std::cout << "Tuning: the IMU had no heading for " << TUNING_SPIN_IMU_GAP_SEC << " s" << std::endl;
            return false;
        }

        // if both sides are 0 mV brake, if they're equal drive straight ramping up, otherwise drive them as given
        if (leftMv == 0 && rightMv == 0) {
            brakeDrive(ctx);
        }
        else if (leftMv == rightMv) {
            driveStraight(ctx, turn, keepDeg, ramp ? rampedMv(leftMv, i) : leftMv);
        }
        else {
            driveTank(ctx, leftMv, rightMv);
        }
        ticker.wait();
    }

    brakeDrive(ctx);
    return true;
}

/**
 * @brief Drives straight holding a heading while the voltage falls linearly from mv to 0 over seconds, then brakes.
 *
 * @param ctx What the routine drives and watches.
 * @param turn Heading turned so far.
 * @param holdDeg Heading to keep, in turn's frame, CW+ (deg).
 * @param mv Voltage at the start of the ramp (mV), negative drives backwards.
 * @param seconds How long the ramp takes (s).
 * @return bool false if ctx.over() turned true or the IMU stopped giving a heading.
 */
bool rampDownImu(TuningContext& ctx, ImuTurn& turn, double holdDeg, int mv, double seconds) {
    Ticker ticker(MPC_SAMPLE_PERIOD);
    const int ticks = std::max(1, static_cast<int>(seconds / MPC_SAMPLE_PERIOD));

    for (int i = 0; i < ticks; ++i) {
        if (ctx.over()) {
            stopDrive(ctx);
            return false;
        }
        if (!turn.update()) {
            stopDrive(ctx);
            std::cout << "Tuning: the IMU had no heading for " << TUNING_SPIN_IMU_GAP_SEC << " s" << std::endl;
            return false;
        }
        driveStraight(ctx, turn, holdDeg, mv * (ticks - i) / ticks);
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
            std::cout << "Spin: the IMU had no heading for " << TUNING_SPIN_IMU_GAP_SEC << " s" << std::endl;
            return false;
        }

        // if the IMU has no heading right now brake and wait for it
        if (!turn.fresh()) {
            brakeDrive(ctx);
            ticker.wait();
            continue;
        }

        // if the IMU turns the other way by more than TUNING_SPIN_SLOW_DEG stop
        if ((turn.deg() - startDeg) * dir < -TUNING_SPIN_SLOW_DEG) {
            stopDrive(ctx);
            std::cout << "Spin: the IMU turned the wrong way, check the drive port signs in LEFT_DRIVE_WHEEL_PORTS and RIGHT_DRIVE_WHEEL_PORTS" << std::endl;
            return false;
        }

        // if the predicted heading now is within TUNING_SPIN_STOP_LEAD_DEG of the target brake, it slides the rest
        const double remainingDeg = (targetDeg - turn.nowDeg()) * dir;
        if (remainingDeg <= TUNING_SPIN_STOP_LEAD_DEG) {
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
 * @brief Drives backward until the parallel tracking wheel is TUNING_BACK_STOP_LEAD_IN from a reading, slowing for the last
 * TUNING_TRACKING_SLOW_IN, then brakes for TUNING_BACK_BRAKE_SEC. Steers by the IMU to keep a heading.
 *
 * @param ctx What the routine drives and watches.
 * @param turn Heading turned so far.
 * @param holdDeg Heading to keep, in turn's frame, CW+ (deg).
 * @param start Wheel reading to drive back to.
 * @param routine Routine name its messages start with, such as "Tracking".
 * @return bool false if ctx.over() turned true, the wheel reading or the IMU heading was lost or it took longer than
 * TUNING_TRACKING_TIMEOUT_SEC.
 */
bool driveBackTo(TuningContext& ctx, ImuTurn& turn, double holdDeg, const WheelReading& start, const char* routine) {
    Ticker ticker(MPC_SAMPLE_PERIOD);
    const int maxTicks = static_cast<int>(TUNING_TRACKING_TIMEOUT_SEC / MPC_SAMPLE_PERIOD);

    for (int i = 0; i < maxTicks; ++i) {
        if (ctx.over()) {
            stopDrive(ctx);
            return false;
        }
        if (!turn.update()) {
            stopDrive(ctx);
            std::cout << routine << ": the IMU had no heading for " << TUNING_SPIN_IMU_GAP_SEC << " s" << std::endl;
            return false;
        }

        // if the wheel reading is gone or restarted stop
        const std::optional<WheelReading> now = parWheel(ctx);
        if (!now || now->epoch != start.epoch) {
            stopDrive(ctx);
            std::cout << routine << ": lost the parallel wheel reading" << std::endl;
            return false;
        }

        // if the wheel is within TUNING_BACK_STOP_LEAD_IN of the start reading brake for TUNING_BACK_BRAKE_SEC
        const double aheadIn = (now->rad - start.rad) * PARALLEL_TRACKING_WHEEL_DIAMETER / 2.0;
        if (aheadIn <= TUNING_BACK_STOP_LEAD_IN) {
            return brakeHold(ctx, turn, TUNING_BACK_BRAKE_SEC);
        }

        // full voltage until TUNING_TRACKING_SLOW_IN from the start reading, then slow, ramping up at the start
        int mv;
        if (aheadIn > TUNING_TRACKING_SLOW_IN) {
            mv = TUNING_DRIVE_MV;
        }
        else {
            mv = TUNING_TRACKING_SLOW_MV;
        }
        driveStraight(ctx, turn, holdDeg, -std::min(mv, rampedMv(TUNING_DRIVE_MV, i)));
        ticker.wait();
    }

    stopDrive(ctx);
    std::cout << routine << ": driving back took longer than " << TUNING_TRACKING_TIMEOUT_SEC << " s" << std::endl;
    return false;
}

/**
 * @brief Turns in place to a heading by the IMU, then brakes.
 *
 * Turns at TUNING_FACE_KP per degree off, between TUNING_FACE_MIN_MV and TUNING_FACE_MAX_MV, until the predicted heading
 * is within TUNING_FACE_TOL_DEG. If it isn't there after TUNING_FACE_TIMEOUT_SEC it brakes and says so.
 *
 * @param ctx What the routine drives and watches.
 * @param turn Heading turned so far.
 * @param targetDeg Heading to face, in turn's frame, CW+ (deg).
 * @param routine Routine name its messages start with, such as "IME slip".
 * @return bool false if ctx.over() turned true or the IMU stopped giving a heading.
 */
bool faceHeading(TuningContext& ctx, ImuTurn& turn, double targetDeg, const char* routine) {
    Ticker ticker(MPC_SAMPLE_PERIOD);
    const int maxTicks = static_cast<int>(TUNING_FACE_TIMEOUT_SEC / MPC_SAMPLE_PERIOD);

    for (int i = 0; i < maxTicks; ++i) {
        if (ctx.over()) {
            stopDrive(ctx);
            return false;
        }
        if (!turn.update()) {
            stopDrive(ctx);
            std::cout << routine << ": the IMU had no heading for " << TUNING_SPIN_IMU_GAP_SEC << " s" << std::endl;
            return false;
        }

        // if the predicted heading is within TUNING_FACE_TOL_DEG of the target brake and stop
        const double errDeg = targetDeg - turn.nowDeg();
        if (std::abs(errDeg) <= TUNING_FACE_TOL_DEG) {
            brakeDrive(ctx);
            return true;
        }

        // voltage from how far off it is, a + error turns clockwise, left forward turns clockwise
        const double mv = std::clamp(std::abs(errDeg) * TUNING_FACE_KP, static_cast<double>(TUNING_FACE_MIN_MV),
                                     static_cast<double>(TUNING_FACE_MAX_MV));
        const int signedMv = static_cast<int>(errDeg > 0.0 ? mv : -mv);
        driveTank(ctx, signedMv, -signedMv);
        ticker.wait();
    }

    brakeDrive(ctx);
    std::cerr << routine << ": WARNING - didn't turn back to " << targetDeg << " deg in " << TUNING_FACE_TIMEOUT_SEC
              << " s, continuing" << std::endl;
    return true;
}

/**
 * @brief Drives at full voltage from the first tick until the parallel tracking wheel reaches a distance from a reading
 * or a time is up, then brakes. Equal voltages drive straight, holding a heading.
 *
 * The voltage ramps down to 0 over rampSec before the brake, starting early enough from the wheel's speed and
 * MPC_MOTOR_A that the wheel ends near the distance. Once the ramp starts it always finishes, the wheel can end a
 * little past the distance.
 *
 * @param ctx What the routine drives and watches.
 * @param turn Heading turned so far.
 * @param leftMv Left side voltage (mV).
 * @param rightMv Right side voltage (mV).
 * @param seconds Longest it drives (s).
 * @param holdDeg Heading a straight leg keeps, in turn's frame, CW+ (deg).
 * @param from Wheel reading the distance is counted from.
 * @param stopIn Distance from from to stop at, + forward (in). The leg stops once the wheel gets there moving the
 * way the voltages drive.
 * @param rampSec How long the voltage ramps down to 0 before the brake (s).
 * @param routine Name printed with the messages.
 * @return bool false if ctx.over() turned true, the IMU stopped giving a heading or the wheel reading was lost.
 */
bool driveWheelTo(TuningContext& ctx, ImuTurn& turn, int leftMv, int rightMv, double seconds, double holdDeg,
                  const WheelReading& from, double stopIn, double rampSec, const char* routine) {
    Ticker ticker(MPC_SAMPLE_PERIOD);
    const int ticks = static_cast<int>(seconds / MPC_SAMPLE_PERIOD);

    const int rampTicks = std::max(1, static_cast<int>(rampSec / MPC_SAMPLE_PERIOD));

    // + if the voltages drive forward, - if backward
    double dir;
    if (leftMv + rightMv >= 0) {
        dir = 1.0;
    }
    else {
        dir = -1.0;
    }

    // wheel travel over the last SPEED_TICKS ticks for its speed, the wheel only updates every other tick
    constexpr int SPEED_TICKS = 4;
    std::vector<double> travelHistory;
    // tick the ramp down started, -1 before it starts
    int rampStart = -1;

    for (int i = 0; i < ticks; ++i) {
        if (ctx.over()) {
            stopDrive(ctx);
            return false;
        }
        if (!turn.update()) {
            stopDrive(ctx);
            std::cout << routine << ": the IMU had no heading for " << TUNING_SPIN_IMU_GAP_SEC << " s" << std::endl;
            return false;
        }

        // if the wheel reading is gone or restarted stop
        const std::optional<WheelReading> now = parWheel(ctx);
        if (!now || now->epoch != from.epoch) {
            stopDrive(ctx);
            std::cout << routine << ": lost the parallel wheel reading" << std::endl;
            return false;
        }

        // wheel travel from from and its speed over the last SPEED_TICKS ticks, + forward (in, in/s)
        const double travelIn = (now->rad - from.rad) * PARALLEL_TRACKING_WHEEL_DIAMETER / 2.0;
        travelHistory.push_back(travelIn);
        double speedInS = 0.0;
        if (travelHistory.size() > SPEED_TICKS) {
            speedInS = (travelIn - travelHistory[travelHistory.size() - 1 - SPEED_TICKS]) /
                       (SPEED_TICKS * MPC_SAMPLE_PERIOD);
        }

        // if the wheel reached stopIn before the ramp down started stop driving, once started the ramp runs to the end
        if (rampStart < 0 && (travelIn - stopIn) * dir >= 0.0) {
            break;
        }

        // if the wheel would reach stopIn while ramping down or the time is nearly up start the ramp down
        // the distance counted for the ramp is half the ramp plus the motor time constant at this speed
        const double rampIn = speedInS * (rampSec / 2.0 + 1.0 / MPC_MOTOR_A);
        if (rampStart < 0 && ((travelIn + rampIn - stopIn) * dir >= 0.0 || i >= ticks - rampTicks)) {
            rampStart = i;
        }

        // full voltage until the ramp down, then down to 0 over rampTicks
        double share = 1.0;
        if (rampStart >= 0) {
            share = 1.0 - static_cast<double>(i - rampStart) / rampTicks;
            if (share <= 0.0) {
                break;
            }
        }
        const int left = static_cast<int>(leftMv * share);
        const int right = static_cast<int>(rightMv * share);

        // if both sides are equal drive straight, otherwise drive them as given
        if (left == right) {
            driveStraight(ctx, turn, holdDeg, left);
        }
        else {
            driveTank(ctx, left, right);
        }
        ticker.wait();
    }

    brakeDrive(ctx);
    return true;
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
    // prints the time left every minute
    double leftSec = TUNING_IMU_STILL_SEC;
    while (leftSec > 0.0) {
        std::cout << "IMU still: " << std::ceil(leftSec / 60.0) << " min left, keep the robot still" << std::endl;
        const double chunkSec = std::min(leftSec, 60.0);
        if (!driveFor(ctx, 0, 0, chunkSec)) {
            return false;
        }
        leftSec -= chunkSec;
    }
    return true;
}

bool tuneTrackingRepeat(TuningContext& ctx) {
    // fit: how far the robot ends from its start mark after driving back to the wheel's start reading,
    // against the wheel travel -> ODOM_EKF_TRACKING_SIGMA_PER_IN, still jitter -> ODOM_EKF_TRACKING_SIGMA_FLOOR
    std::cout << std::fixed << std::setprecision(2);

    // start from rest, braked, every leg keeps the heading from here
    ImuTurn turn(ctx.imu);
    if (!driveImu(ctx, turn, 0, 0, TUNING_SETTLE_SEC)) {
        return false;
    }
    const double holdDeg = turn.deg();

    // the wheel reading every back leg returns to
    const std::optional<WheelReading> start = parWheel(ctx);
    if (!start) {
        std::cout << "Tracking: no parallel wheel reading" << std::endl;
        return false;
    }

    for (int leg = 1; leg <= TUNING_REPEATS; ++leg) {
        // forward for TUNING_DRIVE_SEC, ramp down over TUNING_TRACKING_STOP_SEC, then settle braked
        if (!driveImu(ctx, turn, TUNING_DRIVE_MV, TUNING_DRIVE_MV, TUNING_DRIVE_SEC, holdDeg) ||
            !rampDownImu(ctx, turn, holdDeg, TUNING_DRIVE_MV, TUNING_TRACKING_STOP_SEC) ||
            !driveImu(ctx, turn, 0, 0, TUNING_SETTLE_SEC)) {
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
        if (!driveBackTo(ctx, turn, holdDeg, *start, "Tracking") || !driveImu(ctx, turn, 0, 0, TUNING_SETTLE_SEC)) {
            return false;
        }

        // where the wheel stopped against its start reading, - is past it, and how far the heading is off
        const std::optional<WheelReading> back = parWheel(ctx);
        if (!back || back->epoch != start->epoch) {
            std::cout << "Tracking: lost the parallel wheel reading" << std::endl;
            return false;
        }
        const double endIn = (back->rad - start->rad) * PARALLEL_TRACKING_WHEEL_DIAMETER / 2.0;
        std::cout << "Tracking: leg " << leg << " of " << TUNING_REPEATS << ", out " << outIn << " in and back, stopped "
                  << endIn << " in from the start reading (- past it), heading " << turn.deg() - holdDeg
                  << " deg off (+ clockwise)" << std::endl;
    }

    std::cout << "Tracking: done, measure how far the robot is from its start mark along the drive direction, "
              << "+ if it's ahead of the mark and - if it's behind, then run "
              << "tune fit tracking_repeat <that distance>" << std::endl;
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
    if (!brakeHold(ctx, turn, TUNING_SETTLE_SEC)) {
        return false;
    }

    // clockwise to TUNING_SPIN_TURNS turns, then brake there so the start mark can be checked
    if (!spinTo(ctx, turn, turnsDeg)) {
        return false;
    }
    if (!brakeHold(ctx, turn, TUNING_SPIN_HOLD_SEC)) {
        return false;
    }
    std::cout << "Spin: clockwise done, the IMU says " << turn.deg() << " deg, " << turn.deg() - turnsDeg
              << " deg from the start mark (+ past it), check the robot against the mark" << std::endl;

    // counterclockwise back to 0, then brake again
    if (!spinTo(ctx, turn, 0.0)) {
        return false;
    }
    if (!brakeHold(ctx, turn, TUNING_SPIN_HOLD_SEC)) {
        return false;
    }
    std::cout << "Spin: counterclockwise done, the IMU says " << turn.deg()
              << " deg from the start mark (- past it), check the robot against the mark" << std::endl;
    stopDrive(ctx);
    std::cout << std::defaultfloat;
    return true;
}

bool tuneImeSlip(TuningContext& ctx) {
    // fit: IME travel against the tracking wheels and IMU per cycle -> ODOM_EKF_IME_SIGMA_PER_IN, _PER_OMEGA, _PER_ACCEL, _FLOOR
    // every leg starts at full voltage and ramps down before it brakes, settles brake
    // straight legs keep the heading from the start, each pair turns back to it first
    ImuTurn turn(ctx.imu);
    if (!driveImu(ctx, turn, 0, 0, TUNING_SETTLE_SEC)) {
        return false;
    }
    const double holdDeg = turn.deg();

    for (const int mv : TUNING_SLIP_MV) {
        // straight out and back, then an arc with the right side at half voltage out and back
        const int pairs[2][2] = {{mv, mv}, {mv, mv / 2}};
        for (const auto& pair : pairs) {
            if (!faceHeading(ctx, turn, holdDeg, "IME slip") || !driveImu(ctx, turn, 0, 0, TUNING_SETTLE_SEC)) {
                return false;
            }

            // the wheel reading this pair starts from
            const std::optional<WheelReading> start = parWheel(ctx);
            if (!start) {
                std::cout << "IME slip: no parallel wheel reading" << std::endl;
                return false;
            }

            // out until the wheel moved TUNING_SLIP_MAX_IN or TUNING_SLIP_STEP_SEC is up, then back to the start reading
            if (!driveWheelTo(ctx, turn, pair[0], pair[1], TUNING_SLIP_STEP_SEC, holdDeg, *start, TUNING_SLIP_MAX_IN,
                              TUNING_SLIP_STOP_SEC, "IME slip") ||
                !driveImu(ctx, turn, 0, 0, TUNING_SETTLE_SEC) ||
                !driveWheelTo(ctx, turn, -pair[0], -pair[1], 2.0 * TUNING_SLIP_STEP_SEC, holdDeg, *start, 0.0,
                              TUNING_SLIP_STOP_SEC, "IME slip")) {
                return false;
            }
        }
        std::cout << "IME slip: " << mv << " mV done" << std::endl;
    }
    return driveImu(ctx, turn, 0, 0, TUNING_SETTLE_SEC);
}

bool tuneMotorStep(TuningContext& ctx) {
    // fit: wheel speed against the logged command voltages -> MPC_MOTOR_A, MPC_MOTOR_B, MPC_MOTOR_FRICTION_V
    // every leg is a straight voltage step from rest, out and back, steering the same amount up and down on each side
    ImuTurn turn(ctx.imu);
    if (!driveImu(ctx, turn, 0, 0, TUNING_SETTLE_SEC)) {
        return false;
    }
    const double holdDeg = turn.deg();

    for (const int mv : TUNING_MOTOR_STEP_MV) {
        if (!faceHeading(ctx, turn, holdDeg, "Motor step") || !driveImu(ctx, turn, 0, 0, TUNING_SETTLE_SEC)) {
            return false;
        }

        // the wheel reading this step starts from
        const std::optional<WheelReading> start = parWheel(ctx);
        if (!start) {
            std::cout << "Motor step: no parallel wheel reading" << std::endl;
            return false;
        }

        // out until the wheel moved TUNING_MOTOR_STEP_MAX_IN or TUNING_MOTOR_STEP_SEC is up, then back to the start reading
        if (!driveWheelTo(ctx, turn, mv, mv, TUNING_MOTOR_STEP_SEC, holdDeg, *start, TUNING_MOTOR_STEP_MAX_IN,
                          TUNING_MOTOR_STEP_STOP_SEC, "Motor step") ||
            !driveImu(ctx, turn, 0, 0, TUNING_SETTLE_SEC) ||
            !driveWheelTo(ctx, turn, -mv, -mv, 2.0 * TUNING_MOTOR_STEP_SEC, holdDeg, *start, 0.0,
                          TUNING_MOTOR_STEP_STOP_SEC, "Motor step")) {
            return false;
        }
        std::cout << "Motor step: " << mv << " mV done" << std::endl;
    }
    return driveImu(ctx, turn, 0, 0, TUNING_SETTLE_SEC);
}

bool tuneLatency(TuningContext& ctx) {
    // fit: gap from sending a voltage to the first sample that shows the wheels moving -> EKF_POSE_MAX_AGE_US, EKF_STALE_US
    std::vector<int64_t> gaps;
    // every step keeps the heading the robot starts at
    ImuTurn turn(ctx.imu);
    std::optional<double> holdDeg;
    for (int step = 0; step < TUNING_LATENCY_STEPS; ++step) {
        // start each step from rest, braked
        if (!driveImu(ctx, turn, 0, 0, TUNING_SETTLE_SEC)) {
            return false;
        }
        if (!holdDeg) {
            holdDeg = turn.deg();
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
            if (!turn.update()) {
                stopDrive(ctx);
                std::cout << "Latency: the IMU had no heading for " << TUNING_SPIN_IMU_GAP_SEC << " s" << std::endl;
                return false;
            }
            driveStraight(ctx, turn, *holdDeg, TUNING_LATENCY_MV);
            ticker.wait();

            const std::optional<SerialLink::Sample> s = ctx.link.latestSample();
            if (s && s->tNanoUs > sentUs && imesMoved(base, driveImes(*s))) {
                gapUs = s->tNanoUs - sentUs;
            }
        }

        // drive a little further, then brake
        if (!driveImu(ctx, turn, TUNING_LATENCY_MV, TUNING_LATENCY_MV, TUNING_LATENCY_DRIVE_SEC, holdDeg, false) ||
            !driveImu(ctx, turn, 0, 0, TUNING_LATENCY_BRAKE_SEC)) {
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
        if (!driveBackTo(ctx, turn, *holdDeg, *home, "Latency")) {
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
    // fit: replay with ekf_sweep -> FULL_EKF_Q_EXTRA_*, it needs LiDAR (ICP) updates in the log, so run it with the LiDAR on
    // ODOM_EKF_ACCEL_SIGMA and ODOM_EKF_ANG_ACCEL_SIGMA are set by editing odomConstants.hpp and rerunning ekf_sweep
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
    {TuningId::MOTOR_STEP, "MPC_MOTOR_A, MPC_MOTOR_B, MPC_MOTOR_FRICTION_V (command.csv)", &tuneMotorStep},
};

const std::size_t TUNING_ROUTINE_COUNT = std::size(TUNING_ROUTINES);

// one routine per TuningId except NONE
static_assert(std::size(TUNING_ROUTINES) + 1 == static_cast<std::size_t>(TuningId::COUNT),
              "TUNING_ROUTINES needs one entry per TuningId");
