#include "motion/pathFollower.hpp"
#include "config/constants.h"
#include "config/robotDrive.hpp"
#include "utils/mathHelpers.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <utility>
#include <vector>

PathFollower::PathFollower(MotionController& controller, SerialLink& link, PoseSource poseSource)
     : m_controller(controller), m_link(link), m_poseSource(std::move(poseSource)) {}

void PathFollower::startMove() {
    // if the drive is stopped, reset fully, otherwise keep the last command so the controller starts from it
    if (m_driveStopped) {
        m_controller.reset();
    }
    else {
        m_controller.startPath();
    }
}

void PathFollower::setPath(const ALS_Path& path, PathFlag flag) {
    m_mode = Mode::PATH;
    this->flag = flag;
    m_path = &path;
    m_currentSampleIdx = 0;
    m_isFinished = false;
    m_settling = false;
    m_trackSqSum = 0.0;
    m_trackMax = 0.0;
    m_trackCount = 0;
    if (m_path->isValid()) {
        m_distanceFromEnd = m_path->getTotalLength();
    }
    startMove();
}

PathFollower::StraightStart PathFollower::loadStraight(double fromX, double fromY, double toX, double toY, bool reverse) {
    // start, middle and end of the line
    const std::vector<Waypoint> points = {
        {fromX, fromY, 0.0},
        {0.5 * (fromX + toX), 0.5 * (fromY + toY), 0.0},
        {toX, toY, 0.0}};
    // a line that doesn't build is too short for the sample spacing (or zero long)
    if (!m_straightPath.buildFromPoints(points, AUTON_STRAIGHT_SPACING_IN) || !m_straightPath.isValid()) {
        return StraightStart::BAD_DISTANCE;
    }
    setPath(m_straightPath, reverse ? PathFlag::REVERSE : PathFlag::FORWARDS);
    return StraightStart::STARTED;
}

PathFollower::StraightStart PathFollower::setStraightRelative(double distanceIn) {
    if (!std::isfinite(distanceIn)) {
        return StraightStart::BAD_TARGET;
    }
    // 0 gives duplicate points, which never build
    if (distanceIn == 0.0) {
        return StraightStart::BAD_DISTANCE;
    }
    const std::optional<Pose> pose = m_poseSource();
    if (!pose) {
        return StraightStart::NO_POSE;
    }
    // the robot faces (sin theta, cos theta) in the field frame, 0 along +y. a negative distance puts the end behind it,
    // so it backs along the line
    const double toX = pose->x + distanceIn * std::sin(pose->theta);
    const double toY = pose->y + distanceIn * std::cos(pose->theta);
    return loadStraight(pose->x, pose->y, toX, toY, distanceIn < 0.0);
}

PathFollower::StraightStart PathFollower::setStraightAbsolute(double xIn, double yIn, bool forwards) {
    if (!std::isfinite(xIn) || !std::isfinite(yIn)) {
        return StraightStart::BAD_TARGET;
    }
    const std::optional<Pose> pose = m_poseSource();
    if (!pose) {
        return StraightStart::NO_POSE;
    }
    // from where the robot is now to the point, front first or backing
    return loadStraight(pose->x, pose->y, xIn, yIn, !forwards);
}

bool PathFollower::setTurn(double targetTheta) {
    const std::optional<Pose> pose = m_poseSource();
    if (!pose) {
        return false;
    }
    m_mode = Mode::TURN;
    m_isFinished = false;
    m_settling = false;
    m_turnStart = *pose;
    m_turnTarget = targetTheta;
    const double angle = utils::wrapAngle(targetTheta - pose->theta);
    m_turnTotal = std::abs(angle);
    m_turnProfile = TurnProfile(angle, AUTON_TURN_OMEGA_MAX, AUTON_TURN_ALPHA_MAX);
    m_lastTurnTheta = pose->theta;
    m_turnStartUs = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    m_lastTurnUs = 0;
    m_turnRate = 0.0;
    m_turnPausedAtUs = 0;
    startMove();
    return true;
}

bool PathFollower::setTurnBy(double deltaTheta) {
    const std::optional<Pose> pose = m_poseSource();
    if (!pose) {
        return false;
    }
    return setTurn(pose->theta + deltaTheta);
}

void PathFollower::stop() {
    for (std::size_t j = 0; j < packets::DRIVE_GROUPS; j++) {
        m_link.setGroup(packets::driveSlot(j), packets::GroupMode::STOP, 0);
    }

    // the next setPath() does a full reset
    m_driveStopped = true;
}

bool PathFollower::isTurn() const {
    return m_mode == Mode::TURN;
}

double PathFollower::progress() const {
    if (m_mode == Mode::TURN) {
        return m_isFinished ? m_turnTotal : std::max(0.0, m_turnTotal - remaining());
    }
    if (!m_path || m_path->getSamples().empty()) {
        return 0.0;
    }
    if (m_isFinished) {
        return m_path->getTotalLength();
    }
    const std::vector<Sample>& samples = m_path->getSamples();
    return samples[std::min(m_currentSampleIdx, samples.size() - 1)].s;
}

double PathFollower::remaining() const {
    if (m_isFinished) {
        return 0.0;
    }
    if (m_mode == Mode::TURN) {
        return std::abs(utils::wrapAngle(m_turnTarget - m_lastTurnTheta));
    }
    return m_path ? std::max(0.0, m_distanceFromEnd) : 0.0;
}

void PathFollower::stopAndReset() {
    stop();
    m_controller.reset();
}

bool PathFollower::readState(Pose& pose, DriveState& drive, int64_t& nowUs) {
    // measurements from the brain. without a live link there's nothing to control with
    const std::optional<SerialLink::Sample> sample = m_link.latestSample();
    if (!sample || !m_link.linkUp() || sample->omegaRadS.size() < packets::DRIVE_GROUPS) {
        stopAndReset();
        return false;
    }
    // the brain stopped the drive on its own (watchdog or restart), so the controller's last output wasn't applied
    if (sample->status & (packets::status::WATCHDOG | packets::status::BOOTED)) {
        m_controller.reset();
    }

    const std::optional<Pose> latest = m_poseSource();
    if (!latest) {
        stopAndReset();
        return false;
    }
    // omegaRadS is at the motor output shaft, controllers work at the wheel, each group with its own gearing
    nowUs = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    for (std::size_t j = 0; j < packets::DRIVE_GROUPS; j++) {
        drive.omega[j] = sample->omegaRadS[packets::driveSlot(j)] * driveGearRatio(j);
    }
    drive.batteryVolts = sample->batteryMv / 1000.0;
    drive.age = (nowUs - sample->tNanoUs) / 1e6;
    // the wheel speeds are from the brain's last state and the command applies a little after this step,
    // so the controller works from where the robot will be then
    pose = *latest;
    m_measuredPose = *latest;
    m_controller.predict(pose, drive);
    return true;
}

void PathFollower::sendCommand(const DriveCommand& command) {
    const packets::GroupMode mode = command.input == ControlMode::INPUT_VOLTAGE ? packets::GroupMode::VOLTAGE : packets::GroupMode::VELOCITY;
    for (std::size_t j = 0; j < packets::DRIVE_GROUPS; j++) {
        m_link.setGroup(packets::driveSlot(j), mode, static_cast<float>(command.value[j]));
    }

    // the drive is running a command again
    m_driveStopped = false;
}

bool PathFollower::step() {
    if (m_mode == Mode::TURN) {
        return stepTurn();
    }

    if (m_isFinished || !m_path || !m_path->isValid() || m_path->getSamples().empty()) {
        stop();
        return true;
    }

    Pose currentPose{0.0, 0.0, 0.0};
    DriveState drive;
    int64_t nowUs = 0;
    if (!readState(currentPose, drive, nowUs)) {
        return false;
    }

    // only search a short way ahead
    const std::vector<Sample>& samples = m_path->getSamples();
    const double searchLimit = samples[std::min(m_currentSampleIdx, samples.size() - 1)].s + PATH_SEARCH_AHEAD;
    std::size_t searchEnd = m_currentSampleIdx;
    while (searchEnd < samples.size() && samples[searchEnd].s <= searchLimit) {
        searchEnd++;
    }
    m_currentSampleIdx = m_path->findClosestSampleIndex({currentPose.x, currentPose.y}, m_currentSampleIdx, searchEnd);

    if (m_currentSampleIdx >= m_path->getSamples().size()) {
        std::fprintf(stderr, "[PF-ERROR] m_currentSampleIdx (%zu) is out of bounds (size %zu)!\n", m_currentSampleIdx, m_path->getSamples().size());
        stop();
        m_isFinished = true;
        return true;
    }

    Sample targetSample = m_path->getSamples()[m_currentSampleIdx];
    m_distanceFromEnd = m_path->getTotalLength() - targetSample.s;

    // sideways distance from the closest sample's tangent line, for the path's rms and max
    if (!m_settling) {
        const double offPath = std::abs((currentPose.x - targetSample.x) * std::cos(targetSample.heading) -
                                        (currentPose.y - targetSample.y) * std::sin(targetSample.heading));
        m_trackSqSum += offPath * offPath;
        m_trackMax = std::max(m_trackMax, offPath);
        m_trackCount++;
    }

    // if the end is reached, or the robot stopped within PATH_SETTLE_STALL_IN of it, turn in place to the end heading
    // the robot can drift back past END_TOLERANCE while it does
    const double wheelSpeed = 0.5 * (std::abs(drive.omega[0]) + std::abs(drive.omega[1]));
    const bool stalledNearEnd = m_distanceFromEnd < PATH_SETTLE_STALL_IN && wheelSpeed < PATH_SETTLE_STALL_RAD_S;
    if ((m_distanceFromEnd < END_TOLERANCE || stalledNearEnd) && !m_settling) {
        const Sample& end = samples.back();
        const double endTheta = flag == PathFlag::REVERSE ? utils::wrapAngle(end.heading + M_PI) : end.heading;
        m_settling = true;
        // hold where the robot is, not the end point, a robot off to the side can't reach the end point by turning
        m_settleTarget = Pose{currentPose.x, currentPose.y, endTheta};
        m_settleStartUs = nowUs;
        m_settlePushStartUs = nowUs;
        m_settlePushSign = 0.0;
        m_settleCoasting = false;
        m_lastTurnUs = 0;
        m_turnRate = 0.0;
        m_controller.startPath();
    }
    if (m_settling) {
        return stepSettle(currentPose, drive, nowUs);
    }

    sendCommand(m_controller.compute(currentPose, drive, *m_path, m_currentSampleIdx, flag));
    return false;
}

void PathFollower::updateTurnRate(double theta, int64_t nowUs) {
    // turn rate from the heading change since the last step
    if (m_lastTurnUs != 0 && nowUs > m_lastTurnUs) {
        m_turnRate = utils::wrapAngle(theta - m_lastTurnTheta) / ((nowUs - m_lastTurnUs) / 1e6);
    }
    m_lastTurnTheta = theta;
    m_lastTurnUs = nowUs;
}

void PathFollower::printPathResult(const Pose& pose, double headingError, int64_t nowUs) const {
    const Sample& end = m_path->getSamples().back();
    const double rms = m_trackCount > 0 ? std::sqrt(m_trackSqSum / m_trackCount) : 0.0;
    std::fprintf(stderr, "[PATH] off path rms %.2f max %.2f in, ends %.2f in from the end point and %.1f deg from the end heading, settled in %.2f s\n",
                 rms, m_trackMax, std::hypot(pose.x - end.x, pose.y - end.y), -headingError * 180.0 / M_PI,
                 (nowUs - m_settleStartUs) / 1e6);
}

bool PathFollower::stepSettle(const Pose& pose, const DriveState& drive, int64_t nowUs) {
    // the heading checks use the measured pose, the predicted one turns with the push even when the robot doesn't
    const Pose measured = m_measuredPose;
    updateTurnRate(measured.theta, nowUs);

    // if the heading is on and the robot isn't turning, or the timeout ran out, finish without stopping
    const double error = utils::wrapAngle(m_settleTarget.theta - measured.theta);
    if (std::abs(error) <= PATH_SETTLE_TOLERANCE_RAD && std::abs(m_turnRate) <= PATH_SETTLE_RATE_RAD_S) {
        printPathResult(measured, error, nowUs);
        m_isFinished = true;
        return true;
    }
    if ((nowUs - m_settleStartUs) / 1e6 >= PATH_SETTLE_TIMEOUT_S) {
        std::fprintf(stderr, "Path end settle timed out %.1f deg from the end heading, going on\n", error * 180.0 / M_PI);
        printPathResult(measured, error, nowUs);
        m_isFinished = true;
        return true;
    }

    // hold the settle position and turn to the end heading
    const Pose target = m_settleTarget;
    DriveCommand command = m_controller.computeTrajectory(pose, drive, [target](double) { return target; });

    // the MPC's motor model has no static friction, so on a small heading error it sends too little to turn
    // if a tank drive's side is under the least push send it the push in the turning direction
    // the push starts at PATH_SETTLE_MIN_MV and grows by PATH_SETTLE_RAMP_MV_PER_S, it starts over when the turning direction flips
    // once the robot turns toward the end heading fast enough to reach it within PATH_SETTLE_LEAD_S send the MPC's command
    // and keep coasting until the turning direction flips or the robot stops turning
    // if the heading is within PATH_SETTLE_TOLERANCE_RAD send the MPC's command and wait for the turn to stop
    if constexpr (RobotDrive::MODE == kinematics::DriveMode::DIFF) {
        if (std::abs(error) <= PATH_SETTLE_TOLERANCE_RAD) {
            sendCommand(command);
            return false;
        }
        const double turnSign = error > 0.0 ? 1.0 : -1.0;
        if (turnSign != m_settlePushSign) {
            m_settlePushSign = turnSign;
            m_settlePushStartUs = nowUs;
            m_settleCoasting = false;
        }
        if (m_settleCoasting && std::abs(m_turnRate) < PATH_SETTLE_RATE_RAD_S) {
            m_settleCoasting = false;
            m_settlePushStartUs = nowUs;
        }
        if (m_turnRate * turnSign > 0.0 && std::abs(error) <= std::abs(m_turnRate) * PATH_SETTLE_LEAD_S) {
            m_settleCoasting = true;
        }
        if (command.input == ControlMode::INPUT_VOLTAGE && !m_settleCoasting) {
            // a clockwise turn (heading increasing) drives the left side forward and the right side back
            const double push = PATH_SETTLE_MIN_MV + PATH_SETTLE_RAMP_MV_PER_S * (nowUs - m_settlePushStartUs) / 1e6;
            const std::array<double, 2> sideSign{turnSign, -turnSign};
            for (std::size_t j = 0; j < 2; j++) {
                if (command.value[j] * sideSign[j] < push) {
                    command.value[j] = sideSign[j] * push;
                }
            }
        }
    }
    sendCommand(command);
    return false;
}

bool PathFollower::stepTurn() {
    if (m_isFinished) {
        return true;
    }

    Pose currentPose{0.0, 0.0, 0.0};
    DriveState drive;
    int64_t nowUs = 0;
    if (!readState(currentPose, drive, nowUs)) {
        // the drive is stopped while there's no state or pose, so pause the profile's clock until they're back.
        // otherwise a long dropout runs the profile and its timeout out and the turn ends on the old heading
        if (m_turnPausedAtUs == 0) {
            m_turnPausedAtUs = std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count();
        }
        return false;
    }
    // back from a pause: move the start later by its length, and skip the turn rate across the gap
    if (m_turnPausedAtUs != 0) {
        m_turnStartUs += nowUs - m_turnPausedAtUs;
        m_turnPausedAtUs = 0;
        m_lastTurnUs = 0;
    }

    updateTurnRate(currentPose.theta, nowUs);

    // if the profile is over and the robot is on the heading and stopped, or the timeout ran out, finish without stopping
    const double elapsed = (nowUs - m_turnStartUs) / 1e6;
    const double duration = m_turnProfile.duration();
    if (elapsed >= duration) {
        const double error = utils::wrapAngle(m_turnTarget - currentPose.theta);
        const bool there = std::abs(error) <= AUTON_TURN_TOLERANCE_RAD;
        const bool settled = std::abs(m_turnRate) <= AUTON_TURN_SETTLE_RAD_S;
        if (there && settled) {
            m_isFinished = true;
            return true;
        }
        if (elapsed >= duration + AUTON_TURN_TIMEOUT_S) {
            std::fprintf(stderr, "Turn timed out %.1f deg from its target, turning %.2f rad/s, going on\n",
                         error * 180.0 / M_PI, m_turnRate);
            m_isFinished = true;
            return true;
        }
    }

    // hold the start x and y and follow the profile's heading from this step on
    const Pose start = m_turnStart;
    const TurnProfile& profile = m_turnProfile;
    const auto referenceAt = [start, &profile, elapsed](double t) {
        return Pose{start.x, start.y, start.theta + profile.angleAt(elapsed + t)};
    };
    sendCommand(m_controller.computeTrajectory(currentPose, drive, referenceAt));
    return false;
}
