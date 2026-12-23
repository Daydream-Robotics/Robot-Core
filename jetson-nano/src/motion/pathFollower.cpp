#include "motion/pathFollower.hpp"
#include "config/constants/driveConstants.hpp"
#include "config/constants/pidConstants.hpp"
#include "config/constants/mpcConstants.hpp"
#include "config/constants/autonConstants.hpp"
#include "config/robotDrive.hpp"
#include "utils/mathHelpers.hpp"
#include "utils/helpers.hpp"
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
    m_loose = false;
    m_settleTimeoutS = PATH_SETTLE_TIMEOUT_S;
    m_settling = false;
    m_trackSqSum = 0.0;
    m_trackMax = 0.0;
    m_trackCount = 0;
    m_stallStartUs = 0;
    m_approachUs = {0, 0};
    m_approachSpeed = 0.0;
    m_haveLastSearch = false;
    m_progressUs = 0;
    m_kickUs = 0;
    if (m_path->isValid()) {
        m_distanceFromEnd = m_path->getTotalLength();
    }
    m_controller.setFrictionVolts(MPC_MOTOR_FRICTION_V);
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
    const std::optional<Pose> pose = currentPose();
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
    const std::optional<Pose> pose = currentPose();
    if (!pose) {
        return StraightStart::NO_POSE;
    }
    // from where the robot is now to the point, front first or backing
    return loadStraight(pose->x, pose->y, xIn, yIn, !forwards);
}

bool PathFollower::setTurn(double targetTheta, double speed) {
    const std::optional<Pose> pose = currentPose();
    if (!pose) {
        return false;
    }
    startTurn(*pose, utils::wrapAngle(targetTheta - pose->theta), speed);
    return true;
}

bool PathFollower::setTurnBy(double deltaTheta, double speed) {
    const std::optional<Pose> pose = currentPose();
    if (!pose) {
        return false;
    }
    startTurn(*pose, deltaTheta, speed);
    return true;
}

void PathFollower::startTurn(const Pose& pose, double angle, double speed) {
    // if the last move was a finished turn print how far the robot drifted from its target since
    if (m_mode == Mode::TURN && m_isFinished) {
        std::fprintf(stderr, "[TURN] next turn starts %.1f deg from the last turn's target\n",
                     utils::wrapAngle(m_turnTarget - pose.theta) * DEG_PER_RAD);
    }
    m_mode = Mode::TURN;
    m_isFinished = false;
    m_loose = false;
    m_settleTimeoutS = PATH_SETTLE_TIMEOUT_S;
    m_settling = false;
    m_turnStart = pose;
    m_turnTarget = utils::wrapAngle(pose.theta + angle);
    m_turnTotal = std::abs(angle);
    // a slowed turn scales the top rate by speed and the accel by its square, so the whole turn stretches by 1 / speed
    const double scale = std::clamp(speed, 0.1, 1.0);
    m_turnProfile = TurnProfile(angle, AUTON_TURN_OMEGA_MAX * scale, AUTON_TURN_ALPHA_MAX * scale * scale);
    m_lastTurnTheta = pose.theta;
    m_turnStartUs = utils::nowUs();
    m_lastTurnUs = 0;
    m_turnRate = 0.0;
    m_turnPausedAtUs = 0;
    m_turnSign = angle >= 0.0 ? 1.0 : -1.0;
    m_turnOvershoot = 0.0;
    m_turnCrossings = 0;
    m_lastTurnError = angle;
    m_turnTurned = 0.0;
    m_turnLastHeading = pose.theta;
    m_controller.setFrictionVolts(AUTON_TURN_FRICTION_V);
    startMove();
}

void PathFollower::stop() {
    for (std::size_t j = 0; j < packets::DRIVE_GROUPS; j++) {
        m_link.setGroup(packets::driveSlot(j), packets::GroupMode::STOP, 0);
    }

    // the next setPath() does a full reset
    m_driveStopped = true;
}

void PathFollower::setLoose(bool loose) {
    m_loose = loose;
}

void PathFollower::setSettleTimeout(double seconds) {
    m_settleTimeoutS = seconds > 0.0 ? seconds : PATH_SETTLE_TIMEOUT_S;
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
        return std::abs(m_turnSign * m_turnTotal - m_turnTurned);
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

    const std::optional<StampedPose> latest = m_poseSource();
    if (!latest) {
        stopAndReset();
        return false;
    }
    // omegaRadS is at the motor output shaft, controllers work at the wheel, each group with its own gearing
    nowUs = utils::nowUs();
    for (std::size_t j = 0; j < packets::DRIVE_GROUPS; j++) {
        drive.omega[j] = sample->omegaRadS[packets::driveSlot(j)] * driveGearRatio(j);
    }
    drive.batteryVolts = sample->batteryMv / 1000.0;
    drive.age = (nowUs - sample->tNanoUs) / 1e6;
    drive.poseAge = (nowUs - latest->tUs) / 1e6;
    // the pose and wheel speeds are from a little while ago and the command applies a little after this step,
    // so the controller works from where the robot will be then
    pose = latest->pose;
    m_measuredPose = latest->pose;
    m_controller.predict(pose, drive);
    return true;
}

std::optional<Pose> PathFollower::currentPose() const {
    const std::optional<StampedPose> latest = m_poseSource();
    if (!latest) {
        return std::nullopt;
    }
    return latest->pose;
}

void PathFollower::sendCommand(const DriveCommand& command) {
    const packets::GroupMode mode = command.input == ControlMode::INPUT_VOLTAGE ? packets::GroupMode::VOLTAGE : packets::GroupMode::VELOCITY;
    for (std::size_t j = 0; j < packets::DRIVE_GROUPS; j++) {
        m_link.setGroup(packets::driveSlot(j), mode, static_cast<float>(command.value[j]));
    }
    // the controller's motor model steps from what was sent, kicks and pushes included
    m_controller.commandSent(command);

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

    // only search a short way ahead, at most as far as the robot moved since the last step plus PATH_SEARCH_MARGIN_IN
    // so the search doesn't jump across a path that folds back on itself
    const std::vector<Sample>& samples = m_path->getSamples();
    double searchAhead = PATH_SEARCH_AHEAD;
    if (m_haveLastSearch) {
        const double moved = std::hypot(currentPose.x - m_lastSearchX, currentPose.y - m_lastSearchY);
        searchAhead = std::min(searchAhead, moved + PATH_SEARCH_MARGIN_IN);
    }
    m_lastSearchX = currentPose.x;
    m_lastSearchY = currentPose.y;
    m_haveLastSearch = true;
    const double searchLimit = samples[std::min(m_currentSampleIdx, samples.size() - 1)].s + searchAhead;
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

    // if progress along the path hasn't grown by PATH_ABORT_PROGRESS_IN for PATH_ABORT_S before the settle stop the path
    if (!m_settling) {
        if (m_progressUs == 0 || targetSample.s > m_progressS + PATH_ABORT_PROGRESS_IN) {
            m_progressS = targetSample.s;
            m_progressUs = nowUs;
        }
        else if ((nowUs - m_progressUs) / 1e6 >= PATH_ABORT_S) {
            std::fprintf(stderr, "[PATH] aborted, no progress for %.1f s at %.1f in from the end\n", PATH_ABORT_S, m_distanceFromEnd);
            stop();
            m_isFinished = true;
            return true;
        }
    }

    // sideways distance from the closest sample's tangent line, for the path's rms and max
    if (!m_settling) {
        const double offPath = std::abs((currentPose.x - targetSample.x) * std::cos(targetSample.heading) -
                                        (currentPose.y - targetSample.y) * std::sin(targetSample.heading));
        m_trackSqSum += offPath * offPath;
        m_trackMax = std::max(m_trackMax, offPath);
        m_trackCount++;
    }

    // if the end is reached, or the robot stopped or slowed within PATH_SETTLE_STALL_IN of it, settle on the end point and heading
    // the robot can drift back past END_TOLERANCE while it does
    // stopped means the distance to the end hasn't dropped by PATH_SETTLE_STALL_PROGRESS_IN for PATH_SETTLE_STALL_S
    // slowed means the measured speed toward the end point along the end heading is under PATH_SETTLE_ALONG_ROLL_IN_S
    const Sample& end = samples.back();
    const double endTheta = flag == PathFlag::REVERSE ? utils::wrapAngle(end.heading + PI) : end.heading;
    const double approachLeft = (end.x - m_measuredPose.x) * std::sin(endTheta) + (end.y - m_measuredPose.y) * std::cos(endTheta);
    bool stalledNearEnd = false;
    bool slowNearEnd = false;
    if (m_distanceFromEnd < PATH_SETTLE_STALL_IN) {
        if (m_stallStartUs == 0 || m_distanceFromEnd < m_stallDistance - PATH_SETTLE_STALL_PROGRESS_IN) {
            m_stallDistance = m_distanceFromEnd;
            m_stallStartUs = nowUs;
        }
        stalledNearEnd = (nowUs - m_stallStartUs) / 1e6 >= PATH_SETTLE_STALL_S;
        // closing speed over the last 2 steps, positive toward the end point, a reverse path closes in backward
        if (m_approachUs[1] != 0 && nowUs > m_approachUs[1]) {
            const double travelSign = flag == PathFlag::REVERSE ? -1.0 : 1.0;
            m_approachSpeed = travelSign * (m_approachLeft[1] - approachLeft) / ((nowUs - m_approachUs[1]) / 1e6);
            slowNearEnd = m_approachSpeed < PATH_SETTLE_ALONG_ROLL_IN_S;
        }
        m_approachLeft[1] = m_approachLeft[0];
        m_approachUs[1] = m_approachUs[0];
        m_approachLeft[0] = approachLeft;
        m_approachUs[0] = nowUs;
    }
    if ((m_distanceFromEnd < END_TOLERANCE || stalledNearEnd || slowNearEnd) && !m_settling) {
        // aim at the end point along the end heading and keep the robot's sideways offset
        const double crossX = std::cos(endTheta);
        const double crossY = -std::sin(endTheta);
        const double cross = (m_measuredPose.x - end.x) * crossX + (m_measuredPose.y - end.y) * crossY;
        // a loose move ends here without the settle and without stopping, the next move starts from the last command
        if (m_loose) {
            m_settleTarget = Pose{end.x + cross * crossX, end.y + cross * crossY, endTheta};
            m_settleStartUs = nowUs;
            std::fprintf(stderr, "[PATH] loose end: ");
            printPathResult(m_measuredPose, utils::wrapAngle(endTheta - m_measuredPose.theta), nowUs);
            m_isFinished = true;
            return true;
        }
        startSettle(Pose{end.x + cross * crossX, end.y + cross * crossY, endTheta}, nowUs,
                    RobotDrive::MODE != kinematics::DriveMode::DIFF);
        // start the along speed from the closing speed so the first settle step can already roll in
        const bool haveApproach = m_approachUs[1] != 0;
        m_lastAlongUs = haveApproach ? nowUs : 0;
        m_lastAlongLeft = approachLeft;
        m_alongSpeed = haveApproach ? m_approachSpeed : 0.0;
    }
    if (m_settling) {
        return stepSettle(currentPose, drive, nowUs);
    }

    DriveCommand command = m_controller.compute(currentPose, drive, *m_path, m_currentSampleIdx, flag);

    // the robot is stuck if its measured pose hasn't moved PATH_KICK_MOVE_IN or turned PATH_KICK_TURN_RAD for PATH_KICK_S
    const double moved = std::hypot(m_measuredPose.x - m_kickPose.x, m_measuredPose.y - m_kickPose.y);
    const double turned = std::abs(utils::wrapAngle(m_measuredPose.theta - m_kickPose.theta));
    if (m_kickUs == 0 || moved > PATH_KICK_MOVE_IN || turned > PATH_KICK_TURN_RAD) {
        m_kickPose = m_measuredPose;
        m_kickUs = nowUs;
    }
    const double stuckS = (nowUs - m_kickUs) / 1e6;
    // if a tank drive is stuck scale the MPC's command up so its larger side gets PATH_KICK_MV plus PATH_SETTLE_RAMP_MV_PER_S since then
    if constexpr (RobotDrive::MODE == kinematics::DriveMode::DIFF) {
        const double larger = std::max(std::abs(command.value[0]), std::abs(command.value[1]));
        if (stuckS >= PATH_KICK_S && larger > 0.0 && command.input == ControlMode::INPUT_VOLTAGE) {
            const double kick = PATH_KICK_MV + PATH_SETTLE_RAMP_MV_PER_S * (stuckS - PATH_KICK_S);
            if (larger < kick) {
                for (std::size_t j = 0; j < 2; j++) {
                    command.value[j] *= kick / larger;
                }
            }
        }
    }
    sendCommand(command);
    return false;
}

void PathFollower::startSettle(const Pose& target, int64_t nowUs, bool alongDone) {
    m_settling = true;
    m_settleTarget = target;
    m_settleStartUs = nowUs;
    m_lastAlongUs = 0;
    m_lastAlongLeft = 0.0;
    m_alongSpeed = 0.0;
    m_settleAlongDone = alongDone;
    m_alongPushSign = 0.0;
    m_alongPushStartUs = nowUs;
    m_settlePushStartUs = nowUs;
    m_settlePushSign = 0.0;
    m_settleTurnFlipped = false;
    m_settleCoasting = false;
    m_settlePulses = 0;
    m_settlePulsed = false;
    m_settleCoastUs = 0;
    m_lastTurnUs = 0;
    m_turnRate = 0.0;
    m_controller.startPath();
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
    // short of the end point along the end heading and right of it, in the direction the robot faces
    const double facing = m_settleTarget.theta;
    const double shortBy = (end.x - pose.x) * std::sin(facing) + (end.y - pose.y) * std::cos(facing);
    const double rightBy = (pose.x - end.x) * std::cos(facing) - (pose.y - end.y) * std::sin(facing);
    std::fprintf(stderr, "[PATH] off path rms %.2f max %.2f in, ends %.2f in from the end point (%.2f short, %.2f right) and %.1f deg from the end heading, settled in %.2f s\n",
                 rms, m_trackMax, std::hypot(pose.x - end.x, pose.y - end.y), shortBy, rightBy, -headingError * DEG_PER_RAD,
                 (nowUs - m_settleStartUs) / 1e6);
}

bool PathFollower::stepSettle(const Pose& pose, const DriveState& drive, int64_t nowUs) {
    // the heading checks use the measured pose, the predicted one turns with the push even when the robot doesn't
    const Pose measured = m_measuredPose;
    // the first settle step has no turn rate yet
    const bool haveTurnRate = m_lastTurnUs != 0;
    updateTurnRate(measured.theta, nowUs);

    // distance left to the end point along the end heading, positive ahead of the robot, and the speed toward it
    const double alongLeft = (m_settleTarget.x - measured.x) * std::sin(m_settleTarget.theta) +
                             (m_settleTarget.y - measured.y) * std::cos(m_settleTarget.theta);
    const bool haveAlongSpeed = m_lastAlongUs != 0;
    if (haveAlongSpeed && nowUs > m_lastAlongUs) {
        m_alongSpeed = (m_lastAlongLeft - alongLeft) / ((nowUs - m_lastAlongUs) / 1e6);
    }
    m_lastAlongLeft = alongLeft;
    m_lastAlongUs = nowUs;
    // if the robot stopped within PATH_SETTLE_ALONG_TOLERANCE_IN of the end point it's on it
    // if it stopped past the end point in the direction of the last push by up to PATH_SETTLE_ALONG_OVERSHOOT_IN it's also on it
    const bool alongStopped = std::abs(m_alongSpeed) <= PATH_SETTLE_ALONG_STOPPED_IN_S;
    const bool overshot = m_alongPushSign * alongLeft < 0.0 && std::abs(alongLeft) <= PATH_SETTLE_ALONG_OVERSHOOT_IN;
    if (!m_settleAlongDone && alongStopped && (std::abs(alongLeft) <= PATH_SETTLE_ALONG_TOLERANCE_IN || overshot)) {
        m_settleAlongDone = true;
    }

    // if the robot is on the end point and heading and isn't turning, or the timeout ran out, finish without stopping
    const double error = utils::wrapAngle(m_settleTarget.theta - measured.theta);
    // if the settle's turning direction flipped once a stop within PATH_SETTLE_FLIP_TOLERANCE_RAD also counts as on the end heading
    const double headingTolerance = m_settleTurnFlipped ? PATH_SETTLE_FLIP_TOLERANCE_RAD : PATH_SETTLE_TOLERANCE_RAD;
    if (m_settleAlongDone && haveTurnRate && std::abs(error) <= headingTolerance &&
        std::abs(m_turnRate) <= PATH_SETTLE_RATE_RAD_S) {
        if (m_mode == Mode::TURN) {
            printTurnResult(error, (nowUs - m_turnStartUs) / 1e6, false);
        }
        else {
            printPathResult(measured, error, nowUs);
        }
        m_isFinished = true;
        return true;
    }
    if ((nowUs - m_settleStartUs) / 1e6 >= m_settleTimeoutS) {
        if (m_mode == Mode::TURN) {
            printTurnResult(error, (nowUs - m_turnStartUs) / 1e6, true);
        }
        else {
            std::fprintf(stderr, "Path end settle timed out %.1f deg from the end heading, going on\n", error * DEG_PER_RAD);
            printPathResult(measured, error, nowUs);
        }
        m_isFinished = true;
        return true;
    }

    // drive to the end point along the end heading, then turn to the end heading
    // for a turn-only settle, hold the current x and y so XY scrub doesn't produce lopsided voltages
    const Pose target = m_mode == Mode::TURN ? Pose{pose.x, pose.y, m_settleTarget.theta} : m_settleTarget;
    DriveCommand command = m_controller.computeTrajectory(pose, drive, [target](double) { return target; });

    // the MPC sends too little to move the last inch, so a tank drive gets the least push forward or back until it's on the end point
    // the push starts at PATH_SETTLE_ALONG_FORWARD_MV or PATH_SETTLE_ALONG_REVERSE_MV and grows by PATH_SETTLE_RAMP_MV_PER_S
    // it starts over when the direction flips or after a step without a push
    // if the robot moves toward the end point fast enough to reach it within PATH_SETTLE_LEAD_S send the MPC's command
    // if it moves faster than PATH_SETTLE_ALONG_STOPPED_IN_S the push also stops PATH_SETTLE_ALONG_SLIDE_IN early
    // if it's within PATH_SETTLE_ALONG_TOLERANCE_IN send the MPC's command and wait for it to stop
    if constexpr (RobotDrive::MODE == kinematics::DriveMode::DIFF) {
        if (!m_settleAlongDone) {
            const double driveSign = alongLeft > 0.0 ? 1.0 : -1.0;
            const bool onPoint = std::abs(alongLeft) <= PATH_SETTLE_ALONG_TOLERANCE_IN;
            const double slide = std::abs(m_alongSpeed) > PATH_SETTLE_ALONG_STOPPED_IN_S ? PATH_SETTLE_ALONG_SLIDE_IN : 0.0;
            const bool coastsIn = m_alongSpeed * driveSign > 0.0 &&
                                  std::abs(alongLeft) <= std::abs(m_alongSpeed) * PATH_SETTLE_LEAD_S + slide;
            const double minPush = driveSign > 0.0 ? PATH_SETTLE_ALONG_FORWARD_MV : PATH_SETTLE_ALONG_REVERSE_MV;
            if (haveAlongSpeed && !onPoint && !coastsIn && command.input == ControlMode::INPUT_VOLTAGE) {
                if (driveSign != m_alongPushSign) {
                    m_alongPushSign = driveSign;
                    m_alongPushStartUs = nowUs;
                }
                const double push = minPush + PATH_SETTLE_RAMP_MV_PER_S * (nowUs - m_alongPushStartUs) / 1e6;
                for (std::size_t j = 0; j < 2; j++) {
                    if (command.value[j] * driveSign < push) {
                        command.value[j] = driveSign * push;
                    }
                }
            }
            else {
                m_alongPushStartUs = nowUs;
                // if the robot coasts in before the first push don't let a side drive away from the end point
                // if it also slowed under PATH_SETTLE_ALONG_ROLL_IN_S give each side the least push so it rolls in without stopping
                if (coastsIn && !onPoint && m_alongPushSign == 0.0 && command.input == ControlMode::INPUT_VOLTAGE) {
                    const double least = m_alongSpeed * driveSign < PATH_SETTLE_ALONG_ROLL_IN_S ? minPush : 0.0;
                    for (std::size_t j = 0; j < 2; j++) {
                        if (command.value[j] * driveSign < least) {
                            command.value[j] = driveSign * least;
                        }
                    }
                }
            }
            sendCommand(command);
            return false;
        }
    }

    // the MPC's motor model has no static friction, so on a small heading error it sends too little to turn
    // if a tank drive's side is under the least push send it the push in the turning direction
    // the push starts at PATH_SETTLE_MIN_MV and grows by PATH_SETTLE_RAMP_MV_PER_S, it starts over when the turning direction flips
    // once the robot turns toward the end heading fast enough to reach it within PATH_SETTLE_LEAD_S send the MPC's command
    // if it turns slower than PATH_SETTLE_LEAD_SLOW_RAD_S the lead is PATH_SETTLE_LEAD_SLOW_S
    // and keep coasting until the turning direction flips or the robot stops turning
    // under PATH_SETTLE_PULSE_RAD each push is a pulse of at most PATH_SETTLE_PULSE_S followed by a coast of at least PATH_SETTLE_PULSE_WAIT_S
    // if the heading is within PATH_SETTLE_TOLERANCE_RAD send the MPC's command and wait for the turn to stop
    // if there's no turn rate yet send the MPC's command, the robot can already be turning toward the end heading
    if constexpr (RobotDrive::MODE == kinematics::DriveMode::DIFF) {
        if (!haveTurnRate || std::abs(error) <= PATH_SETTLE_TOLERANCE_RAD) {
            // if it's still turning faster than PATH_SETTLE_RATE_RAD_S send 0 V to both sides
            if (haveTurnRate && std::abs(m_turnRate) > PATH_SETTLE_RATE_RAD_S && command.input == ControlMode::INPUT_VOLTAGE) {
                command.value[0] = 0.0;
                command.value[1] = 0.0;
            }
            sendCommand(command);
            return false;
        }
        const double turnSign = error > 0.0 ? 1.0 : -1.0;
        if (turnSign != m_settlePushSign) {
            if (m_settlePushSign != 0.0) {
                m_settleTurnFlipped = true;
            }
            m_settlePushSign = turnSign;
            m_settlePushStartUs = nowUs;
            m_settleCoasting = false;
            m_settlePulses = 0;
            m_settlePulsed = false;
        }
        // a coast ends once the turn stops, after a pulse it also waits PATH_SETTLE_PULSE_WAIT_S for the pulse to act
        const bool waited = !m_settlePulsed || (nowUs - m_settleCoastUs) / 1e6 >= PATH_SETTLE_PULSE_WAIT_S;
        if (m_settleCoasting && std::abs(m_turnRate) < PATH_SETTLE_RATE_RAD_S && waited) {
            m_settleCoasting = false;
            m_settlePushStartUs = nowUs;
            // if a pulse didn't reach the end heading the next pulse in the same direction starts higher
            if (m_settlePulsed) {
                ++m_settlePulses;
            }
            m_settlePulsed = false;
        }
        const double lead = std::abs(m_turnRate) < PATH_SETTLE_LEAD_SLOW_RAD_S ? PATH_SETTLE_LEAD_SLOW_S : PATH_SETTLE_LEAD_S;
        // if the heading error is under PATH_SETTLE_PULSE_RAD stop pushing once the robot turns toward it faster than PATH_SETTLE_PULSE_RATE_RAD_S
        // or once the push has lasted PATH_SETTLE_PULSE_S
        const bool small = std::abs(error) <= PATH_SETTLE_PULSE_RAD;
        const bool pulseDone = small && std::abs(m_turnRate) >= PATH_SETTLE_PULSE_RATE_RAD_S;
        const bool pulseTimeUp = small && (nowUs - m_settlePushStartUs) / 1e6 >= PATH_SETTLE_PULSE_S;
        if (!m_settleCoasting && (pulseTimeUp || (m_turnRate * turnSign > 0.0 && (std::abs(error) <= std::abs(m_turnRate) * lead || pulseDone)))) {
            m_settleCoasting = true;
            m_settleCoastUs = nowUs;
            m_settlePulsed = small;
        }
        if (command.input == ControlMode::INPUT_VOLTAGE && !m_settleCoasting) {
            // a clockwise turn (heading increasing) drives the left side forward and the right side back
            // each pulse that stopped short in the same direction adds PATH_SETTLE_PULSE_S of ramp
            const double pushS = (nowUs - m_settlePushStartUs) / 1e6 + m_settlePulses * PATH_SETTLE_PULSE_S;
            const double push = PATH_SETTLE_MIN_MV + PATH_SETTLE_RAMP_MV_PER_S * pushS;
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
            m_turnPausedAtUs = utils::nowUs();
        }
        return false;
    }
    // back from a pause: move the start later by its length, and skip the turn rate across the gap
    if (m_turnPausedAtUs != 0) {
        m_turnStartUs += nowUs - m_turnPausedAtUs;
        m_turnPausedAtUs = 0;
        m_lastTurnUs = 0;
    }

    // add up the heading change step by step so a turn of 180 deg or more doesn't wrap onto its start heading
    m_turnTurned += utils::wrapAngle(m_measuredPose.theta - m_turnLastHeading);
    m_turnLastHeading = m_measuredPose.theta;

    // if the measured heading crossed the target count it, and keep the farthest it went past
    const double measuredError = m_turnSign * m_turnTotal - m_turnTurned;
    if (std::abs(measuredError) < PI / 2.0) {
        if (measuredError * m_lastTurnError < 0.0) {
            ++m_turnCrossings;
        }
        m_turnOvershoot = std::max(m_turnOvershoot, -measuredError * m_turnSign);
    }
    m_lastTurnError = measuredError;

    // if the settle started it finishes the turn
    if (m_settling) {
        return stepSettle(currentPose, drive, nowUs);
    }

    updateTurnRate(m_measuredPose.theta, nowUs);
    const double error = measuredError;

    // error to the aim point AUTON_TURN_UNWIND_RAD past the target in the turning direction, where the robot has to
    // stop so the tires untwisting after the motors let go ease it back onto the target. a stop short of the aim point
    // is there only within AUTON_TURN_SHORT_TOLERANCE_RAD, so it gets pushed in instead of ending inside the tolerance
    const double aimError = error + m_turnSign * AUTON_TURN_UNWIND_RAD;
    const double shortOfAim = aimError * m_turnSign; // + short of the aim point, - past it
    const bool aimThere = shortOfAim <= AUTON_TURN_SHORT_TOLERANCE_RAD && shortOfAim >= -AUTON_TURN_TOLERANCE_RAD;

    // if the profile is over and the robot is on the heading and stopped, or the timeout ran out, finish without stopping
    const double elapsed = (nowUs - m_turnStartUs) / 1e6;
    const double duration = m_turnProfile.duration();
    if (elapsed >= duration) {
        // a loose turn ends once its profile is over within AUTON_TURN_LOOSE_TOLERANCE_RAD, without the push or settle
        if (m_loose && std::abs(error) <= AUTON_TURN_LOOSE_TOLERANCE_RAD) {
            std::fprintf(stderr, "[TURN] loose end: ");
            printTurnResult(error, elapsed, false);
            m_isFinished = true;
            return true;
        }
        const bool there = aimThere;
        const bool settled = std::abs(m_turnRate) <= AUTON_TURN_SETTLE_RAD_S;
        if (there && settled) {
            printTurnResult(error, elapsed, false);
            m_isFinished = true;
            return true;
        }
        // if a tank drive still isn't done AUTON_TURN_SETTLE_HANDOVER_S after the profile ends, hand over to settle
        if (RobotDrive::MODE == kinematics::DriveMode::DIFF && elapsed >= duration + AUTON_TURN_SETTLE_HANDOVER_S) {
            startSettle(Pose{currentPose.x, currentPose.y, m_turnTarget}, nowUs, true);
            return stepSettle(currentPose, drive, nowUs);
        }
        if (elapsed >= duration + AUTON_TURN_TIMEOUT_S) {
            printTurnResult(error, elapsed, true);
            m_isFinished = true;
            return true;
        }
    }

    // hold the current x and y (avoiding common-mode voltage fighting XY scrub) and follow the profile's heading
    const double targetX = currentPose.x;
    const double targetY = currentPose.y;
    const double startTheta = m_turnStart.theta;
    const TurnProfile& profile = m_turnProfile;
    const auto referenceAt = [targetX, targetY, startTheta, &profile, elapsed](double t) {
        return Pose{targetX, targetY, startTheta + profile.angleAt(elapsed + t)};
    };
    DriveCommand command = m_controller.computeTrajectory(currentPose, drive, referenceAt);
    // keep differential voltage above turning breakaway near the end while outside tolerance and not coasting in.
    // turning toward the target faster than AUTON_TURN_PUSH_RATE_RAD_S counts as coasting in too: the robot is past
    // breakaway already, and holding the least voltage there overrides the MPC's braking and overshoots
    if constexpr (RobotDrive::MODE == kinematics::DriveMode::DIFF) {
        if (command.input == ControlMode::INPUT_VOLTAGE && !aimThere && std::abs(aimError) < AUTON_TURN_PUSH_MAX_RAD) {
            const double turnSign = aimError > 0.0 ? 1.0 : -1.0;
            const bool towardTarget = m_turnRate * turnSign > 0.0;
            const bool coastsIn = towardTarget && (std::abs(aimError) <= std::abs(m_turnRate) * AUTON_TURN_COAST_LEAD_S ||
                                                   std::abs(m_turnRate) >= AUTON_TURN_PUSH_RATE_RAD_S);
            if (!coastsIn) {
                const std::array<double, 2> sideSign{turnSign, -turnSign};
                for (std::size_t j = 0; j < 2; j++) {
                    if (command.value[j] * sideSign[j] < PATH_SETTLE_MIN_MV) {
                        command.value[j] = sideSign[j] * PATH_SETTLE_MIN_MV;
                    }
                }
            }
        }
    }
    sendCommand(command);
    return false;
}

void PathFollower::printTurnResult(double error, double elapsed, bool timedOut) const {
    std::fprintf(stderr,
                 "[TURN] %+.0f deg turn %s %.1f deg from its target, went %.1f deg past it, crossed it %d times, "
                 "turning %.2f rad/s, took %.2f s (profile %.2f s)%s\n",
                 m_turnSign * m_turnTotal * DEG_PER_RAD, timedOut ? "timed out" : "ends", error * DEG_PER_RAD,
                 m_turnOvershoot * DEG_PER_RAD, m_turnCrossings, m_turnRate, elapsed, m_turnProfile.duration(),
                 m_settling ? ", settled" : "");
}
