#include "autonomous/autonomous.hpp"

#include "config/constants/driveConstants.hpp"
#include "config/constants/mechanismConstants.hpp"
#include "config/constants/mpcConstants.hpp"
#include "config/constants/autonConstants.hpp"
#include "config/robotDrive.hpp"
#include "config/constants/mathConstants.hpp"
#include "config/constants/nanoConstants.hpp"
#include "motion/pathing/paths.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <iostream>
#include <utility>

Autonomous::AllianceAuton Autonomous::loadAuton(packets::Alliance alliance) {
    const bool blue = alliance == packets::Alliance::BLUE;
    // if the test path file is where the program runs follow every path in it, else the match routine
    const bool testPaths = std::filesystem::exists(NANO_TEST_PATH_FILE);
    const char* pathFile = testPaths ? NANO_TEST_PATH_FILE : NANO_PATH_FILE;

    AllianceAuton auton;
    auton.paths = Path::buildAllPathsFromJerryIO(pathFile, auton.startPose, auton.flags, blue);
    // the robot starts AUTON_START_FORWARD_IN ahead of path 0's first point along its heading (h points along
    // (sin h, cos h)), and the routine backs it onto that point. the blue start pose is already rotated, so this holds
    // for both. the match routine only, the test path file starts on its first point
    if (!testPaths) {
        auton.startPose.x += AUTON_START_FORWARD_IN * std::sin(auton.startPose.theta);
        auton.startPose.y += AUTON_START_FORWARD_IN * std::cos(auton.startPose.theta);
        auton.routine = autonRoutine(alliance);
    }
    if (auton.paths.empty()) {
        std::cerr << "No paths loaded from " << pathFile << "\n";
    }
    else {
        std::cerr << (blue ? "Blue" : "Red") << " paths from " << pathFile
                  << (testPaths ? ", running every path in it\n" : ", running the match routine\n");
    }
    return auton;
}

Autonomous::Autonomous(PathFollower& pathFollower, Mechanisms& mechanisms, const SerialLink& link, AllianceAuton red, AllianceAuton blue,
                       StartCallback onStart, HeadingIncrement headingIncrement, TuningRunner* tuning)
    : m_pathFollower(pathFollower), m_mechanisms(mechanisms), m_link(link), m_onStart(std::move(onStart)),
      m_headingIncrement(std::move(headingIncrement)), m_tuning(tuning), m_red(std::move(red)), m_blue(std::move(blue)),
      m_ticker(MPC_SAMPLE_PERIOD) {
    // if an alliance has no routine it runs every path in order
    for (AllianceAuton* auton : {&m_red, &m_blue}) {
        if (auton->routine.empty()) {
            for (std::size_t i = 0; i < auton->paths.size(); i++) {
                auton->routine.push_back(step::path(i));
            }
        }
    }
}

bool Autonomous::enabled() const {
    const std::optional<SerialLink::Sample> sample = m_link.latestSample();
    return sample && m_link.linkUp() &&
           (sample->status & packets::status::AUTON) && !(sample->status & packets::status::DISABLED);
}

bool Autonomous::autonOver() {
    if (shutdownRequested()) {
        return true;
    }
    // no state from the brain: hold and keep the progress.
    if (!m_link.linkUp()) {
        if (!m_linkLost) {
            std::cerr << "Brain link lost, holding\n";
            m_linkLost = true;
        }
        return false;
    }
    if (m_linkLost) {
        std::cerr << "Brain link back\n";
        m_linkLost = false;
    }
    // over unless the latest sample says enabled autonomous
    const std::optional<SerialLink::Sample> sample = m_link.latestSample();
    return !sample || !(sample->status & packets::status::AUTON) || (sample->status & packets::status::DISABLED);
}

void Autonomous::waitForAuton() {
    while (!shutdownRequested() && !enabled()) {
        // Robot-Core stopped (another program, stopped or the brain off): exit so the LiDAR stops, `tune service`
        // starts the program again for the next run
        const int64_t lastStateUs = m_link.lastStateUs();
        if (lastStateUs != 0 && utils::nowUs() - lastStateUs > static_cast<int64_t>(NANO_EXIT_AFTER_LINK_LOST_MS) * 1000) {
            std::cerr << "Robot-Core quiet for " << NANO_EXIT_AFTER_LINK_LOST_MS / 1000 << " s, exiting\n";
            requestShutdown();
            break;
        }
        m_pathFollower.stop();
        // if the alliance on the brain's screen changed reseed the pose at its start pose so the screen's TO START and
        // the LiDAR use that alliance's start
        const packets::Alliance alliance = m_link.alliance();
        if (alliance != m_seededAlliance && m_onStart) {
            m_onStart(alliance == packets::Alliance::BLUE ? m_blue.startPose : m_red.startPose);
            m_seededAlliance = alliance;
            std::cerr << "Alliance set to " << (alliance == packets::Alliance::BLUE ? "blue" : "red") << ", pose reseeded at its start\n";
        }
        m_ticker.wait();
    }
}

void Autonomous::waitForAutonEnd() {
    while (!autonOver()) {
        m_pathFollower.stop();
        tick();
    }
}

void Autonomous::tick() {
    m_ticker.wait();
    // step the running move. while the link is down step() holds the drive stopped and keeps the progress
    if (m_moveActive && m_pathFollower.step()) {
        m_moveActive = false;
        std::cerr << m_moveName << " done\n";
    }
    // keep the cascade on its real height
    m_mechanisms.update();
    // if a timed spin is over stop that mechanism
    const auto now = std::chrono::steady_clock::now();
    if (m_toggleStopAt && now >= *m_toggleStopAt) {
        m_mechanisms.toggleStop();
        m_toggleStopAt.reset();
    }
    if (m_clawStopAt && now >= *m_clawStopAt) {
        m_mechanisms.claw(Mechanisms::ClawDirection::Stopped);
        m_clawStopAt.reset();
    }
}

void Autonomous::clearTimedStops() {
    m_toggleStopAt.reset();
    m_clawStopAt.reset();
}

bool Autonomous::startMove(const char* name, bool async, bool loose, double settleS) {
    // the follower started the move strict on the usual settle timeout, so this comes after it was loaded
    m_pathFollower.setLoose(loose);
    m_pathFollower.setSettleTimeout(settleS);
    m_moveActive = true;
    m_moveName = name;
    if (async) {
        return true;
    }
    return waitForMove();
}

bool Autonomous::waitForMove() {
    while (m_moveActive) {
        tick();
        if (autonOver()) {
            std::cerr << m_moveName << " aborted\n";
            m_moveActive = false;
            return false;
        }
    }
    return true;
}

void Autonomous::holdDrive() {
    if (!m_moveActive) {
        m_pathFollower.stop();
    }
}

bool Autonomous::holdUntil(const std::function<bool()>& done, int timeoutMs, const char* what) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    while (!done()) {
        // out of time, say so if it was waiting for something, then go on with the routine
        if (std::chrono::steady_clock::now() >= end) {
            if (what != nullptr) {
                std::cerr << what << " timed out after " << timeoutMs << " ms, going on\n";
            }
            return true;
        }
        holdDrive();
        tick();
        if (autonOver()) {
            return false;
        }
    }
    return true;
}

bool Autonomous::runStep(const AutonStep& s) {
    // a move waits for the move before it
    const bool isMove = s.type == AutonStep::Type::PATH || s.type == AutonStep::Type::STRAIGHT_RELATIVE ||
                        s.type == AutonStep::Type::STRAIGHT_ABSOLUTE || s.type == AutonStep::Type::TURN || s.type == AutonStep::Type::TURN_BY ||
                        s.type == AutonStep::Type::MEASURE_TRACK_WIDTH || s.type == AutonStep::Type::DRIVE_FOR;
    if (isMove && !waitForMove()) {
        return false;
    }

    switch (s.type) {
        case AutonStep::Type::PATH: {
            const auto index = static_cast<std::size_t>(s.value);
            // if the index isn't a path in the file skip it
            if (index >= m_active->paths.size()) {
                std::cerr << "Path " << index << " isn't in the path file (" << m_active->paths.size() << " paths), skipped\n";
                return true;
            }
            const PathFlag flag = index < m_active->flags.size() ? m_active->flags[index] : PathFlag::FORWARDS;
            std::cerr << "Path " << index << " started" << (flag == PathFlag::REVERSE ? " (reverse)" : "") << "\n";
            m_pathFollower.setPath(m_active->paths[index], flag);
            return startMove("Path", s.async, s.loose, s.settleS);
        }
        case AutonStep::Type::STRAIGHT_RELATIVE:
        case AutonStep::Type::STRAIGHT_ABSOLUTE: {
            const bool absolute = s.type == AutonStep::Type::STRAIGHT_ABSOLUTE;
            const auto load = [&] {
                return absolute ? m_pathFollower.setStraightAbsolute(s.targetX, s.targetY, s.forward)
                                : m_pathFollower.setStraightRelative(s.value);
            };
            // what it is, for the log
            char what[96];
            if (absolute) {
                std::snprintf(what, sizeof(what), "Straight to (%g, %g)%s", s.targetX, s.targetY, s.forward ? "" : " backing");
            }
            else {
                std::snprintf(what, sizeof(what), "Straight %g in", s.value);
            }

            // if there's no pose yet hold until there is one
            PathFollower::StraightStart started = load();
            while (started == PathFollower::StraightStart::NO_POSE) {
                m_pathFollower.stop();
                tick();
                if (autonOver()) {
                    return false;
                }
                started = load();
            }
            // a distance or point that can't make a path never will, so skip it instead of holding
            if (started == PathFollower::StraightStart::BAD_DISTANCE) {
                std::cerr << what << " is too short to drive (0, or already there), skipped\n";
                return true;
            }
            if (started == PathFollower::StraightStart::BAD_TARGET) {
                std::cerr << what << " isn't a number, skipped\n";
                return true;
            }
            std::cerr << what << " started\n";
            return startMove("Straight", s.async, s.loose, s.settleS);
        }
        case AutonStep::Type::TURN:
            // if there's no pose yet hold until there is one
            while (!m_pathFollower.setTurn(s.value * RAD_PER_DEG, s.speed)) {
                m_pathFollower.stop();
                tick();
                if (autonOver()) {
                    return false;
                }
            }
            std::cerr << "Turn to " << s.value << " deg started\n";
            return startMove("Turn", s.async, s.loose, s.settleS);
        case AutonStep::Type::TURN_BY:
            // if there's no pose yet hold until there is one
            while (!m_pathFollower.setTurnBy(s.value * RAD_PER_DEG, s.speed)) {
                m_pathFollower.stop();
                tick();
                if (autonOver()) {
                    return false;
                }
            }
            std::cerr << "Turn by " << s.value << " deg started\n";
            return startMove("Turn", s.async, s.loose, s.settleS);
        case AutonStep::Type::WAIT_UNTIL_DONE:
            return waitForMove();
        case AutonStep::Type::WAIT_UNTIL_FROM_END:
        case AutonStep::Type::WAIT_UNTIL_TRAVELED: {
            // turns are in degrees, paths and straights in inches. the wait also ends when the move does
            const bool fromEnd = s.type == AutonStep::Type::WAIT_UNTIL_FROM_END;
            while (m_moveActive) {
                const double scale = m_pathFollower.isTurn() ? DEG_PER_RAD : 1.0;
                const double reached = fromEnd ? m_pathFollower.remaining() * scale <= s.value
                                               : m_pathFollower.progress() * scale >= s.value;
                if (reached) {
                    break;
                }
                tick();
                if (autonOver()) {
                    std::cerr << m_moveName << " aborted\n";
                    m_moveActive = false;
                    return false;
                }
            }
            return true;
        }
        case AutonStep::Type::CASCADE:
            m_mechanisms.cascadeTo(s.value);
            std::cerr << "Cascade to " << s.value << " deg\n";
            if (!s.waitForIt) {
                return true;
            }
            return holdUntil([this] { return m_mechanisms.cascadeThere(); }, AUTON_CASCADE_TIMEOUT_MS, "Cascade move");
        case AutonStep::Type::CASCADE_BY: {
            // from wherever it reads now, 0 if there's no reading yet
            const double from = m_mechanisms.cascadeHeightDeg().value_or(0.0);
            m_mechanisms.cascadeTo(from + s.value);
            std::cerr << "Cascade by " << s.value << " deg, from " << from << " to " << from + s.value << " deg\n";
            if (!s.waitForIt) {
                return true;
            }
            return holdUntil([this] { return m_mechanisms.cascadeThere(); }, AUTON_CASCADE_TIMEOUT_MS, "Cascade move");
        }
        case AutonStep::Type::TOGGLE:
            // a new toggle command replaces a timed spin
            m_toggleStopAt.reset();
            // if there's no state for the toggle skip the turn
            if (!m_mechanisms.toggleTurn(s.forward)) {
                std::cerr << "Toggle has no position from the brain, skipped\n";
                return true;
            }
            std::cerr << "Toggle turn " << (s.forward ? "forward" : "backward") << "\n";
            if (!s.waitForIt) {
                return true;
            }
            return holdUntil([this] { return m_mechanisms.toggleThere(); }, AUTON_TOGGLE_TIMEOUT_MS, "Toggle turn");
        case AutonStep::Type::CLAW:
            // a new claw command replaces a timed spin
            m_clawStopAt.reset();
            m_mechanisms.claw(s.claw);
            return true;
        case AutonStep::Type::TOGGLE_FOR:
            m_mechanisms.toggleSpin(s.forward);
            m_toggleStopAt = std::chrono::steady_clock::now() + std::chrono::milliseconds(static_cast<int>(s.value));
            std::cerr << "Toggle spin " << (s.forward ? "forward" : "backward") << " for " << s.value << " ms\n";
            // if it waits hold until tick() has stopped it
            if (!s.waitForIt) {
                return true;
            }
            return holdUntil([this] { return !m_toggleStopAt; }, static_cast<int>(s.value) + 1000, "Toggle spin");
        case AutonStep::Type::CLAW_FOR:
            m_mechanisms.claw(s.claw);
            m_clawStopAt = std::chrono::steady_clock::now() + std::chrono::milliseconds(static_cast<int>(s.value));
            std::cerr << "Claw spin for " << s.value << " ms\n";
            // if it waits hold until tick() has stopped it
            if (!s.waitForIt) {
                return true;
            }
            return holdUntil([this] { return !m_clawStopAt; }, static_cast<int>(s.value) + 1000, "Claw spin");
        case AutonStep::Type::WAIT:
            return holdUntil([] { return false; }, static_cast<int>(s.value));
        case AutonStep::Type::MEASURE_TRACK_WIDTH:
            return measureTrackWidth(static_cast<int>(s.value));
        case AutonStep::Type::DRIVE_FOR: {
            if (RobotDrive::MODE != kinematics::DriveMode::DIFF) {
                std::cerr << "Drive for needs a diff drive, skipped\n";
                return true;
            }
            std::cerr << "Drive left " << s.leftVolts << " V right " << s.rightVolts << " V for " << s.value << " ms\n";
            const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(static_cast<int>(s.value));
            // sent every tick so it holds, no holdDrive() here, that would stop the drive
            while (std::chrono::steady_clock::now() < end) {
                m_mechanisms.driveSides(s.leftVolts * 1000.0, s.rightVolts * 1000.0);
                tick();
                if (autonOver()) {
                    m_pathFollower.stop();
                    return false;
                }
            }
            m_pathFollower.stop();
            return true;
        }
    }
    return true;
}

// ! TAi move to tuning folder
bool Autonomous::measureTrackWidth(int turns) {
    if (RobotDrive::MODE != kinematics::DriveMode::DIFF || !m_headingIncrement) {
        std::cerr << "Track width test needs a diff drive and the IMU, skipped\n";
        return true;
    }
    // drive IMEs are radians at the motor output, times the gearing and wheel radius gives inches
    const double inPerRadLeft = driveGearRatio(0) * DRIVE_WHEEL_DIAMETER_INCHES / 2.0;
    const double inPerRadRight = driveGearRatio(1) * DRIVE_WHEEL_DIAMETER_INCHES / 2.0;
    const uint8_t left = packets::driveSlot(0);
    const uint8_t right = packets::driveSlot(1);

    // least-squares sums for (left - right travel) = width * heading change
    double sumDiffTimesTheta = 0.0;
    double sumThetaSquared = 0.0;

    for (int i = 0; i < turns; i++) {
        if (!holdUntil([] { return false; }, AUTON_TRACK_WIDTH_SETTLE_MS)) {
            return false;
        }
        std::optional<SerialLink::Sample> start = m_link.latestSample();
        if (!start || start->imeRad.size() <= right) {
            std::cerr << "Track width test has no state from the brain, stopped\n";
            return true;
        }

        // add up the IMU heading change between each new sample and the one before
        SerialLink::Sample last = *start;
        double dTheta = 0.0;
        bool imuOk = true;
        const auto accumulate = [&] {
            const std::optional<SerialLink::Sample> sample = m_link.latestSample();
            if (!sample || sample->tNanoUs <= last.tNanoUs || sample->imeRad.size() <= right) {
                return;
            }
            const std::optional<double> increment = m_headingIncrement(last.tNanoUs, sample->tNanoUs);
            if (increment) {
                dTheta += *increment;
            }
            else {
                imuOk = false;
            }
            last = *sample;
        };
        const auto keepGoing = [&] {
            tick();
            accumulate();
            return !autonOver();
        };

        // turn +90 then -90 deg in turn, then settle while still counting
        const double delta = (i % 2 == 0) ? PI / 2.0 : -PI / 2.0;
        while (!m_pathFollower.setTurnBy(delta)) {
            m_pathFollower.stop();
            if (!keepGoing()) {
                return false;
            }
        }
        while (!m_pathFollower.step()) {
            if (!keepGoing()) {
                return false;
            }
        }
        const auto settleEnd = std::chrono::steady_clock::now() + std::chrono::milliseconds(AUTON_TRACK_WIDTH_SETTLE_MS);
        while (std::chrono::steady_clock::now() < settleEnd) {
            m_pathFollower.stop();
            if (!keepGoing()) {
                return false;
            }
        }

        // if the IMU missed part of the turn or it barely turned skip this one
        if (!imuOk || std::abs(dTheta) < 0.1) {
            std::cerr << "Track width turn " << i + 1 << " skipped, IMU " << (imuOk ? "saw too little turn" : "missed samples") << "\n";
            continue;
        }
        const double dLeft = (last.imeRad[left] - start->imeRad[left]) * inPerRadLeft;
        const double dRight = (last.imeRad[right] - start->imeRad[right]) * inPerRadRight;
        sumDiffTimesTheta += (dLeft - dRight) * dTheta;
        sumThetaSquared += dTheta * dTheta;
        std::fprintf(stderr, "Track width turn %d/%d: left %.3f in, right %.3f in, heading %.4f rad -> %.3f in, all turns %.4f in\n",
                     i + 1, turns, dLeft, dRight, dTheta, (dLeft - dRight) / dTheta, sumDiffTimesTheta / sumThetaSquared);
    }

    if (sumThetaSquared > 0.0) {
        std::fprintf(stderr, "Track width: %.4f in (TRACK_WIDTH is %.4f)\n", sumDiffTimesTheta / sumThetaSquared, TRACK_WIDTH);
    }
    else {
        std::cerr << "Track width test had no good turns\n";
    }
    return true;
}

void Autonomous::run() {
    m_pathFollower.stop();
    m_mechanisms.stop();
    while (!shutdownRequested()) {
        // outside an enabled autonomous the brain or the field owns the drive
        waitForAuton();
        if (shutdownRequested()) {
            break;
        }

        // pick red or blue from the brain's screen, red if there's no state
        if (m_link.alliance() == packets::Alliance::BLUE) {
            m_active = &m_blue;
        }
        else {
            m_active = &m_red;
        }
        std::cerr << "Autonomous started (" << (m_active == &m_blue ? "blue" : "red") << ")\n";
        // reseed the pose at the alliance's start before the first step
        if (m_onStart) {
            m_onStart(m_active->startPose);
            m_seededAlliance = m_active == &m_blue ? packets::Alliance::BLUE : packets::Alliance::RED;
        }
        // take up the cascade's slack while the first path drives, heights are from the taut string
        m_mechanisms.startWindIn();
        m_linkLost = false;
        bool finished = false;
        // if the brain has a tuning routine armed run it instead of the routine steps
        const std::optional<TuningId> tuningId = m_tuning ? m_tuning->armed() : std::nullopt;
        if (tuningId) {
            m_tuning->run(*tuningId, [this] { return autonOver(); });
        }
        else {
            finished = true;
            for (const AutonStep& s : m_active->routine) {
                if (!runStep(s)) {
                    finished = false;
                    break;
                }
            }
        }
        // if the last move was async let it finish
        if (finished) {
            waitForMove();
        }
        m_moveActive = false;

        // hold still until this autonomous period ends, then stop the mechanisms for the next one
        waitForAutonEnd();
        clearTimedStops();
        m_mechanisms.stop();
        std::cerr << "Autonomous ended\n";
    }
    m_pathFollower.stop();
    m_mechanisms.stop();
}
