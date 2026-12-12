#include "autonomous/autonomous.hpp"

#include "config/constants.h"

#include <chrono>
#include <cmath>
#include <iostream>
#include <utility>

Autonomous::Autonomous(PathFollower& pathFollower, Mechanisms& mechanisms, const SerialLink& link, const std::vector<ALS_Path>& paths,
                       const std::vector<PathFlag>& flags, std::vector<AutonStep> routine, StartCallback onStart)
    : m_pathFollower(pathFollower), m_mechanisms(mechanisms), m_link(link), m_onStart(std::move(onStart)), m_paths(paths),
      m_flags(flags), m_routine(std::move(routine)), m_ticker(MPC_SAMPLE_PERIOD) {
    // if there's no routine run every path in order
    if (m_routine.empty()) {
        for (std::size_t i = 0; i < m_paths.size(); i++) {
            m_routine.push_back(step::path(i));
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
        m_pathFollower.stop();
        m_ticker.wait();
    }
}

void Autonomous::waitForAutonEnd() {
    while (!autonOver()) {
        m_pathFollower.stop();
        m_ticker.wait();
    }
}

bool Autonomous::runMove(const char* name) {
    // while the link is down step() holds the drive stopped and keeps the progress
    while (!m_pathFollower.step()) {
        m_ticker.wait();
        if (autonOver()) {
            std::cerr << name << " aborted\n";
            return false;
        }
    }
    std::cerr << name << " done\n";
    return true;
}

bool Autonomous::holdUntil(const std::function<bool()>& done, int timeoutMs) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    while (!done() && std::chrono::steady_clock::now() < end) {
        m_pathFollower.stop();
        m_ticker.wait();
        if (autonOver()) {
            return false;
        }
    }
    return true;
}

bool Autonomous::runStep(const AutonStep& s) {
    switch (s.type) {
        case AutonStep::Type::PATH: {
            const auto index = static_cast<std::size_t>(s.value);
            // if the index isn't a path in the file skip it
            if (index >= m_paths.size()) {
                std::cerr << "Path " << index << " isn't in the path file (" << m_paths.size() << " paths), skipped\n";
                return true;
            }
            const PathFlag flag = index < m_flags.size() ? m_flags[index] : PathFlag::FORWARDS;
            std::cerr << "Path " << index << " started" << (flag == PathFlag::REVERSE ? " (reverse)" : "") << "\n";
            m_pathFollower.setPath(m_paths[index], flag);
            return runMove("Path");
        }
        case AutonStep::Type::STRAIGHT:
            // if there's no pose yet hold until there is one
            while (!m_pathFollower.setStraight(s.value)) {
                m_pathFollower.stop();
                m_ticker.wait();
                if (autonOver()) {
                    return false;
                }
            }
            std::cerr << "Straight " << s.value << " in started\n";
            return runMove("Straight");
        case AutonStep::Type::TURN:
            // if there's no pose yet hold until there is one
            while (!m_pathFollower.setTurn(s.value * M_PI / 180.0)) {
                m_pathFollower.stop();
                m_ticker.wait();
                if (autonOver()) {
                    return false;
                }
            }
            std::cerr << "Turn to " << s.value << " deg started\n";
            return runMove("Turn");
        case AutonStep::Type::CASCADE:
            m_mechanisms.cascadeTo(s.value);
            std::cerr << "Cascade to " << s.value << " deg\n";
            if (!s.waitForIt) {
                return true;
            }
            return holdUntil([this] { return m_mechanisms.cascadeThere(); }, AUTON_CASCADE_TIMEOUT_MS);
        case AutonStep::Type::TOGGLE:
            // if there's no state for the toggle skip the turn
            if (!m_mechanisms.toggleTurn(s.forward)) {
                std::cerr << "Toggle has no position from the brain, skipped\n";
                return true;
            }
            std::cerr << "Toggle turn " << (s.forward ? "forward" : "backward") << "\n";
            if (!s.waitForIt) {
                return true;
            }
            return holdUntil([this] { return m_mechanisms.toggleThere(); }, AUTON_TOGGLE_TIMEOUT_MS);
        case AutonStep::Type::CLAW:
            m_mechanisms.claw(s.claw);
            return true;
        case AutonStep::Type::WAIT:
            return holdUntil([] { return false; }, static_cast<int>(s.value));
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

        std::cerr << "Autonomous started\n";
        // reseed the pose before the first step
        if (m_onStart) {
            m_onStart();
        }
        m_linkLost = false;
        for (const AutonStep& s : m_routine) {
            if (!runStep(s)) {
                break;
            }
        }

        // hold still until this autonomous period ends, then stop the mechanisms for the next one
        waitForAutonEnd();
        m_mechanisms.stop();
        std::cerr << "Autonomous ended\n";
    }
    m_pathFollower.stop();
    m_mechanisms.stop();
}
