#pragma once

#include <chrono>
#include <cstddef>
#include <functional>
#include <optional>
#include <vector>

#include "autonomous/autonStep.hpp"
#include "autonomous/mechanisms.hpp"
#include "motion/control/motionController.hpp"
#include "motion/pathFollower.hpp"
#include "motion/pathing/arclengthSplining.hpp"
#include "protocol/serial.hpp"
#include "tuning/tuningRunner.hpp"
#include "utils/helpers.hpp"

/**
 * @class Autonomous
 * @brief runs the routine's steps during each autonomous period the brain reports
 */
class Autonomous {
    public:
        /// @brief called once at the start of each autonomous period with the alliance's start pose
        using StartCallback = std::function<void(const Pose&)>;

        /**
         * @struct AllianceAuton
         * @brief What one alliance runs. Blue's is red's rotated 180 deg about the field center, docs/FIELD_FRAME.md.
         */
        struct AllianceAuton {
            std::vector<ALS_Path> paths; ///< paths from the path file, step::path() picks one by index
            std::vector<PathFlag> flags; ///< direction of each path, same order as paths
            Pose startPose{0.0, 0.0, 0.0}; ///< first point of the first path with its heading
            std::vector<AutonStep> routine; ///< steps to run in order. empty runs every path in order
        };

        /// @brief IMU heading change between two steady_clock times (us), CW+ rad, nothing if the IMU doesn't have it
        using HeadingIncrement = std::function<std::optional<double>(int64_t, int64_t)>;

        /**
         * @param pathFollower follower to drive the paths, straights and turns with
         * @param mechanisms the cascade, toggle and claw
         * @param link brain link, read for the competition state
         * @param red what runs when the brain's screen has red picked
         * @param blue what runs when it has blue picked
         * @param onStart called with the alliance's start pose when each autonomous period starts, before the first step
         * @param headingIncrement IMU heading change for step::measureTrackWidth(), which is skipped without it
         * @param tuning runs the routine armed on the brain's screen instead of the routine steps. nullptr for none
         */
        Autonomous(PathFollower& pathFollower, Mechanisms& mechanisms, const SerialLink& link, AllianceAuton red, AllianceAuton blue,
                   StartCallback onStart = {}, HeadingIncrement headingIncrement = {}, TuningRunner* tuning = nullptr);

        /**
         * @brief Loads what one alliance runs. If NANO_TEST_PATH_FILE is where the program runs it loads that file with
         * no routine so every path runs, else NANO_PATH_FILE and autonRoutine().
         *
         * @param alliance Alliance to load for, blue's paths are rotated 180 deg about the field center.
         * @return The alliance's paths, start pose and routine. paths is empty if the file had none.
         */
        static AllianceAuton loadAuton(packets::Alliance alliance);

        /**
         * @brief runs until shutdown is requested: waits for autonomous, runs every step, holds still until it ends
         * @note leaves the drive and the mechanisms stopped when it returns
         */
        void run();

    private:
        /**
         * @brief whether the brain reports an enabled autonomous period
         */
        bool enabled() const;

        /**
         * @brief whether the current autonomous period is over
         * @returns true on shutdown, or when the brain reports it's no longer in an enabled autonomous.
         *          false while no state arrives (a link dropout pauses the routine)
         */
        bool autonOver();

        /**
         * @brief holds the drive stopped until an enabled autonomous starts (or shutdown)
         *
         * If the alliance on the brain's screen changes it reseeds the pose at that alliance's start pose.
         */
        void waitForAuton();

        /**
         * @brief holds the drive stopped until the autonomous period is over (or shutdown)
         */
        void waitForAutonEnd();

        /**
         * @brief runs one step
         * @param s the step
         * @returns false if autonomous ended or shutdown was requested first
         */
        bool runStep(const AutonStep& s);

        /**
         * @brief marks the path, straight or turn just loaded into the follower as running, so tick() steps it
         * @param name what's running, for the log
         * @param async true goes back to the routine right away, false waits until it's done
         * @param loose true ends it without its settle, PathFollower::setLoose()
         * @param settleS its own settle timeout (s), 0 keeps PATH_SETTLE_TIMEOUT_S, PathFollower::setSettleTimeout()
         * @returns false if autonomous ended or shutdown was requested first
         */
        bool startMove(const char* name, bool async, bool loose = false, double settleS = 0.0);

        /**
         * @brief waits until the running move is done. a short link dropout pauses it
         * @returns false if autonomous ended or shutdown was requested first
         */
        bool waitForMove();

        /**
         * @brief stops the drive if no move is running, so a wait doesn't cut off an async move
         */
        void holdDrive();

        /**
         * @brief waits until done() is true or a timeout runs out, with the drive held by holdDrive()
         * @param done returns true once the wait is over
         * @param timeoutMs longest to wait (ms)
         * @param what what's being waited for, logged if the timeout runs out first. nullptr for a plain wait, which
         * is meant to run to its timeout
         * @returns false if autonomous ended or shutdown was requested first. a timeout still returns true, the routine goes on
         */
        bool holdUntil(const std::function<bool()>& done, int timeoutMs, const char* what = nullptr);

        /**
         * @brief waits for the next tick, steps the running move, then stops the toggle or the claw if its timed spin is over
         */
        void tick();

        /**
         * @brief forgets the toggle's and the claw's timed stops, for the end of an autonomous
         */
        void clearTimedStops();

        /**
         * @brief step::measureTrackWidth(): turns +90 and -90 deg in turn and prints the least-squares track width
         * @param turns number of turns
         * @returns false if autonomous ended or shutdown was requested first
         */
        bool measureTrackWidth(int turns);

        PathFollower& m_pathFollower; /**< drives the paths, straights and turns */
        Mechanisms& m_mechanisms; ///< the cascade, toggle and claw
        const SerialLink& m_link; /**< competition state */
        StartCallback m_onStart; /**< called when autonomous starts */
        HeadingIncrement m_headingIncrement; ///< IMU heading change, for measureTrackWidth()
        TuningRunner* m_tuning; /**< runs the brain's armed tuning routine, nullptr for none */
        AllianceAuton m_red; ///< what runs on red
        AllianceAuton m_blue; ///< what runs on blue
        const AllianceAuton* m_active = &m_red; ///< the one the running auton uses, picked when it starts
        packets::Alliance m_seededAlliance = packets::Alliance::RED; ///< alliance whose start pose the pose was last seeded at, main() seeds red
        Ticker m_ticker; /**< one tick per MPC_SAMPLE_PERIOD */
        bool m_linkLost = false; /**< no state from the brain right now, for the lost/back messages */
        bool m_moveActive = false; ///< a path, straight or turn is running and tick() steps it
        const char* m_moveName = ""; ///< what's running, for the log
        std::optional<std::chrono::steady_clock::time_point> m_toggleStopAt; ///< when a timed toggle spin stops, nothing if none is running
        std::optional<std::chrono::steady_clock::time_point> m_clawStopAt; ///< when a timed claw spin stops, nothing if none is running
};
