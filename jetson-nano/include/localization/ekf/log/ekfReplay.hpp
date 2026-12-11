#pragma once

#include <cstddef>

#include "localization/ekf/fullEkf.hpp"
#include "localization/ekf/log/ekfLogReader.hpp"

/**
 * @brief What a replay produced, and how far it was from the logged run.
 */
struct ReplayResult {
    EkfLog out; ///< every stream the replayed filters wrote, same format as a robot log
    std::size_t headingMisses = 0; ///< heading intervals the adapter asked for that weren't logged
    std::size_t mainCompared = 0; ///< main.csv rows matched by time between the log and the replay
    double maxPoseDiff = 0.0; ///< largest |replayed - logged| over x, y (in) and theta (rad) of matched main rows
};

/**
 * @brief Runs a log through OdomInputAdapter -> OdomEkf -> FullEkf (#178 -> #179 -> #180) in one thread.
 *
 * Same input, same output: no clocks or threads are read, measurements are submitted right before
 * the predict() whose cycle they were logged in, and resets are applied before the first sample at
 * or after their time. On a robot log maxPoseDiff should be 0. A nonzero value means the code under
 * replay differs from the code that ran, or a reset landed in a different cycle.
 *
 * The robot only logs while enabled, so the log is split into segments at each RESUME event. Each
 * segment is replayed on its own: odom_ekf_ is restored from the segment's first odom.csv row,
 * main_ekf_ starts from the segment's first reset (every auton start resets it), and rows before
 * that reset are skipped.
 */
class EkfReplay {
public:
    /**
     * @brief Sets up the filters the replay runs.
     *
     * @param noise main_ekf_ settings, the robot's defaults unless a tuning run changes them.
     */
    explicit EkfReplay(const FullEkfNoise& noise = FullEkfNoise{});

    /**
     * @brief Replays one log from the start. Can be called again for another log.
     *
     * @param in Log read with readEkfLog().
     * @return ReplayResult Replayed streams and the comparison against the logged main_ekf_.
     */
    ReplayResult run(const EkfLog& in);

private:
    FullEkfNoise m_noise; ///< main_ekf_ settings for every run()
};
