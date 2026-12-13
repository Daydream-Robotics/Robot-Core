// IMU heading scale check by hand, runs on the Nano without the brain (#193).
//
//   imu_turns
//
// Reads the BNO085 and prints the heading turned since it started, CW+. Put the robot on its tape mark,
// start this, turn the robot by hand a whole number of turns, put it back on the mark and press Ctrl+C.
// The printed total against 360 * turns is the IMU's heading scale error. Stop MPCController first, both
// can't read the IMU at once.

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <optional>

#include "config/constants.h"
#include "localization/imu/bno085.hpp"
#include "utils/helpers.hpp"

namespace {

/// @brief how often the running total is printed (s)
constexpr double PRINT_PERIOD_SEC = 0.1;

/// @brief tries to start the BNO085 before giving up
constexpr int START_TRIES = 3;

/// @brief how far behind now the heading is read, so it's inside the IMU's history (us)
constexpr int64_t READ_LAG_US = 50000;

/**
 * @brief Nano steady_clock time, the clock headingIncrement() uses.
 *
 * @return int64_t Time (us).
 */
int64_t nowUs() {
    return std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

}

int main() {
    installShutdownHandlers();

    // start the IMU, a few tries since a reset can fail once
    BNO085 imu(BNO085::Config{});
    bool started = false;
    for (int attempt = 1; attempt <= START_TRIES && !started; ++attempt) {
        started = imu.start();
    }
    if (!started) {
        std::fprintf(stderr, "Could not start the BNO085, is MPCController still running?\n");
        return 1;
    }

    std::printf("Keep the robot still on its mark until it says to start turning. Turn it by hand a whole number of "
                "turns, back onto its mark, then press Ctrl+C.\n");

    // add up the heading increments, keeping the last time when the IMU has no answer so the next one covers the gap
    double turnedRad = 0.0;
    std::optional<int64_t> lastUs;
    Ticker ticker(PRINT_PERIOD_SEC);
    while (!shutdownRequested()) {
        ticker.wait();
        const int64_t now = nowUs() - READ_LAG_US;

        // if counting hasn't started start once the IMU answers for the last tick
        if (!lastUs) {
            const int64_t tickUs = static_cast<int64_t>(PRINT_PERIOD_SEC * 1e6);
            if (imu.headingIncrement(now - tickUs, now)) {
                lastUs = now;
                std::printf("\rcounting from here, start turning now                \n");
            }
            else {
                std::printf("\rwaiting for the IMU, keep the robot still...   ");
            }
            std::fflush(stdout);
            continue;
        }

        const std::optional<double> step = imu.headingIncrement(*lastUs, now);
        if (step) {
            turnedRad += *step;
            lastUs = now;
        }

        // if the gap has fallen out of the IMU's history stop, the turns in it are lost
        if (!step && static_cast<double>(now - *lastUs) * 1e-6 > NANO_IMU_HISTORY_SEC) {
            std::printf("\nThe IMU had no heading for over %.1f s, the total is incomplete. Run it again.\n",
                        NANO_IMU_HISTORY_SEC);
            break;
        }
        const double deg = turnedRad * 180.0 / M_PI;
        std::printf("\rturned %+10.2f deg (%+.3f turns)%s   ", deg, deg / 360.0, step ? "" : ", no IMU answer");
        std::fflush(stdout);
    }

    // the total, the nearest whole turns and how far off they are
    const double deg = turnedRad * 180.0 / M_PI;
    const double turns = std::round(deg / 360.0);
    std::printf("\n\nturned %+.2f deg", deg);
    if (turns != 0.0) {
        const double errorDeg = deg - 360.0 * turns;
        std::printf(", nearest %+.0f turns, off by %+.2f deg (%+.3f%%)", turns, errorDeg, 100.0 * errorDeg / (360.0 * turns));
    }
    std::printf("\nIf the robot is exactly on its mark, that's the IMU's heading scale error.\n");

    imu.stop();
    return 0;
}
