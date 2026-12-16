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

#include "config/constants/odomConstants.hpp"
#include "config/constants/tuningConstants.hpp"
#include "localization/imu/bno085.hpp"
#include "utils/helpers.hpp"
#include "config/constants/mathConstants.hpp"

namespace {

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
    for (int attempt = 1; attempt <= IMU_TURNS_START_TRIES && !started; ++attempt) {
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
    HeadingSource::Chain chain; // last heading answer, so the increments add up exactly
    Ticker ticker(IMU_TURNS_PRINT_PERIOD_SEC);
    while (!shutdownRequested()) {
        ticker.wait();
        const int64_t now = nowUs() - static_cast<int64_t>(TUNING_IMU_READ_LAG_SEC * 1e6);

        // if counting hasn't started start once the IMU answers for the last tick
        if (!lastUs) {
            const int64_t tickUs = static_cast<int64_t>(IMU_TURNS_PRINT_PERIOD_SEC * 1e6);
            if (imu.headingIncrement(now - tickUs, now, chain)) {
                lastUs = now;
                std::printf("\rcounting from here, start turning now                \n");
            }
            else {
                std::printf("\rwaiting for the IMU, keep the robot still...   ");
            }
            std::fflush(stdout);
            continue;
        }

        const std::optional<double> step = imu.headingIncrement(*lastUs, now, chain);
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
        const double deg = turnedRad * DEG_PER_RAD;
        std::printf("\rturned %+10.2f deg (%+.3f turns)   ", deg, deg / 360.0);

        // if the IMU didn't answer print why on its own line, the chip's accuracy and motion state and the driver's counts
        if (!step) {
            const BNO085::Health h = imu.health();
            std::printf("\nno IMU answer: accuracy %u (trusted from %u), stability %u, %.0f reports/s, read errors %u, "
                        "resets %u, chip resets %u, skipped %u, sync faults %u\n",
                        h.accuracy, NANO_IMU_ACCURACY_TRUSTED, h.stability, h.lastRateHz, h.readErrors, h.resets,
                        h.chipResets, h.reportsSkipped, h.syncFaults);
        }
        std::fflush(stdout);
    }

    // the total, the nearest whole turns and how far off they are
    const double deg = turnedRad * DEG_PER_RAD;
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
