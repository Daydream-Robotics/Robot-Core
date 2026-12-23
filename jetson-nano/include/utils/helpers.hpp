#pragma once
#include <chrono>
#include <cstdint>

/* - - - - - - - - - - - - - - [SHUTDOWN] - - - - - - - - - - - - - - */

/**
 * @brief makes SIGINT (Ctrl+C) and SIGTERM request a clean shutdown instead of killing the program
 */
void installShutdownHandlers();

/**
 * @brief whether a shutdown was requested
 * @returns true after SIGINT or SIGTERM
 */
bool shutdownRequested();

/**
 * @brief asks for the same clean shutdown as SIGINT or SIGTERM, from inside the program
 */
void requestShutdown();

/* - - - - - - - - - - - - - - [TIMING] - - - - - - - - - - - - - - */

namespace utils {

/**
 * @brief The steady clock now, the clock the scans, the EKF and the link use.
 *
 * @return int64_t Microseconds since the steady clock's start point.
 */
inline int64_t nowUs() {
    return std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

}

/**
 * @class Ticker
 * @brief fixed-rate loop timer
 */
class Ticker {
    public:
        /**
         * @param periodSeconds time between ticks in seconds
         */
        explicit Ticker(double periodSeconds);

        /**
         * @brief sleeps until the next tick
         * @note if a step ran long, restarts the schedule instead of running steps back to back
         */
        void wait();

    private:
        std::chrono::steady_clock::duration m_period; /**< time between ticks */
        std::chrono::steady_clock::time_point m_next; /**< when the current tick started */
};
