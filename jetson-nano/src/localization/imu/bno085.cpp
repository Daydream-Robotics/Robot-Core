#include "localization/imu/bno085.hpp"

#include "config/constants/nanoConstants.hpp"
#include "config/constants/odomConstants.hpp"
#include "utils/mathHelpers.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <iostream>
#include <thread>
#include <utility>

#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <unistd.h>

namespace {

// SHTP and SH-2 values
// SHTP channels
constexpr uint8_t CH_EXECUTABLE = 1; // reset in, reset complete out
constexpr uint8_t CH_CONTROL = 2; // commands, feature settings, product ID
constexpr uint8_t CH_REPORTS = 3; // sensor reports
constexpr uint8_t CH_WAKE_REPORTS = 4; // sensor reports enabled as wake-up sensors

// executable channel
constexpr uint8_t EXEC_RESET = 0x01; // host -> chip: soft reset
constexpr uint8_t EXEC_RESET_COMPLETE = 0x01; // chip -> host: finished booting

// control channel report IDs
constexpr uint8_t COMMAND_RESPONSE = 0xF1;
constexpr uint8_t COMMAND_REQUEST = 0xF2;
constexpr uint8_t PRODUCT_ID_RESPONSE = 0xF8;
constexpr uint8_t PRODUCT_ID_REQUEST = 0xF9;
constexpr uint8_t GET_FEATURE_RESPONSE = 0xFC;
constexpr uint8_t SET_FEATURE = 0xFD;

// command IDs
constexpr uint8_t CMD_SAVE_DCD = 0x06; // save calibration (dynamic calibration data) to the chip's flash
constexpr uint8_t CMD_ME_CALIBRATION = 0x07; // pick which sensors the chip calibrates while running

// input report IDs
constexpr uint8_t TIMESTAMP_REBASE = 0xFA;
constexpr uint8_t BASE_TIMESTAMP = 0xFB;
constexpr uint8_t GAME_ROTATION_VECTOR = 0x08; // gyro + accel quaternion, no magnetometer
constexpr uint8_t STABILITY_CLASSIFIER = 0x13;

constexpr int STABILITY_RATE_HZ = 10;
constexpr int MAX_CALIBRATION_SAVE_ATTEMPTS = 3; // cap retries on CMD_SAVE_DCD if the chip rejects it

// clock sync fault checks, run once a second in the health check
constexpr int SYNC_FAULT_HOLD_CHECKS = 3; // seconds a fault must be seen in a row before it's raised, and absent to clear
constexpr int SYNC_FAULT_REPEAT_CHECKS = 10; // seconds between repeats of an active fault's error
constexpr int SYNC_FAULT_WARMUP_CHECKS = 5; // seconds after start() before the period check, so the fit window fills
constexpr double SYNC_SHARED_SEQUENCE_TOLERANCE = 0.3; // IMU-SYNC-01 when skipped a second is within 30% of STABILITY_RATE_HZ
constexpr double SYNC_DROPPED_FRACTION = 0.05; // IMU-SYNC-02 when over 5% of a second's heading reports were skipped
constexpr double SYNC_PERIOD_TOLERANCE = 0.01; // IMU-SYNC-03 when the fit is over 1% off, the crystal is good to 0.005%
constexpr double SYNC_CLAMPED_FRACTION = 0.2; // IMU-SYNC-04 when over 20% of a second's stamps were held to the read time

// error code and what to do for each SyncFault bit, in bit order
constexpr const char* SYNC_FAULT_TEXT[BNO085::SYNC_FAULT_COUNT][2] = {
    {"IMU-SYNC-01", "about one heading report skipped per stability report. the chip's sequence number likely counts every "
                    "sensor's reports, not each sensor's, so the clock sync's report count is wrong. adjust ImuClockSync to "
                    "unwrap per sensor, or turn off the stability classifier"},
    {"IMU-SYNC-02", "many heading reports skipped. reads are falling behind or packets are lost, check NANO_IMU_POLL_HZ, "
                    "read errors, and the I2C bus"},
    {"IMU-SYNC-03", "fitted heading report period is far from the one the chip confirmed. the sequence numbers don't step "
                    "once per report, or the host clock is off. stamps fall back to the confirmed period only past 10%"},
    {"IMU-SYNC-04", "many stamps came out newer than their read and were held to it. the fit's offset is off, check "
                    "halfPollUs against NANO_IMU_POLL_HZ and the base timestamp handling"},
};
constexpr double Q14 = 1.0 / (1 << 14); // quaternion fixed point scale
constexpr size_t MAX_PACKET = 4096; // larger lengths mean a bad read (a floating bus reads 0x7FFF)


/**
 * @brief Current steady_clock time.
 *
 * @return int64_t Microseconds since a fixed point.
 */
int64_t nowUs() {
    return std::chrono::duration_cast<std::chrono::microseconds>(
               std::chrono::steady_clock::now().time_since_epoch()).count();
}

/**
 * @brief Reads a little-endian int16.
 *
 * @param p First byte.
 * @return int16_t The value.
 */
int16_t le16(const uint8_t* p) {
    return static_cast<int16_t>(p[0] | (p[1] << 8));
}

/**
 * @brief Reads a little-endian int32.
 *
 * @param p First byte.
 * @return int32_t The value.
 */
int32_t le32(const uint8_t* p) {
    return static_cast<int32_t>(static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
                                (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24));
}

/**
 * @brief Length of an input report, so the parser can find the next one in a packet.
 *
 * @param id Report ID.
 * @return size_t Bytes including the ID, 0 for a report this driver doesn't enable.
 */
size_t reportLength(uint8_t id) {
    switch (id) {
        case TIMESTAMP_REBASE:
        case BASE_TIMESTAMP:
            return 5;
        case GAME_ROTATION_VECTOR:
            return 12;
        case STABILITY_CLASSIFIER:
            return 6;
        default:
            return 0;
    }
}


} 

BNO085::BNO085(Config cfg) : m_cfg(std::move(cfg)) {}

BNO085::~BNO085() {
    // join the read thread first so it can't touch the bus after it's closed
    stop();
    // -1 means the bus was never opened (or is closed)
    if (m_fd >= 0) {
        close(m_fd);
        m_fd = -1;
    }
}

bool BNO085::start() {
    // already running
    if (m_running) {
        return true;
    }

    // the static asserts only cover the NANO_IMU defaults, so check a caller's own Config here
    if (m_cfg.rateHz <= 0 || m_cfg.rateHz > 400) {
        std::fprintf(stderr, "[bno085] rateHz %d out of range (1-400)\n", m_cfg.rateHz);
        return false;
    }
    if (m_cfg.pollHz < m_cfg.rateHz || m_cfg.pollHz > 2000) {
        std::fprintf(stderr, "[bno085] pollHz %d must be between rateHz and 2000\n", m_cfg.pollHz);
        return false;
    }
    if (m_cfg.historySec * m_cfg.rateHz < 2) {
        std::fprintf(stderr, "[bno085] historySec %.3f too short, need at least 2 samples\n", m_cfg.historySec);
        return false;
    }
    if (m_cfg.maxReadErrors < 1 || m_cfg.reportTimeoutMs * m_cfg.rateHz <= 1000) {
        std::fprintf(stderr, "[bno085] maxReadErrors must be at least 1 and reportTimeoutMs longer than one report\n");
        return false;
    }


    // open the I2C bus
    m_fd = open(m_cfg.device.c_str(), O_RDWR);
    if (m_fd < 0) {
        const int err = errno;
        std::fprintf(stderr, "[bno085] can't open %s: %s\n", m_cfg.device.c_str(), std::strerror(err));
        return false;
    }
    // point later reads/writes on this handle at the BNO085's address
    if (ioctl(m_fd, I2C_SLAVE, m_cfg.address) < 0) {
        const int err = errno;
        const char* hint = (err == EBUSY) ? " (claimed by a kernel driver? check i2cdetect -l / unbind it)" : "";
        std::fprintf(stderr, "[bno085] can't select address 0x%02X on %s: %s%s\n", m_cfg.address, m_cfg.device.c_str(), std::strerror(err), hint);
        close(m_fd);
        m_fd = -1;
        return false;
    }

    // reset history and validity under m_mutex so concurrent headingIncrement() calls cannot race
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_health.valid = false;
        m_health.accuracy = 0;
        ++m_historyGeneration;
        m_history.assign(static_cast<size_t>(m_cfg.historySec * m_cfg.rateHz), ThetaSample{});
        m_historyHead = 0;
        m_historyCount = 0;
    }

    // report times from this Config's rate and poll period, the period is updated once the chip confirms it
    m_clockSync = ImuClockSync(1'000'000.0 / m_cfg.rateHz, 500'000 / m_cfg.pollHz, NANO_IMU_SYNC_WINDOW, NANO_IMU_SYNC_MIN_SAMPLES);
    m_confirmedPeriodUs = 1'000'000.0 / m_cfg.rateHz;
    m_lastSkippedLogged = 0;
    m_healthChecks = 0;
    m_periodLogged = false;
    m_lastClampedLogged = 0;
    m_syncFaults = 0;
    for (int i = 0; i < SYNC_FAULT_COUNT; ++i) {
        m_faultSeen[i] = 0;
        m_faultClear[i] = 0;
        m_faultLogAge[i] = 0;
    }

    m_haveYaw = false;
    m_errorStreak = 0;
    m_calibrationSaved = false;
    m_saveAttempts = 0;
    m_nextSaveCheck = 0;

    m_running = true;

    if (!resetAndConfigure()) {
        // the chip isn't answering, so close the bus
        m_running = false;
        close(m_fd);
        m_fd = -1;
        return false;
    }

    // run() on this object in its own thread
    m_thread = std::thread(&BNO085::run, this);
    return true;
}

bool BNO085::startWithRetry(const std::function<bool()>& stopRequested) {
    for (int attempt = 1; attempt <= NANO_IMU_START_TRIES; ++attempt) {
        if (stopRequested && stopRequested()) {
            return false;
        }
        if (start()) {
            return true;
        }
        if (attempt < NANO_IMU_START_TRIES) {
            std::cerr << "Could not start the BNO085 (try " << attempt << " of " << NANO_IMU_START_TRIES << "), retrying\n";
            std::this_thread::sleep_for(std::chrono::milliseconds(NANO_START_RETRY_MS));
        }
    }
    std::cerr << "WARNING: the BNO085 didn't start after " << NANO_IMU_START_TRIES
              << " tries, running without the IMU (odometry heading from the wheels only)\n";
    return true;
}

void BNO085::stop() {
    // tell run() to exit its loop
    m_running = false;
    // wait for the thread to finish. joinable() is false if it was never started or is already joined
    if (m_thread.joinable()) {
        m_thread.join();
    }
    // close the bus so a later start() opens a fresh handle instead of leaking this one
    if (m_fd >= 0) {
        close(m_fd);
        m_fd = -1;
    }
    invalidate();
}

std::optional<double> BNO085::headingIncrement(int64_t t0Us, int64_t t1Us) const {
    // one lock for the validity check and both lookups
    std::lock_guard<std::mutex> lock(m_mutex);
    if (!m_health.valid) {
        return std::nullopt;
    }

    // heading at both times, nothing if either is outside the history
    const std::optional<double> theta0 = thetaAt(t0Us);
    const std::optional<double> theta1 = thetaAt(t1Us);
    if (!theta0 || !theta1) {
        return std::nullopt;
    }

    // change in heading between the two times, CW+
    return *theta1 - *theta0;
}

std::optional<double> BNO085::headingIncrement(int64_t t0Us, int64_t t1Us, Chain& chain) const {
    // one lock for the validity check and both lookups
    std::lock_guard<std::mutex> lock(m_mutex);
    if (!m_health.valid) {
        return std::nullopt;
    }

    // if this continues the caller's chain reuse the heading it was given at t0, so extrapolated increments add up
    std::optional<double> theta0;
    if (chain.valid && chain.tUs == t0Us && chain.generation == m_historyGeneration) {
        theta0 = chain.theta;
    }
    else {
        theta0 = thetaAt(t0Us);
    }
    const std::optional<double> theta1 = thetaAt(t1Us);
    if (!theta0 || !theta1) {
        return std::nullopt;
    }

    // the next call from this caller starts where this one ends
    chain.valid = true;
    chain.tUs = t1Us;
    chain.theta = *theta1;
    chain.generation = m_historyGeneration;

    // change in heading between the two times, CW+
    return *theta1 - *theta0;
}

BNO085::Health BNO085::health() const {
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_health;
}

void BNO085::checkSyncFaults(double seconds, uint32_t skippedNow, uint32_t clampedNow) {
    // heading reports expected this second, from the period the chip confirmed
    const double expected = seconds * 1'000'000.0 / m_confirmedPeriodUs;
    const double skippedPerSecond = skippedNow / seconds;

    // fitted period against the confirmed one, after the fit window has filled
    const double fitted = m_clockSync.fittedPeriodUs();
    const bool fitReady = m_healthChecks >= SYNC_FAULT_WARMUP_CHECKS && std::isfinite(fitted);
    const bool periodOff =
        fitReady && std::abs(fitted - m_confirmedPeriodUs) > SYNC_PERIOD_TOLERANCE * m_confirmedPeriodUs;

    // which faults show this second. lost reports and a shared sequence both skip reports, but only a shared sequence
    // steps more than once per report, which makes the fitted period short. a shared sequence explains the period too,
    // so IMU-SYNC-03 is left for a period off with no other cause
    uint8_t seen = 0;
    const bool skipsMatchStability =
        std::abs(skippedPerSecond - STABILITY_RATE_HZ) <= SYNC_SHARED_SEQUENCE_TOLERANCE * STABILITY_RATE_HZ;
    if (skipsMatchStability && periodOff && fitted < m_confirmedPeriodUs) {
        seen |= SYNC_FAULT_SHARED_SEQUENCE;
    }
    else {
        // skips that match the stability rate wait for the fit before they're called lost reports
        if (skippedNow > SYNC_DROPPED_FRACTION * expected && (fitReady || !skipsMatchStability)) {
            seen |= SYNC_FAULT_DROPPED;
        }
        if (periodOff) {
            seen |= SYNC_FAULT_PERIOD;
        }
    }
    if (clampedNow > SYNC_CLAMPED_FRACTION * expected) {
        seen |= SYNC_FAULT_CLAMPED;
    }

    for (int i = 0; i < SYNC_FAULT_COUNT; ++i) {
        const uint8_t bit = static_cast<uint8_t>(1u << i);
        const char* code = SYNC_FAULT_TEXT[i][0];
        const bool active = (m_syncFaults & bit) != 0;
        if (seen & bit) {
            ++m_faultSeen[i];
            m_faultClear[i] = 0;
        }
        else {
            m_faultSeen[i] = 0;
            ++m_faultClear[i];
        }

        // raise once it has held, then repeat every few seconds so it stays visible in the log
        if (!active && m_faultSeen[i] >= SYNC_FAULT_HOLD_CHECKS) {
            m_syncFaults |= bit;
            m_faultLogAge[i] = 0;
            std::fprintf(stderr,
                         "[bno085] ********** ERROR %s **********\n"
                         "[bno085] %s: %s\n"
                         "[bno085] %s: skipped %.1f/s, fitted period %.1f us, confirmed %.0f us, clamped %u of %.0f\n",
                         code, code, SYNC_FAULT_TEXT[i][1], code, skippedPerSecond, fitted, m_confirmedPeriodUs,
                         clampedNow, expected);
        }
        else if (active && m_faultClear[i] >= SYNC_FAULT_HOLD_CHECKS) {
            m_syncFaults &= static_cast<uint8_t>(~bit);
            std::fprintf(stderr, "[bno085] %s cleared\n", code);
        }
        else if (active && ++m_faultLogAge[i] >= SYNC_FAULT_REPEAT_CHECKS) {
            m_faultLogAge[i] = 0;
            std::fprintf(stderr,
                         "[bno085] ERROR %s still active: skipped %.1f/s, fitted period %.1f us, confirmed %.0f us, "
                         "clamped %u of %.0f\n",
                         code, skippedPerSecond, fitted, m_confirmedPeriodUs, clampedNow, expected);
        }
    }

    std::lock_guard<std::mutex> lock(m_mutex);
    m_health.syncFaults = m_syncFaults;
}

bool BNO085::resetAndConfigure() {
    using namespace std::chrono_literals;

    // drop what the chip queued before this reset, like the reset complete from its power-on boot
    Packet stale;
    for (int i = 0; i < NANO_IMU_DRAIN_MAX_PACKETS && m_running && readPacket(stale) && !stale.payload.empty(); ++i) {
    }

    // soft reset, retried for about 1s in case the chip is still booting and NAKs the write
    bool sent = false;
    for (int i = 0; i < 10 && !sent && m_running; ++i) {
        sent = writePacket(CH_EXECUTABLE, {EXEC_RESET});
        if (!sent) {
            std::this_thread::sleep_for(100ms);
        }
    }
    // stop() was called mid-retry
    if (!m_running) {
        return false;
    }
    if (!sent) {
        std::fprintf(stderr, "[bno085] no answer at 0x%02X, check wiring and that PS0/PS1 are low (I2C mode)\n", m_cfg.address);
        return false;
    }

    // give the reset time to run so the wait below sees this reset's reset complete
    std::this_thread::sleep_for(std::chrono::milliseconds(NANO_IMU_RESET_SETTLE_MS));

    // after booting, the chip sends its advertisement and then reset complete on the executable channel
    auto resetComplete = [](const Packet& q) {
        return q.channel == CH_EXECUTABLE && q.payload[0] == EXEC_RESET_COMPLETE;
    };
    Packet p;
    if (!waitFor(1000, resetComplete, p)) {
        std::fprintf(stderr, "[bno085] chip didn't finish booting after reset\n");
        return false;
    }

    // product ID: proves an SH-2 chip is answering, and says why it last booted
    auto productId = [](const Packet& q) {
        return q.channel == CH_CONTROL && q.payload[0] == PRODUCT_ID_RESPONSE && q.payload.size() >= 16;
    };
    if (!writePacket(CH_CONTROL, {PRODUCT_ID_REQUEST, 0x00}) || !waitFor(500, productId, p)) {
        std::fprintf(stderr, "[bno085] no product ID response\n");
        return false;
    }
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_health.resetCause = p.payload[1];
    }
    std::fprintf(stderr, "[bno085] firmware %u.%u.%u, reset cause %u\n", p.payload[2], p.payload[3],
                 static_cast<unsigned>(le16(&p.payload[12])), p.payload[1]);

    m_reconfigure = false;
    return configure();
}

bool BNO085::configure() {
    // calibrate accel and gyro while running.
    // params: P0 accel, P1 gyro, P2 mag, P3 subcommand (0 = configure), P4 planar accel
    if (!sendCommand(CMD_ME_CALIBRATION, {1, 1, 0, 0, 1})) {
        return false;
    }
    Packet p;
    auto meResponse = [](const Packet& q) {
        return q.channel == CH_CONTROL && q.payload[0] == COMMAND_RESPONSE && q.payload.size() >= 6 &&
               q.payload[2] == CMD_ME_CALIBRATION;
    };
    if (!waitFor(300, meResponse, p)) {
        std::fprintf(stderr, "[bno085] no response to the calibration setup\n");
        return false;
    }
    // R0 (byte 5) is the status, 0 = success. Keep going on failure, the chip still runs with its default calibration
    if (p.payload[5] != 0) {
        std::fprintf(stderr, "[bno085] calibration setup returned status %u, using the chip's defaults\n", p.payload[5]);
    }

    // heading source, and whether the robot is still (for logs and later zero-velocity updates)
    // the clock sync uses the period the chip actually runs at
    uint32_t headingPeriodUs = 0;
    if (!enableReport(GAME_ROTATION_VECTOR, 1'000'000 / m_cfg.rateHz, &headingPeriodUs)) {
        return false;
    }
    if (headingPeriodUs > 0) {
        m_confirmedPeriodUs = static_cast<double>(headingPeriodUs);
        m_clockSync.setNominalPeriod(m_confirmedPeriodUs);
    }
    return enableReport(STABILITY_CLASSIFIER, 1'000'000 / STABILITY_RATE_HZ);
}


void BNO085::run() {
    // monotonic clock for scheduling
    using clock = std::chrono::steady_clock;

    // time between polls: 1 s / pollHz
    const auto period = std::chrono::microseconds(1'000'000 / m_cfg.pollHz);
    // when the next poll is due
    auto nextTick = clock::now();

    // for the once-a-second health update
    auto lastHealthCheck = clock::now();
    m_reportsSinceCheck = 0;
    // the timeout counts from now, not from the last report before start() returned
    m_lastReportUs = nowUs();

    // runs until stop() sets m_running to false
    while (m_running) {
        // wait until this poll's slot, then schedule the next one
        nextTick += period;
        std::this_thread::sleep_until(nextTick);

        // read everything queued
        for (int i = 0; i < 16 && m_running; ++i) {
            Packet p;
            if (!readPacket(p)) {
                m_errorStreak++;
                std::lock_guard<std::mutex> lock(m_mutex);
                m_health.readErrors++;
                break;
            }
            // good read ends any error streak
            m_errorStreak = 0;
            // empty packet means the chip has nothing more to send
            if (p.payload.empty()) {
                break;
            }
            handlePacket(p);
        }

        // the chip reset itself
        if (m_reconfigure) {
            m_reconfigure = false;
            if (!configure()) {
                recover();
            }
            else {
                // ask for the product ID so resetCause reflects the unsolicited reset
                writePacket(CH_CONTROL, {PRODUCT_ID_REQUEST, 0x00});
            }
            m_lastReportUs = nowUs();
            nextTick = clock::now();
            continue;
        }

        // too many read errors, or the chip went quiet then reset it (takes about 1 s)
        const bool timedOut = nowUs() - m_lastReportUs > static_cast<int64_t>(m_cfg.reportTimeoutMs) * 1000;
        if (m_errorStreak >= m_cfg.maxReadErrors || timedOut) {
            recover();
            m_errorStreak = 0;
            m_lastReportUs = nowUs();
            // restart the schedule from now
            nextTick = clock::now();
            continue;
        }

        // about once a second: report rate into health, and save calibration once it's trusted
        const auto now = clock::now();
        if (now - lastHealthCheck >= std::chrono::seconds(1)) {
            const double seconds = std::chrono::duration<double>(now - lastHealthCheck).count();
            bool valid = false;
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                m_health.lastRateHz = m_reportsSinceCheck / seconds;
                valid = m_health.valid;
            }
            lastHealthCheck = now;
            m_reportsSinceCheck = 0;

            // if heading reports went missing this second, say how many. a steady STABILITY_RATE_HZ a second would mean
            // the chip's sequence number counts every sensor's reports, which the clock sync doesn't expect
            const uint32_t skipped = m_clockSync.skippedReports();
            const uint32_t skippedNow = skipped - m_lastSkippedLogged;
            if (skippedNow > 0) {
                std::fprintf(stderr, "[bno085] %u heading reports missing from the sequence in the last second\n",
                             skippedNow);
            }
            m_lastSkippedLogged = skipped;
            const uint32_t clamped = m_clockSync.clampedReports();
            const uint32_t clampedNow = clamped - m_lastClampedLogged;
            m_lastClampedLogged = clamped;
            ++m_healthChecks;

            // once, after a few seconds of reports, log the fitted report period next to the confirmed one
            if (!m_periodLogged && m_healthChecks >= SYNC_FAULT_WARMUP_CHECKS) {
                m_periodLogged = true;
                std::fprintf(stderr, "[bno085] heading report period: fitted %.1f us, confirmed %.0f us\n",
                             m_clockSync.fittedPeriodUs(), m_confirmedPeriodUs);
            }

            checkSyncFaults(seconds, skippedNow, clampedNow);

            // the chip keeps calibration in its own flash, so the next boot starts calibrated
            // if a save fails try again NANO_IMU_SAVE_RETRY_S later, up to NANO_IMU_SAVE_ATTEMPTS times
            if (valid && m_cfg.saveCalibration && !m_calibrationSaved && m_saveAttempts < NANO_IMU_SAVE_ATTEMPTS &&
                m_healthChecks >= m_nextSaveCheck) {
                ++m_saveAttempts;
                m_nextSaveCheck = m_healthChecks + NANO_IMU_SAVE_RETRY_S;
                m_calibrationSaved = sendCommand(CMD_SAVE_DCD, {});
                if (!m_calibrationSaved) {
                    std::fprintf(stderr, "[bno085] calibration save didn't send, attempt %d of %d\n", m_saveAttempts,
                                 NANO_IMU_SAVE_ATTEMPTS);
                }
            }
        }
    }
}


void BNO085::recover() {
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_health.resets++;
    }
    // headingIncrement() can't span the reset gap; re-arm calibration save after recovery
    invalidate();
    // save the calibration again once the chip is trusted again, NANO_IMU_SAVE_ATTEMPTS still caps the run
    m_calibrationSaved = false;

    // reset and reconfigure, retrying up to NANO_IMU_RESET_ATTEMPTS times
    bool configured = false;
    for (int attempt = 0; attempt < NANO_IMU_RESET_ATTEMPTS && m_running && !configured; ++attempt) {
        configured = resetAndConfigure();
    }
    if (!configured && m_running) {
        std::fprintf(stderr, "[bno085] reconfigure after reset failed\n");
    }
}


void BNO085::handlePacket(const Packet& p) {
    switch (p.channel) {
        case CH_EXECUTABLE:
            // a reset complete we didn't ask for: brownout, watchdog, or the reset pin. Every report is off now
            if (p.payload[0] == EXEC_RESET_COMPLETE) {
                {
                    std::lock_guard<std::mutex> lock(m_mutex);
                    m_health.chipResets++;
                }
                invalidate();
                m_calibrationSaved = false;
                m_reconfigure = true;
                std::fprintf(stderr, "[bno085] chip reset itself, reconfiguring\n");
            }
            break;
        case CH_CONTROL:
            if (p.payload[0] == PRODUCT_ID_RESPONSE && p.payload.size() >= 16) {
                {
                    std::lock_guard<std::mutex> lock(m_mutex);
                    m_health.resetCause = p.payload[1];
                }
                std::fprintf(stderr, "[bno085] firmware %u.%u.%u, reset cause %u\n", p.payload[2], p.payload[3],
                             static_cast<unsigned>(le16(&p.payload[12])), p.payload[1]);
            }
            // the chip sends a Get Feature Response on its own when a sensor's rate changes (SH-2 manual 6.5.5), so
            // keep the clock sync on the heading report's new period
            if (p.payload[0] == GET_FEATURE_RESPONSE && p.payload.size() >= 9 && p.payload[1] == GAME_ROTATION_VECTOR) {
                const uint32_t periodUs = static_cast<uint32_t>(le32(&p.payload[5]));
                if (periodUs > 0) {
                    std::fprintf(stderr, "[bno085] heading report period is now %u us\n", periodUs);
                    m_confirmedPeriodUs = static_cast<double>(periodUs);
                    m_clockSync.setNominalPeriod(m_confirmedPeriodUs);
                }
            }
            // the only command run() sends is the calibration save, R0 (byte 5) is its status
            if (p.payload[0] == COMMAND_RESPONSE && p.payload.size() >= 6 && p.payload[2] == CMD_SAVE_DCD) {
                if (p.payload[5] == 0) {
                    std::fprintf(stderr, "[bno085] calibration saved to flash, attempt %d of %d\n", m_saveAttempts,
                                 NANO_IMU_SAVE_ATTEMPTS);
                }
                else {
                    // if the chip refused the save let run() try again
                    m_calibrationSaved = false;
                    std::fprintf(stderr, "[bno085] calibration save failed, status %u, attempt %d of %d%s\n", p.payload[5],
                                 m_saveAttempts, NANO_IMU_SAVE_ATTEMPTS,
                                 m_saveAttempts < NANO_IMU_SAVE_ATTEMPTS ? ", trying again" : ", giving up");
                }
            }
            break;
        case CH_REPORTS:
        case CH_WAKE_REPORTS:
            handleReports(p);
            break;
        default:
            // advertisement and anything else isn't needed
            break;
    }
}

void BNO085::handleReports(const Packet& p) {
    // without the INT pin the chip raised its interrupt sometime in the last poll period, so take the middle
    const int64_t hostIntUs = p.readUs - 500'000 / m_cfg.pollHz;
    // offset from hostIntUs to the batch's base time, in 100 us ticks. Same math as CEVA's sh2.c:
    // sample time = interrupt time - base delta + rebase + report delay
    int64_t referenceTicks = 0;

    const std::vector<uint8_t>& b = p.payload;
    size_t i = 0;
    while (i < b.size()) {
        const uint8_t id = b[i];
        const size_t len = reportLength(id);
        if (len == 0 || i + len > b.size()) {
            break;
        }
        const uint8_t* r = &b[i];

        switch (id) {
            case BASE_TIMESTAMP:
                referenceTicks = -static_cast<int64_t>(le32(r + 1));
                break;
            case TIMESTAMP_REBASE:
                referenceTicks += le32(r + 1);
                break;
            case GAME_ROTATION_VECTOR: {
                // status byte: bits 1:0 accuracy, bits 7:2 the top 6 bits of the 14-bit delay
                const uint8_t accuracy = r[2] & 0x03;
                const int64_t delayTicks = ((r[2] & 0xFC) << 6) | r[3];
                // the poll-period guess, up to half a poll period off, more when the read was late
                const int64_t guessUs = hostIntUs + (referenceTicks + delayTicks) * 100;
                // on the Nano's clock from the chip's report sequence, never newer than the read
                const int64_t tUs = m_clockSync.stamp(r[1], guessUs, p.readUs);

                // unit quaternion i, j, k, real in Q14
                const double qi = le16(r + 4) * Q14;
                const double qj = le16(r + 6) * Q14;
                const double qk = le16(r + 8) * Q14;
                const double qr = le16(r + 10) * Q14;
                // yaw about world vertical, CCW+, (-pi, pi]. the game rotation vector is the chip's orientation in a
                // world frame with Z up (from gravity), so this is the same with the chip face up or face down
                const double yaw = std::atan2(2.0 * (qr * qk + qi * qj), 1.0 - 2.0 * (qj * qj + qk * qk));
                addHeading(tUs, yaw, accuracy);
                break;
            }
            case STABILITY_CLASSIFIER: {
                std::lock_guard<std::mutex> lock(m_mutex);
                m_health.stability = r[4];
                break;
            }
            default:
                break;
        }
        i += len;
    }
}

void BNO085::addHeading(int64_t tUs, double yaw, uint8_t accuracy) {
    // negate because the quaternion's yaw is CCW positive about world up (right-handed, Z up) and heading is CW
    // positive (compass, docs/FIELD_FRAME.md). no per-mount sign: a face-down chip is a 180 deg roll inside the
    // quaternion, which the yaw formula separates out, so its yaw still turns the same way. a board on its edge
    // would need a mount rotation applied to the quaternion first
    yaw = -yaw;
    // unwrap and add the short way around from the last yaw, so theta keeps counting past +-pi, scaled by
    // NANO_IMU_HEADING_SCALE
    if (m_haveYaw) {
        m_theta += NANO_IMU_HEADING_SCALE * utils::wrapAngle(yaw - m_lastYaw);
    }
    m_lastYaw = yaw;
    m_haveYaw = true;

    // check if strictly increasing
    if (tUs <= m_lastSampleUs) {
        tUs = m_lastSampleUs + 1;
    }
    m_lastSampleUs = tUs;
    m_lastReportUs = nowUs();
    m_reportsSinceCheck++;

    // store (time, heading) in the ring buffer, overwriting the oldest sample when full
    std::lock_guard<std::mutex> lock(m_mutex);
    m_history[m_historyHead] = {tUs, m_theta};
    m_historyHead = (m_historyHead + 1) % m_history.size();
    if (m_historyCount < m_history.size()) {
        m_historyCount++;
    }
    // the chip's own accuracy estimate decides validity, updated every report
    m_health.accuracy = accuracy;
    m_health.valid = accuracy >= NANO_IMU_ACCURACY_TRUSTED;
    // gaps in the heading reports' sequence numbers, for checking the chip on the robot
    m_health.reportsSkipped = m_clockSync.skippedReports();
}

void BNO085::invalidate() {
    // the next report starts a new unwrap, theta carries on from where it was
    m_haveYaw = false;
    // and a new report clock fit, the chip's sequence restarts after a reset
    m_clockSync.reset();
    std::lock_guard<std::mutex> lock(m_mutex);
    m_health.valid = false;
    m_health.accuracy = 0;
    m_historyHead = 0;
    m_historyCount = 0;
    ++m_historyGeneration;
}


std::optional<double> BNO085::thetaAt(int64_t tUs) const {
    // no samples yet
    if (m_historyCount == 0) {
        return std::nullopt;
    }

    const size_t size = m_history.size();
    // newest sample is just before the head, oldest is count slots before that
    const size_t newestIdx = (m_historyHead + size - 1) % size;
    const size_t oldestIdx = (m_historyHead + size - m_historyCount) % size;

    const int64_t maxExtrapolateUs = std::max<int64_t>(
        NANO_IMU_MAX_EXTRAPOLATE_US, (1'000'000 / m_cfg.rateHz) + (1'000'000 / m_cfg.pollHz) + 2500);

    // older than the history, or too far past the newest sample
    if (tUs < m_history[oldestIdx].tUs || tUs > m_history[newestIdx].tUs + maxExtrapolateUs) {
        return std::nullopt;
    }

    // a little past the newest sample so extend the rate over the newest sample and one at least
    // NANO_IMU_MIN_EXTRAPOLATE_SPAN report periods before it
    if (tUs > m_history[newestIdx].tUs) {
        const ThetaSample& b = m_history[newestIdx];
        const double minSpanUs = NANO_IMU_MIN_EXTRAPOLATE_SPAN * 1'000'000.0 / m_cfg.rateHz;

        // walk back from the sample before the newest to the first one far enough before it
        for (size_t k = 1; k < m_historyCount; ++k) {
            const ThetaSample& a = m_history[(newestIdx + size - k) % size];
            if (static_cast<double>(b.tUs - a.tUs) >= minSpanUs) {
                const double rate = (b.theta - a.theta) / static_cast<double>(b.tUs - a.tUs);
                return b.theta + rate * static_cast<double>(tUs - b.tUs);
            }
        }

        // if no sample is far enough before the newest return nothing
        return std::nullopt;
    }

    // walk back from the newest sample to the first one at or before tUs
    size_t after = newestIdx;
    for (size_t k = 0; k < m_historyCount; ++k) {
        const size_t idx = (newestIdx + size - k) % size;
        const ThetaSample& s = m_history[idx];

        // exact match or the bracketing pair is found
        if (s.tUs <= tUs) {
            if (s.tUs == tUs || idx == after) {
                return s.theta;
            }
            const ThetaSample& next = m_history[after];
            // fraction of the way from s to next
            const double frac = static_cast<double>(tUs - s.tUs) / (next.tUs - s.tUs);
            return s.theta + frac * (next.theta - s.theta);
        }
        after = idx;
    }

    return std::nullopt;
}

bool BNO085::enableReport(uint8_t reportId, uint32_t intervalUs, uint32_t* actualUsOut) {
    // Set Feature: ID, report, flags, change sensitivity (2), report interval (4), batch interval (4), sensor config (4)
    std::vector<uint8_t> cmd(17, 0);
    cmd[0] = SET_FEATURE;
    cmd[1] = reportId;
    for (int b = 0; b < 4; ++b) {
        cmd[5 + b] = static_cast<uint8_t>(intervalUs >> (8 * b));
    }
    if (!writePacket(CH_CONTROL, cmd)) {
        return false;
    }

    // the chip answers with the settings it actually used
    Packet p;
    auto featureResponse = [reportId](const Packet& q) {
        return q.channel == CH_CONTROL && q.payload[0] == GET_FEATURE_RESPONSE && q.payload.size() >= 9 &&
               q.payload[1] == reportId;
    };
    if (!waitFor(300, featureResponse, p)) {
        std::fprintf(stderr, "[bno085] report 0x%02X not confirmed\n", reportId);
        return false;
    }
    const uint32_t actualUs = static_cast<uint32_t>(le32(&p.payload[5]));
    if (actualUsOut != nullptr) {
        *actualUsOut = actualUs;
    }
    if (actualUs != intervalUs) {
        std::fprintf(stderr, "[bno085] report 0x%02X runs every %u us, asked for %u us\n", reportId, actualUs, intervalUs);
    }
    return true;
}

bool BNO085::sendCommand(uint8_t command, const std::vector<uint8_t>& params) {
    // Command Request: ID, sequence, command, P0-P8
    std::vector<uint8_t> cmd(12, 0);
    cmd[0] = COMMAND_REQUEST;
    cmd[1] = m_commandSeq++;
    cmd[2] = command;
    for (size_t i = 0; i < params.size() && i < 9; ++i) {
        cmd[3 + i] = params[i];
    }
    return writePacket(CH_CONTROL, cmd);
}

bool BNO085::waitFor(int timeoutMs, const std::function<bool(const Packet&)>& match, Packet& out) {
    using namespace std::chrono_literals;
    const int64_t deadline = nowUs() + static_cast<int64_t>(timeoutMs) * 1000;

    while (m_running && nowUs() < deadline) {
        // read errors are expected while the chip boots, so keep trying until the deadline
        if (!readPacket(out) || out.payload.empty()) {
            std::this_thread::sleep_for(1ms);
            continue;
        }
        if (match(out)) {
            return true;
        }
    }
    return false;
}


bool BNO085::writePacket(uint8_t channel, const std::vector<uint8_t>& payload) {
    // bus not open
    if (m_fd < 0) {
        return false;
    }

    // header: total length (LSB, MSB), channel, this channel's sequence number
    const size_t len = payload.size() + 4;
    std::vector<uint8_t> buf;
    buf.reserve(len);
    buf.push_back(static_cast<uint8_t>(len & 0xFF));
    buf.push_back(static_cast<uint8_t>(len >> 8));
    buf.push_back(channel);
    buf.push_back(m_writeSeq[channel]++);
    buf.insert(buf.end(), payload.begin(), payload.end());

    // whole packet as one I2C write
    return write(m_fd, buf.data(), buf.size()) == static_cast<ssize_t>(buf.size());
}

bool BNO085::readPacket(Packet& out) {
    out.payload.clear();
    out.readUs = nowUs();

    // bus not open
    if (m_fd < 0) {
        return false;
    }

    // the header says how long the waiting packet is, 0 when there's nothing
    uint8_t header[4];
    if (read(m_fd, header, sizeof(header)) != static_cast<ssize_t>(sizeof(header))) {
        return false;
    }
    // bit 15 is the continuation flag, not part of the length
    const bool continuation = (header[1] & 0x80) != 0;
    const size_t len = (header[0] | (header[1] << 8)) & 0x7FFF;
    out.channel = header[2];
    if (len <= sizeof(header)) {
        return true;
    }
    if (len > MAX_PACKET) {
        return false;
    }

    // every I2C read starts at the header again, so read the whole packet and skip it
    std::vector<uint8_t> buf(len);
    if (read(m_fd, buf.data(), len) != static_cast<ssize_t>(len)) {
        return false;
    }
    // if the first header was a continuation or the channel changed this isn't the start of a fresh packet, so drop it
    // the second read's header has the continuation bit set by the chip, so its length bytes aren't compared
    if (buf[2] != header[2] || continuation) {
        return false;
    }
    out.channel = buf[2];
    out.payload.assign(buf.begin() + 4, buf.end());
    return true;
}

