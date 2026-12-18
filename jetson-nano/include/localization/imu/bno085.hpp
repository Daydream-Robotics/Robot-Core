#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "config/constants/odomConstants.hpp"
#include "localization/imu/headingSource.hpp"
#include "localization/imu/imuClockSync.hpp"

// catch bad NANO_IMU constants at compile time instead of at runtime
static_assert(NANO_IMU_RATE_HZ > 0 && NANO_IMU_RATE_HZ <= 400, "NANO_IMU_RATE_HZ must be 1-400 (game rotation vector max)");
static_assert(NANO_IMU_POLL_HZ >= NANO_IMU_RATE_HZ && NANO_IMU_POLL_HZ <= 2000, "NANO_IMU_POLL_HZ must be at least the report rate and at most 2000");
static_assert(NANO_IMU_HISTORY_SEC * NANO_IMU_RATE_HZ >= 2, "heading history needs at least 2 samples to interpolate");
static_assert(NANO_IMU_ACCURACY_TRUSTED <= 3, "report accuracy is 0-3");
static_assert(NANO_IMU_MAX_READ_ERRORS >= 1, "NANO_IMU_MAX_READ_ERRORS must be at least 1");
static_assert(NANO_IMU_REPORT_TIMEOUT_MS > 1000 / NANO_IMU_RATE_HZ, "report timeout must be longer than one report period");
static_assert(NANO_IMU_RESET_ATTEMPTS >= 1, "recover() needs at least one reset attempt");

// TODO: Add SPI support for faster imu data
/**
 * @brief Adafruit BNO085 driver on the Nano's I2C bus. Tracks heading from the chip's game rotation vector.
 *
 * The chip fuses gyro and accelerometer on board (no magnetometer), calibrates its own gyro bias, and
 * stamps every report with when it was sampled. Runs its own read thread so an I2C stall doesn't block
 * the EKF loop. Heading is CW+ (compass, docs/FIELD_FRAME.md) in radians, stamped on the Nano's steady_clock.
 * 
 * 
 */
class BNO085 : public HeadingSource {
public:
    /**
     * @brief Bus and timing settings.
     */
    struct Config {
        std::string device = NANO_IMU_I2C_DEVICE; // I2C bus, set per robot
        uint8_t address = 0x4A; // 0x4B with DI pulled high
        int rateHz = NANO_IMU_RATE_HZ; // game rotation vector report rate
        int pollHz = NANO_IMU_POLL_HZ; // how often the read thread checks for a packet
        double historySec = NANO_IMU_HISTORY_SEC; // how far back headingIncrement() can look
        int maxReadErrors = NANO_IMU_MAX_READ_ERRORS; // consecutive read errors before recover()
        int reportTimeoutMs = NANO_IMU_REPORT_TIMEOUT_MS; // time without a heading report before recover()
        bool saveCalibration = NANO_IMU_SAVE_CALIBRATION; // save calibration to the chip's flash once trusted

    };

    /**
     * @brief Health counters for logging.
     */
    struct Health {
        uint32_t readErrors = 0;
        uint32_t resets = 0; // resets done by recover()
        uint32_t chipResets = 0; // resets the chip reported on its own (brownout, watchdog), each one is reconfigured
        uint8_t accuracy = 0; // game rotation vector accuracy, 0 unreliable to 3 high
        uint8_t stability = 0; // 0 unknown, 1 on table, 2 stationary, 3 stable, 4 moving
        uint8_t resetCause = 0; // last boot: 1 power on, 2 internal, 3 watchdog, 4 external, 5 other
        bool valid = false; // false until configured and accuracy reaches NANO_IMU_ACCURACY_TRUSTED
        double lastRateHz = 0.0; // heading reports per second
        uint32_t reportsSkipped = 0; // heading reports missing from their sequence numbers since start(). should stay near 0,
                                     // about STABILITY_RATE_HZ a second would mean the sequence counts every sensor's reports
        uint8_t syncFaults = 0; // SyncFault bits active now, 0 when the clock sync looks right

    };

    /**
     * @brief Clock sync faults, as bits in Health::syncFaults. Each one logs an IMU-SYNC-0N error once it has held for
     *        a few seconds, again every few seconds while it holds, and once when it clears.
     */
    enum SyncFault : uint8_t {
        SYNC_FAULT_SHARED_SEQUENCE = 1 << 0, // IMU-SYNC-01: about STABILITY_RATE_HZ heading reports skipped a second, the
                                             // sequence number likely counts every sensor's reports
        SYNC_FAULT_DROPPED = 1 << 1, // IMU-SYNC-02: many heading reports skipped a second, reads are losing reports
        SYNC_FAULT_PERIOD = 1 << 2, // IMU-SYNC-03: fitted report period far from the one the chip confirmed
        SYNC_FAULT_CLAMPED = 1 << 3, // IMU-SYNC-04: many stamps came out newer than their read, the fit's offset is off
    };
    static constexpr int SYNC_FAULT_COUNT = 4;

    /**
     * @brief Constructs the driver. Nothing touches the bus until start().
     *
     * @param cfg Bus, address, and rates.
     */
    explicit BNO085(Config cfg);

    /**
     * @brief Stops the read thread and closes the bus.
     */
    ~BNO085();

    // owns a thread and a file descriptor, so it can't be copied or moved
    BNO085(const BNO085&) = delete;
    BNO085& operator=(const BNO085&) = delete;

    /**
     * @brief Opens the bus, resets the chip, checks it answers, enables its reports, and starts the read thread.
     *
     * @return bool true if the sensor answered and was configured.
     */
    bool start();

    /**
     * @brief Tries to start the BNO085 NANO_IMU_START_TRIES times. If it never starts the robot runs without it:
     * odom_ekf_ marks the IMU invalid every cycle and uses the wheels, so a loose IMU cable doesn't stop the auton.
     *
     * @param stopRequested Optional predicate checked between retries; returning true aborts startup.
     * @return bool False if stopRequested returned true first, true otherwise (started or not).
     */
    bool startWithRetry(const std::function<bool()>& stopRequested = {});

    /**
     * @brief Stops the read thread.
     */
    void stop();

    /**
     * @brief Heading change between two times from the game rotation vector (CW+, rad).
     *
     * t1Us may be up to NANO_IMU_MAX_EXTRAPOLATE_US past the newest sample, extrapolated at the rate between the
     * newest sample and one at least NANO_IMU_MIN_EXTRAPOLATE_SPAN report periods before it.
     *
     * @param t0Us Start time on the Nano's steady_clock.
     * @param t1Us End time on the Nano's steady_clock.
     * @return std::optional<double> Nothing if either time is outside the history (plus the extrapolation
     * window) or the IMU is invalid.
     */
    std::optional<double> headingIncrement(int64_t t0Us, int64_t t1Us) const override;

    /**
     * @brief Same, but if t0Us is chain's last t1Us its heading is reused, so a chain of extrapolated increments adds
     * up exactly. chain is skipped if the history was reset since it was stored.
     *
     * @param t0Us Start time on the Nano's steady_clock.
     * @param t1Us End time on the Nano's steady_clock.
     * @param chain This caller's last answer, updated with this one.
     * @return std::optional<double> Nothing if either time is outside the history (plus the extrapolation
     * window) or the IMU is invalid.
     */
    std::optional<double> headingIncrement(int64_t t0Us, int64_t t1Us, Chain& chain) const override;

    /**
     * @brief Thread-safe copy of the health counters.
     *
     * @return Health Current counters.
     */
    Health health() const;

private:
    /// @brief One heading sample.
    struct ThetaSample {
        int64_t tUs = 0;
        double theta = 0.0; // unwrapped heading since start(), CW+, rad
    };

    /// @brief One SHTP packet, header stripped.
    struct Packet {
        uint8_t channel = 0;
        int64_t readUs = 0; // steady_clock time the read started
        std::vector<uint8_t> payload; // empty when the chip had nothing to send
    };

    /**
     * @brief Soft-resets the chip, waits for it to boot, checks its product ID, and enables reports.
     *
     * @return bool true if every step succeeded.
     */
    bool resetAndConfigure();

    /**
     * @brief Once-a-second check of the clock sync. Raises, repeats, and clears the IMU-SYNC-0N errors and copies the
     *        active ones into Health::syncFaults.
     *
     * @param seconds Time since the last check (s).
     * @param skippedNow Heading reports skipped since the last check.
     * @param clampedNow Stamps held to their read time since the last check.
     */
    void checkSyncFaults(double seconds, uint32_t skippedNow, uint32_t clampedNow);

    /**
     * @brief Turns on the chip's gyro and planar accelerometer calibration and enables the
     * game rotation vector and stability classifier reports.
     *
     * @return bool true if the chip confirmed every step.
     */
    bool configure();

    /**
     * @brief Read thread: drain packets at pollHz, handle them, and recover if the chip goes quiet.
     */
    void run();

    /**
     * @brief Resets the chip and reconfigures it after repeated read errors or a report timeout.
     */
    void recover();

    /**
     * @brief Routes one packet to its channel's handler.
     *
     * @param p Packet from readPacket().
     */
    void handlePacket(const Packet& p);

    /**
     * @brief Goes through the sensor reports in one input packet and stamps each with its sample time.
     *
     * @param p Packet on the input report channel.
     */
    void handleReports(const Packet& p);

    /**
     * @brief Adds one heading sample to the history.
     *
     * @param tUs Sample time on the Nano's steady_clock.
     * @param yaw Heading from the quaternion, wrapped to (-pi, pi].
     * @param accuracy Report accuracy, 0-3.
     */
    void addHeading(int64_t tUs, double yaw, uint8_t accuracy);

    /**
     * @brief Clears the history and marks the IMU invalid, for after any chip reset.
     */
    void invalidate();

    /**
     * @brief Sends a Set Feature command that turns on one report at a fixed interval.
     *
     * @param reportId Sensor report ID.
     * @param intervalUs Time between reports (us).
     * @param actualUsOut If not nullptr, set to the interval the chip confirmed (us).
     * @return bool true if the chip confirmed the feature.
     */
    bool enableReport(uint8_t reportId, uint32_t intervalUs, uint32_t* actualUsOut = nullptr);

    /**
     * @brief Sends a command request on the control channel.
     *
     * @param command Command ID.
     * @param params Up to 9 parameter bytes, the rest are sent as 0.
     * @return bool true if the write succeeded.
     */
    bool sendCommand(uint8_t command, const std::vector<uint8_t>& params);

    /**
     * @brief Reads packets until one matches, dropping the rest.
     *
     * @param timeoutMs How long to wait.
     * @param match Returns true for the packet being waited for (payload is never empty).
     * @param out Filled with the matching packet.
     * @return bool false on timeout or stop().
     */
    bool waitFor(int timeoutMs, const std::function<bool(const Packet&)>& match, Packet& out);

    /**
     * @brief Heading at time t, interpolated from the history.
     *
     * Caller holds m_mutex.
     *
     * @param tUs Time on the Nano's steady_clock.
     * @return std::optional<double> Nothing if t is outside the history.
     */
    std::optional<double> thetaAt(int64_t tUs) const;

    /**
     * @brief Sends one SHTP packet.
     *
     * @param channel SHTP channel.
     * @param payload Bytes after the 4-byte header.
     * @return bool true on success.
     */
    bool writePacket(uint8_t channel, const std::vector<uint8_t>& payload);

    /**
     * @brief Reads one SHTP packet: the 4-byte header for the length, then the whole packet.
     *
     * @param out Filled with the packet, payload empty if the chip had nothing to send.
     * @return bool false on an I2C error.
     */
    bool readPacket(Packet& out);


    Config m_cfg;
    int m_fd{-1}; // I2C device, -1 when closed

    std::thread m_thread;
    std::atomic<bool> m_running{false}; // true from start() until stop(), including while configuring

    // bus and read thread only
    uint8_t m_writeSeq[6]{}; // SHTP sequence number per channel
    uint8_t m_commandSeq{0}; // command request sequence number
    double m_theta{0.0}; // unwrapped heading
    double m_lastYaw{0.0}; // previous wrapped yaw, for unwrapping
    bool m_haveYaw{false}; // false until the first report after a reset
    int64_t m_lastSampleUs{0}; // last stored sample time, keeps the history increasing
    // heading report times on the Nano's clock from the chip's report sequence, set up again in start() from m_cfg
    ImuClockSync m_clockSync{1'000'000.0 / NANO_IMU_RATE_HZ, 500'000 / NANO_IMU_POLL_HZ, NANO_IMU_SYNC_WINDOW, NANO_IMU_SYNC_MIN_SAMPLES};
    double m_confirmedPeriodUs{0.0}; // heading report period the chip last confirmed (us), for the log
    uint32_t m_lastSkippedLogged{0}; // m_clockSync.skippedReports() at the last health check
    int m_healthChecks{0}; // once-a-second health checks since start()
    bool m_periodLogged{false}; // true once the fitted period was logged this run
    uint32_t m_lastClampedLogged{0}; // m_clockSync.clampedReports() at the last health check
    uint8_t m_syncFaults{0}; // SyncFault bits active now
    int m_faultSeen[SYNC_FAULT_COUNT]{}; // health checks in a row each fault was seen
    int m_faultClear[SYNC_FAULT_COUNT]{}; // health checks in a row each active fault was not seen
    int m_faultLogAge[SYNC_FAULT_COUNT]{}; // health checks since each active fault was last logged
    int64_t m_lastReportUs{0}; // when the last heading report was read, for the timeout
    int m_reportsSinceCheck{0};
    int m_errorStreak{0};
    bool m_calibrationSaved{false}; // true once a save was sent this run and the chip didn't refuse it
    int m_saveAttempts{0}; ///< calibration saves sent this run
    int m_nextSaveCheck{0}; ///< health check count at which the next calibration save can be sent
    bool m_reconfigure{false}; // the chip reset itself and needs its reports enabled again


    // shared with headingIncrement() and health(), guarded by m_mutex
    mutable std::mutex m_mutex;
    std::vector<ThetaSample> m_history; // ring buffer of the last historySec
    size_t m_historyHead{0}; // next slot to write
    size_t m_historyCount{0};
    uint64_t m_historyGeneration{0}; // goes up each time the history is cleared, so callers' Chain entries go stale
    Health m_health;
};
