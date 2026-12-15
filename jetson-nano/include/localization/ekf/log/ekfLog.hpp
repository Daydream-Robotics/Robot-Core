#pragma once

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "localization/ekf/fullEkf.hpp"
#include "localization/ekf/odomEkf.hpp"
#include "localization/ekf/odomInputs.hpp"
#include "localization/imu/headingSource.hpp"
#include "localization/pose.hpp"
#include "protocol/serial.hpp"

// Log format: one CSV file per stream in a run folder, a header row, then one row per
// record. Numbers are written with %.17g so a value read back is bit-identical, which the replay needs
// to reproduce the robot's run exactly.

/**
 * @brief One CSV file in a run folder.
 */
enum class EkfLogStream : uint8_t {
    SAMPLE, ///< sample.csv, every new link sample the adapter saw
    HEADING, ///< heading.csv, every heading increment the adapter asked the IMU for
    INPUTS, ///< inputs.csv, every OdomInputs fed to odom_ekf_
    ODOM, ///< odom.csv, odom_ekf_ state, covariance and row gate counters after each step
    MAIN, ///< main.csv, main_ekf_ pose and covariance after each predict
    UPDATE, ///< update.csv, every measurement main_ekf_ took off its queue and the gate decision
    RESET, ///< reset.csv, every setPose() on main_ekf_
    TRUTH, ///< truth.csv, true pose, simulated runs only
    EVENT, ///< event.csv, logging paused or resumed, and the size cap
    COMMAND ///< command.csv, every command sent to the brain
};

constexpr std::size_t EKF_LOG_STREAM_COUNT = 10; ///< number of EkfLogStream values

/**
 * @brief Why a row was written to event.csv.
 */
enum class EkfLogEvent : uint8_t {
    RESUME, ///< logging started or restarted, the brain is enabled, replay starts a new segment here
    PAUSE, ///< the brain is disabled, nothing is logged until the next RESUME
    CAP ///< the folder reached EKF_LOG_MAX_BYTES, nothing more is logged
};

/**
 * @brief File name of a stream inside a run folder.
 *
 * @param stream Stream to name.
 * @return const char* File name, e.g. "sample.csv".
 */
const char* ekfLogFileName(EkfLogStream stream);

/**
 * @brief CSV header row of a stream, without the newline.
 *
 * @param stream Stream to describe.
 * @return const char* Comma-separated column names.
 */
const char* ekfLogHeader(EkfLogStream stream);

/**
 * @brief Writes the log streams to a run folder from a background thread.
 *
 * The log calls format a row and queue it, so the EKF thread doesn't wait on the disk. If the
 * queue is over EKF_LOG_QUEUE_MAX the row is dropped and counted in dropped(). Every log call is
 * thread-safe, and does nothing while the logger isn't open, is paused, or has hit EKF_LOG_MAX_BYTES.
 */
class EkfLogger {
public:
    EkfLogger() = default;

    /**
     * @brief Closes the files if they are open.
     */
    ~EkfLogger();

    EkfLogger(const EkfLogger&) = delete;
    EkfLogger& operator=(const EkfLogger&) = delete;

    /**
     * @brief Creates the run folder and every stream file, writes the headers, and starts the writer thread.
     *
     * @param dir Run folder to create, it must not exist yet, e.g. runDir(EKF_LOG_ROOT).
     * @param startPaused Whether logging starts paused until setPaused(false, ...) is called.
     * @return bool false if the logger is already open, dir already exists, or a file couldn't be created.
     */
    bool open(const std::string& dir, bool startPaused = true);

    /**
     * @brief Writes every queued row, stops the writer thread and closes the files.
     */
    void close();

    /**
     * @brief Whether open() succeeded and close() hasn't been called.
     *
     * @return bool True while rows are being written.
     */
    bool isOpen() const;

    /**
     * @brief Rows dropped because the queue was full, since open().
     *
     * @return uint64_t Dropped row count.
     */
    uint64_t dropped() const;

    /**
     * @brief Blocks until the writer thread has taken every queued row, for writing a whole log at once without
     * dropping rows. Returns right away if the logger is closed.
     */
    void waitForWriter();

    /**
     * @brief Pauses or resumes logging, for skipping the time the brain is disabled.
     *
     * Writes a PAUSE or RESUME row to event.csv only when the state changes, so it can be called every cycle.
     * Starts paused after open(), so the first call with paused = false writes the first RESUME.
     *
     * @param paused True while the brain reports disabled.
     * @param tUs Time of the sample that decided it (us).
     */
    void setPaused(bool paused, int64_t tUs);

    /**
     * @brief Whether rows are being skipped because of setPaused().
     *
     * @return bool true while paused.
     */
    bool isPaused() const;

    /**
     * @brief Whether the folder reached EKF_LOG_MAX_BYTES and logging stopped.
     *
     * @return bool true once capped, until the next open().
     */
    bool isCapped() const;

    /**
     * @brief Path for a new run folder under root, named from the wall clock, e.g. "logs/ekf/ekf_20261203_141502".
     *
     * If that folder already exists (two starts in the same second, or a clock that resets on boot), adds
     * "_1", "_2", ... until it finds one that doesn't.
     *
     * @param root Folder the runs go in, normally EKF_LOG_ROOT.
     * @return std::string Full path to a folder that doesn't exist yet.
     */
    static std::string runDir(const std::string& root);

    /**
     * @brief Logs a link sample (sample.csv).
     *
     * @param sample Sample as the adapter received it.
     */
    void logSample(const SerialLink::Sample& sample);

    /**
     * @brief Logs one heading increment request and its answer (heading.csv).
     *
     * @param t0Us Start of the interval (us).
     * @param t1Us End of the interval (us).
     * @param dTheta Answer, nothing if the IMU had none.
     */
    void logHeading(int64_t t0Us, int64_t t1Us, const std::optional<double>& dTheta);

    /**
     * @brief Logs one cycle's odometry inputs (inputs.csv).
     *
     * @param in Inputs passed to OdomEkf::step().
     */
    void logInputs(const OdomInputs& in);

    /**
     * @brief Logs odom_ekf_ after a step (odom.csv).
     *
     * @param tUs Time of the step (us).
     * @param state State (x, y, theta, v_x, v_y, omega).
     * @param cov 6x6 covariance, written row by row.
     * @param health Row gate counters and this cycle's flags.
     */
    void logOdom(int64_t tUs, const OdomEkf::State& state, const OdomEkf::Cov& cov, const OdomHealth& health);

    /**
     * @brief Logs main_ekf_ after a predict (main.csv).
     *
     * @param pose main_ekf_'s latest pose, time and covariance.
     */
    void logMain(const StampedPose& pose);

    /**
     * @brief Logs one measurement main_ekf_ took off its queue (update.csv).
     *
     * @param record Cycle, measurement as submitted, gate result and too-old flag.
     */
    void logUpdate(const UpdateRecord& record);

    /**
     * @brief Logs a setPose() on main_ekf_ (reset.csv).
     *
     * @param pose Pose, time and covariance it was reset to.
     */
    void logReset(const StampedPose& pose);

    /**
     * @brief Logs the true pose, simulated runs only (truth.csv).
     *
     * @param tUs Time of the pose (us).
     * @param pose True field pose.
     */
    void logTruth(int64_t tUs, const Pose& pose);

    /**
     * @brief Logs an event (event.csv). Written even while paused, so the pause itself is recorded.
     *
     * @param tUs Time of the event (us).
     * @param event What happened.
     */
    void logEvent(int64_t tUs, EkfLogEvent event);

    /**
     * @brief Logs one command sent to the brain (command.csv).
     *
     * @param cmd The command, its send time and every group's mode and value.
     */
    void logCommand(const SerialLink::SentCommand& cmd);

private:
    /**
     * @brief One formatted row waiting for the writer thread.
     */
    struct Row {
        EkfLogStream stream = EkfLogStream::SAMPLE; ///< file it goes to
        std::string text; ///< CSV row without the newline
    };

    /**
     * @brief Queues a row, or drops and counts it if the queue is full.
     *
     * Skips the row while paused (except events and resets) or capped. If the row would take the folder past
     * EKF_LOG_MAX_BYTES, queues a CAP event instead and stops logging.
     *
     * @param stream File it goes to.
     * @param text CSV row without the newline.
     */
    void push(EkfLogStream stream, std::string text);

    /**
     * @brief Writer thread: writes queued rows and flushes every EKF_LOG_FLUSH_MS until close().
     */
    void writerLoop();

    /**
     * @brief Closes every open stream file and sets its slot back to nullptr. Safe to call when none are open.
     */
    void closeFiles();

    std::array<std::FILE*, EKF_LOG_STREAM_COUNT> m_files{}; ///< one open file per stream, nullptr while closed
    std::deque<Row> m_queue; ///< rows waiting to be written
    std::mutex m_queueMutex; ///< guards m_queue
    std::condition_variable m_queueCv; ///< wakes the writer thread when a row is queued or on close()
    std::condition_variable m_takenCv; ///< signalled by the writer thread each time it takes the queue
    std::thread m_writer; ///< runs writerLoop()
    std::atomic<bool> m_open{false}; ///< true between open() and close()
    std::atomic<uint64_t> m_dropped{0}; ///< rows dropped since open()
    std::atomic<bool> m_paused{true}; ///< true while the brain is disabled, starts paused until the first setPaused(false, ..)
    std::atomic<bool> m_capped{false}; ///< true once EKF_LOG_MAX_BYTES was reached
    std::atomic<uint64_t> m_bytes{0}; ///< bytes queued since open(), headers included, checked against EKF_LOG_MAX_BYTES
};

/**
 * @brief Wraps a heading source and logs every increment it gives out.
 *
 * EkfLoop gives this to OdomInputAdapter instead of the BNO085, so heading.csv holds exactly the
 * answers the adapter used.
 */
class LoggingHeadingSource : public HeadingSource {
public:
    /**
     * @brief Wraps a source. Both must outlive this object.
     *
     * @param inner Source that answers, the BNO085 on the robot.
     * @param log Logger to write to, nullptr logs nothing.
     */
    LoggingHeadingSource(const HeadingSource& inner, EkfLogger* log);

    /**
     * @brief Asks the inner source and logs the answer.
     *
     * @param t0Us Start time (us).
     * @param t1Us End time (us).
     * @return std::optional<double> The inner source's answer, unchanged.
     */
    std::optional<double> headingIncrement(int64_t t0Us, int64_t t1Us) const override;

    /**
     * @brief Asks the inner source with the caller's chain and logs the answer.
     *
     * @param t0Us Start time (us).
     * @param t1Us End time (us).
     * @param chain The caller's last answer, passed on to the inner source.
     * @return std::optional<double> The inner source's answer, unchanged.
     */
    std::optional<double> headingIncrement(int64_t t0Us, int64_t t1Us, Chain& chain) const override;

private:
    const HeadingSource& m_inner; ///< source that answers
    EkfLogger* m_log; ///< where answers are logged, nullptr for none
};
