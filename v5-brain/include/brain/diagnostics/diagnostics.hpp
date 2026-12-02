/** @file diagnostics.hpp
 *  @brief Small value types and interfaces for runtime errors and logging.
 *
 *  Log and error records are queued here and sent to the Nano as LOG packets
 *  over the serial protocol, one per tick, by the communication path.
 */

#pragma once

#include "protocol/packets.hpp"

#include "pros/rtos.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace brain {

/** @brief Category identifying a reportable Brain runtime error. */
enum class ErrorCode : std::uint8_t {
    /// The Brain cannot exchange data with the Nano.
    LinkUnavailable,
    /// A received Nano command is older than the control path permits.
    StaleCommand,
    /// A configured sensor could not provide usable data.
    SensorUnavailable,
    /// The Nano rejected or could not apply the sent configuration.
    ConfigurationRejected
};

/** @brief Severity carried in the level byte of a LOG packet. */
enum class LogLevel : std::uint8_t {
    /// Routine information.
    Info = 0,
    /// Something unexpected that the Brain recovered from.
    Warning = 1,
    /// A failure reported through ErrorReporter.
    Error = 2
};

/** @brief Error category and explanatory text suitable for diagnostics. */
struct ErrorEvent {
    /// Machine-readable category of the error.
    ErrorCode code;
    /// Human-readable description of the event.
    const char* message;
};

/** @brief Timestamped text record passed to the Brain logger. */
struct LogRecord {
    /// Event timestamp in the timebase selected by the caller.
    std::uint32_t timestamp;
    /// Text to record.
    const char* message;
    /// Severity sent as the LOG packet's level byte.
    LogLevel level = LogLevel::Info;
};

/** @brief One queued LOG packet payload, already formatted for the wire. */
struct LogEntry {
    /// Level byte of the LOG payload.
    std::uint8_t level = 0;
    /// Number of valid bytes in @ref text (the text is not NUL-terminated on the wire).
    std::uint8_t length = 0;
    /// Text bytes; one spare byte keeps formatting NUL-terminated.
    char text[packets::MAX_LOG_TEXT + 1]{};
};

/** @brief Queues diagnostic records for the Nano link.
 *
 *  Records are formatted and copied into a bounded ring buffer, so callers may
 *  pass temporary strings. The protocol allows at most one LOG packet per tick,
 *  so the communication path takes one entry per exchange with @ref next.
 *  When the queue is full, new records are dropped rather than blocking.
 */
class Logger {
public:
    /// Maximum number of queued entries before new records are dropped.
    static constexpr std::size_t QUEUE_SIZE = 16;

    /** @brief Add one record to the diagnostic log.
     *  @param record Timestamped message to record.
     */
    void log(const LogRecord& record);
    /** @brief Wait for pending records to be sent over the link.
     *  @param timeoutMs Longest time to wait, in milliseconds.
     *  @return True if the queue emptied within @p timeoutMs.
     */
    bool flush(std::uint32_t timeoutMs = 200);
    /** @brief Take the oldest queued entry for transmission.
     *  @param entry Receives the entry when one is queued.
     *  @return True if an entry was removed from the queue.
     */
    bool next(LogEntry& entry);

private:
    /// Protects the queue during cross-task access.
    pros::Mutex mutex_;
    /// Ring buffer of formatted entries.
    std::array<LogEntry, QUEUE_SIZE> queue_{};
    /// Index of the oldest entry in @ref queue_.
    std::size_t head_ = 0;
    /// Number of queued entries.
    std::size_t count_ = 0;
};

/** @brief Reports structured runtime errors through a Logger. */
class ErrorReporter {
public:
    /** @brief Bind the reporter to the logger that carries its events.
     *  @param logger Destination for formatted error records.
     *  @note The referenced logger must outlive this reporter.
     */
    explicit ErrorReporter(Logger& logger);

    /** @brief Report one runtime error event.
     *  @param event Error code and explanatory message to report.
     */
    void report(const ErrorEvent& event);

private:
    /// Non-owning logger that queues error records for the link.
    Logger& logger_;
};

} // namespace brain
