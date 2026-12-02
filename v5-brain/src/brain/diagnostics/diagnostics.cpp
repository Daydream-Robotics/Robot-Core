/** @file diagnostics.cpp
 *  @brief Error reporting and LOG-packet queueing for the Nano link.
 */

#include "brain/diagnostics/diagnostics.hpp"

#include <algorithm>
#include <cstdio>
#include <mutex>
#include <utility>

namespace brain {

namespace {

/**
 * @brief short name for an error code, used as the start of the log line
 *
 * @param code error category
 * @return const char* name that lives for the whole program
 */
const char* codeName(ErrorCode code) {
    switch (code) {
        case ErrorCode::LinkUnavailable:
            return "link unavailable";
        case ErrorCode::StaleCommand:
            return "stale command";
        case ErrorCode::SensorUnavailable:
            return "sensor unavailable";
        case ErrorCode::ConfigurationRejected:
            return "config rejected";
        default:
            return "error";
    }
}

} // namespace

void Logger::log(const LogRecord& record) {
    // format before locking so other tasks wait as little as possible
    LogEntry entry;
    entry.level = std::to_underlying(record.level);
    // "[timestamp] message", cut to what fits in one LOG packet
    int length = std::snprintf(entry.text, sizeof(entry.text), "[%lu] %s",
                               static_cast<unsigned long>(record.timestamp),
                               record.message != nullptr ? record.message : "");
    // nothing to send
    if (length <= 0) {
        return;
    }
    // snprintf returns the full length even when it had to cut the text
    entry.length = static_cast<std::uint8_t>(std::min<int>(length, packets::MAX_LOG_TEXT));

    std::lock_guard<pros::Mutex> lock(m_mutex);
    // queue full, so drop the record rather than block the robot
    if (m_count == QUEUE_SIZE) {
        return;
    }
    // add to the back of the ring; % wraps past the last slot back to 0
    m_queue[(m_head + m_count) % QUEUE_SIZE] = entry;
    m_count++;
}

bool Logger::flush(std::uint32_t timeoutMs) {
    std::uint32_t start = pros::millis();
    while (true) {
        {
            // only hold the lock long enough to check the count
            std::lock_guard<pros::Mutex> lock(m_mutex);
            if (m_count == 0) {
                return true;
            }
        }
        if (pros::millis() - start >= timeoutMs) {
            return false;
        }
        // give the communication task time to send the next entry
        pros::delay(5);
    }
}

bool Logger::next(LogEntry& entry) {
    std::lock_guard<pros::Mutex> lock(m_mutex);
    // nothing waiting
    if (m_count == 0) {
        return false;
    }
    // take from the front of the ring and move the front forward
    entry = m_queue[m_head];
    m_head = (m_head + 1) % QUEUE_SIZE;
    m_count--;
    return true;
}

ErrorReporter::ErrorReporter(Logger& logger)
    : m_logger(logger) {}

void ErrorReporter::report(const ErrorEvent& event) {
    // "<code>: <message>", e.g. "sensor unavailable: left tracking wheel"
    char text[packets::MAX_LOG_TEXT + 1];
    std::snprintf(text, sizeof(text), "%s: %s", codeName(event.code),
                  event.message != nullptr ? event.message : "");
    m_logger.log(LogRecord{pros::millis(), text, LogLevel::Error});
}

} // namespace brain
