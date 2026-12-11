#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

/**
 * @brief One LiDAR return as recorded, the same fields as the driver's LidarPoint.
 */
struct BenchPoint {
    double rangeIn = 0.0; ///< range (in)
    double bearingRad = 0.0; ///< sensor frame, clockwise positive, (-pi, pi]
    uint64_t stampUs = 0; ///< monotonic time of the return (us)
    int quality = 0; ///< SDK quality
};

/**
 * @brief One recorded sweep.
 */
struct SweepRecord {
    uint64_t index = 0; ///< sweep number in the run, from 0
    uint64_t tStartUs = 0; ///< first return's time (us)
    uint64_t tEndUs = 0; ///< last return's time (us)
    std::vector<BenchPoint> points; ///< returns, in bearing order
};

/**
 * @brief The driver's health counters after one sweep, the same fields as LidarHealth.
 */
struct HealthRecord {
    uint64_t sweep = 0; ///< sweep number this row follows
    uint64_t tUs = 0; ///< monotonic time the recorder logged it (us)
    std::size_t points = 0; ///< returns in that sweep
    uint64_t sweeps = 0; ///< sweeps the driver published
    uint64_t droppedSweeps = 0; ///< sweeps the driver dropped
    uint64_t readErrors = 0; ///< SDK and UART read errors
    uint64_t framingErrors = 0; ///< UART framing errors
    uint64_t parityErrors = 0; ///< UART parity errors
    uint64_t overrunErrors = 0; ///< UART overruns
    uint64_t checksumErrors = 0; ///< SDK checksum errors
    uint64_t bufferOverrunErrors = 0; ///< UART buffer overruns
    bool uartCountersAvailable = false; ///< true if the UART counters above are real
    uint64_t syncLoss = 0; ///< sweep sync losses
    uint64_t callbackErrors = 0; ///< callback exceptions
    uint64_t restarts = 0; ///< driver reconnects
    double lastSweepHz = 0.0; ///< rate of the last sweep (Hz)
    uint64_t lastSweepPeriodUs = 0; ///< period of the last sweep (us)
    uint64_t lastSweepJitterUs = 0; ///< change in period from the sweep before (us)
};

/**
 * @brief meta.txt, the run's setup as key=value lines.
 */
struct RunMeta {
    std::map<std::string, std::string> values; ///< every key and its text

    /**
     * @brief A key's value as a number.
     *
     * @param key Key to look up.
     * @return std::optional<double> Nothing if the key is missing or isn't a number.
     */
    std::optional<double> number(const std::string& key) const;

    /**
     * @brief A key's value as text.
     *
     * @param key Key to look up.
     * @param fallback Returned if the key is missing.
     * @return std::string The value, or fallback.
     */
    std::string text(const std::string& key, const std::string& fallback = "") const;
};

/**
 * @brief One run folder written by lidar_record.
 */
struct Run {
    std::string dir; ///< folder it was read from
    RunMeta meta; ///< meta.txt
    std::vector<SweepRecord> sweeps; ///< sweeps.csv, empty for a --health-only run
    std::vector<HealthRecord> health; ///< health.csv

    /**
     * @brief Short name for tables, the label from meta.txt or the folder name.
     *
     * @return std::string The name.
     */
    std::string name() const;
};

/// @brief header of sweeps.csv
constexpr const char* SWEEPS_HEADER = "sweep,tStartUs,tEndUs,stampUs,rangeIn,bearingRad,quality";

/// @brief header of health.csv
constexpr const char* HEALTH_HEADER =
    "sweep,tUs,points,sweeps,droppedSweeps,readErrors,framingErrors,parityErrors,overrunErrors,checksumErrors,"
    "bufferOverrunErrors,uartCountersAvailable,syncLoss,callbackErrors,restarts,lastSweepHz,lastSweepPeriodUs,"
    "lastSweepJitterUs";

/**
 * @brief Reads a run folder.
 *
 * @param dir Folder written by lidar_record.
 * @param withSweeps false skips sweeps.csv, for the subcommands that only need health.csv.
 * @return std::optional<Run> Nothing if meta.txt or health.csv is missing, or a file doesn't parse. The reason is printed.
 */
std::optional<Run> readRun(const std::string& dir, bool withSweeps = true);

/**
 * @brief Writes meta.txt.
 *
 * @param dir Run folder.
 * @param meta Keys and values.
 * @return bool false if the file couldn't be written.
 */
bool writeMeta(const std::string& dir, const RunMeta& meta);

/**
 * @brief One health.csv row in HEALTH_HEADER order.
 *
 * @param record The row.
 * @return std::string The line, without a newline.
 */
std::string healthLine(const HealthRecord& record);
