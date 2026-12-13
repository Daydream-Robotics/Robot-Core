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
    uint64_t standardErrors = 0; ///< standard-format frames with bad framing or an invalid angle, also in readErrors.
                                 ///< 0 for runs recorded before the column was added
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

    /**
     * @brief The run's sensor from the sensor key in meta.txt, A if it's missing. See parseSensor().
     *
     * @return int 0 for A (LIDAR_0_*), 1 for B (LIDAR_1_*), -1 if the key isn't a sensor.
     */
    int sensor() const;
};

/**
 * @brief Reads a sensor id, the LidarSensor letter or its number (runs recorded before the letters wrote 0 or 1).
 *
 * @param text "A", "a" or "0" for sensor A, "B", "b" or "1" for sensor B.
 * @return std::optional<int> 0 for A, 1 for B (LidarSensor's value), nothing for anything else.
 */
std::optional<int> parseSensor(const std::string& text);

/**
 * @brief A sensor index's letter, for printing.
 *
 * @param sensor 0 for A or 1 for B, as Run::sensor() gives.
 * @return const char* "A", "B", or "?" for anything else.
 */
const char* sensorLetter(int sensor);

/// @brief header of sweeps.csv
constexpr const char* SWEEPS_HEADER = "sweep,tStartUs,tEndUs,stampUs,rangeIn,bearingRad,quality";

/// @brief header of health.csv
constexpr const char* HEALTH_HEADER =
    "sweep,tUs,points,sweeps,droppedSweeps,readErrors,framingErrors,parityErrors,overrunErrors,checksumErrors,"
    "bufferOverrunErrors,uartCountersAvailable,syncLoss,callbackErrors,restarts,lastSweepHz,lastSweepPeriodUs,"
    "lastSweepJitterUs,standardErrors";

/// @brief header of health.csv from before standardErrors was added, still read
constexpr const char* HEALTH_HEADER_NO_STANDARD =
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

/// @brief file in the runs folder that says which port is sensor A and which is B, written by lidar_bench which
constexpr const char* SENSORS_FILE = "sensors.txt";

/**
 * @brief File in the runs folder with a sensor's last run folder, written by lidar_record. One per sensor, so two
 * recorders running at once (one per sensor, as the UI starts them) don't overwrite each other.
 *
 * @param sensor "A" or "B".
 * @return std::string last_lidar_A.txt or last_lidar_B.txt.
 */
std::string lastRunFile(const std::string& sensor);

/**
 * @brief The runs folder when none is given.
 *
 * @return std::string ~/runs, or runs in the current folder if HOME isn't set.
 */
std::string defaultRunsDir();

/**
 * @brief Reads a file of key=value lines, blank lines and # comments skipped.
 *
 * @param path File path.
 * @return std::map<std::string, std::string> Every key and its value, empty if the file is missing.
 */
std::map<std::string, std::string> readKeyValues(const std::string& path);

/**
 * @brief Writes a file of key=value lines.
 *
 * @param path File path.
 * @param values Keys and values.
 * @return bool false if the file couldn't be written.
 */
bool writeKeyValues(const std::string& path, const std::map<std::string, std::string>& values);

/**
 * @brief The last recording's run folders, from each sensor's lastRunFile().
 *
 * Both sensors' folders are returned only if their recordings overlapped in time, so a new A run isn't paired with
 * an old B one. Otherwise only the one that finished last is returned, and stderr says which was left out.
 *
 * @param runsDir Runs folder.
 * @return std::vector<std::string> The folders, A first, empty if neither file names a folder.
 */
std::vector<std::string> readLastRuns(const std::string& runsDir);

/**
 * @brief Saves a sensor's run folder as its last recording, in lastRunFile(sensor).
 *
 * @param runsDir Runs folder.
 * @param sensor "A" or "B".
 * @param dir The run folder.
 * @return bool false if the file couldn't be written.
 */
bool writeLastRun(const std::string& runsDir, const std::string& sensor, const std::string& dir);

/**
 * @brief Writes meta.txt.
 *
 * @param dir Run folder.
 * @param meta Keys and values.
 * @return bool false if the file couldn't be written.
 */
bool writeMeta(const std::string& dir, const RunMeta& meta);
