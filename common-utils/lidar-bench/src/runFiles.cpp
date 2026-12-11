#include "runFiles.hpp"

#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>

namespace {

/**
 * @brief Splits a CSV line at commas.
 *
 * @param line The line.
 * @return std::vector<std::string> The columns.
 */
std::vector<std::string> splitColumns(const std::string& line) {
    std::vector<std::string> columns;
    std::string column;
    std::istringstream stream(line);
    while (std::getline(stream, column, ',')) {
        columns.push_back(column);
    }

    // a trailing comma ends with an empty column
    if (!line.empty() && line.back() == ',') {
        columns.emplace_back();
    }
    return columns;
}

/**
 * @brief Parses a whole column as an unsigned integer.
 *
 * @param text The column.
 * @param out Set to the value if it parses.
 * @return bool false if the column isn't a whole unsigned integer.
 */
bool parseU64(const std::string& text, uint64_t& out) {
    if (text.empty()) {
        return false;
    }
    char* end = nullptr;
    out = std::strtoull(text.c_str(), &end, 10);
    return *end == '\0';
}

/**
 * @brief Parses a whole column as a double.
 *
 * @param text The column.
 * @param out Set to the value if it parses.
 * @return bool false if the column isn't a whole number.
 */
bool parseDouble(const std::string& text, double& out) {
    if (text.empty()) {
        return false;
    }
    char* end = nullptr;
    out = std::strtod(text.c_str(), &end);
    return *end == '\0';
}

/**
 * @brief Reads meta.txt.
 *
 * @param path File path.
 * @param meta Filled with every key=value line.
 * @return bool false if the file can't be opened.
 */
bool readMeta(const std::string& path, RunMeta& meta) {
    std::ifstream file(path);
    if (!file) {
        return false;
    }

    // each key=value line, skipping blank lines and # comments
    std::string line;
    while (std::getline(file, line)) {
        if (line.empty() || line[0] == '#') {
            continue;
        }
        const std::size_t eq = line.find('=');
        if (eq == std::string::npos) {
            continue;
        }
        meta.values[line.substr(0, eq)] = line.substr(eq + 1);
    }
    return true;
}

/**
 * @brief Reads health.csv.
 *
 * @param path File path.
 * @param out Filled with every row.
 * @return bool false if the file is missing, its header is wrong or a row doesn't parse.
 */
bool readHealth(const std::string& path, std::vector<HealthRecord>& out) {
    std::ifstream file(path);
    std::string line;

    // if the header isn't HEALTH_HEADER return false
    if (!file || !std::getline(file, line) || line != HEALTH_HEADER) {
        std::fprintf(stderr, "%s: missing or wrong header\n", path.c_str());
        return false;
    }

    std::size_t lineNo = 1;
    while (std::getline(file, line)) {
        ++lineNo;
        if (line.empty()) {
            continue;
        }

        // if a row doesn't have 18 columns that all parse return false
        const std::vector<std::string> c = splitColumns(line);
        HealthRecord r;
        uint64_t points = 0;
        uint64_t uart = 0;
        const bool ok = c.size() == 18 && parseU64(c[0], r.sweep) && parseU64(c[1], r.tUs) && parseU64(c[2], points) &&
                        parseU64(c[3], r.sweeps) && parseU64(c[4], r.droppedSweeps) && parseU64(c[5], r.readErrors) &&
                        parseU64(c[6], r.framingErrors) && parseU64(c[7], r.parityErrors) &&
                        parseU64(c[8], r.overrunErrors) && parseU64(c[9], r.checksumErrors) &&
                        parseU64(c[10], r.bufferOverrunErrors) && parseU64(c[11], uart) && parseU64(c[12], r.syncLoss) &&
                        parseU64(c[13], r.callbackErrors) && parseU64(c[14], r.restarts) &&
                        parseDouble(c[15], r.lastSweepHz) && parseU64(c[16], r.lastSweepPeriodUs) &&
                        parseU64(c[17], r.lastSweepJitterUs);
        if (!ok) {
            std::fprintf(stderr, "%s:%zu: bad row\n", path.c_str(), lineNo);
            return false;
        }
        r.points = static_cast<std::size_t>(points);
        r.uartCountersAvailable = uart != 0;
        out.push_back(r);
    }
    return true;
}

/**
 * @brief Reads sweeps.csv, one row per return, grouped into sweeps.
 *
 * @param path File path.
 * @param out Filled with every sweep in file order.
 * @return bool false if the file is missing, its header is wrong or a row doesn't parse.
 */
bool readSweeps(const std::string& path, std::vector<SweepRecord>& out) {
    std::ifstream file(path);
    std::string line;

    // if the header isn't SWEEPS_HEADER return false
    if (!file || !std::getline(file, line) || line != SWEEPS_HEADER) {
        std::fprintf(stderr, "%s: missing or wrong header\n", path.c_str());
        return false;
    }

    std::size_t lineNo = 1;
    while (std::getline(file, line)) {
        ++lineNo;
        if (line.empty()) {
            continue;
        }

        // if a row doesn't have 7 columns that all parse return false
        const std::vector<std::string> c = splitColumns(line);
        uint64_t sweep = 0;
        uint64_t tStart = 0;
        uint64_t tEnd = 0;
        BenchPoint p;
        double quality = 0.0;
        const bool ok = c.size() == 7 && parseU64(c[0], sweep) && parseU64(c[1], tStart) && parseU64(c[2], tEnd) &&
                        parseU64(c[3], p.stampUs) && parseDouble(c[4], p.rangeIn) && parseDouble(c[5], p.bearingRad) &&
                        parseDouble(c[6], quality);
        if (!ok) {
            std::fprintf(stderr, "%s:%zu: bad row\n", path.c_str(), lineNo);
            return false;
        }
        p.quality = static_cast<int>(quality);

        // if this row starts a new sweep add one
        if (out.empty() || out.back().index != sweep) {
            SweepRecord record;
            record.index = sweep;
            record.tStartUs = tStart;
            record.tEndUs = tEnd;
            out.push_back(record);
        }
        out.back().points.push_back(p);
    }
    return true;
}

}

std::optional<double> RunMeta::number(const std::string& key) const {
    const auto found = values.find(key);
    if (found == values.end()) {
        return std::nullopt;
    }
    double value = 0.0;
    if (!parseDouble(found->second, value)) {
        return std::nullopt;
    }
    return value;
}

std::string RunMeta::text(const std::string& key, const std::string& fallback) const {
    const auto found = values.find(key);
    return found == values.end() ? fallback : found->second;
}

std::string Run::name() const {
    // label if there is one, else the last part of the folder path
    const std::string label = meta.text("label");
    if (!label.empty()) {
        return label;
    }
    std::string trimmed = dir;
    while (trimmed.size() > 1 && trimmed.back() == '/') {
        trimmed.pop_back();
    }
    const std::size_t slash = trimmed.find_last_of('/');
    return slash == std::string::npos ? trimmed : trimmed.substr(slash + 1);
}

std::optional<Run> readRun(const std::string& dir, bool withSweeps) {
    Run run;
    run.dir = dir;

    // if meta.txt is missing it isn't a run folder
    if (!readMeta(dir + "/meta.txt", run.meta)) {
        std::fprintf(stderr, "%s: no meta.txt, not a lidar_record run\n", dir.c_str());
        return std::nullopt;
    }
    if (!readHealth(dir + "/health.csv", run.health)) {
        return std::nullopt;
    }

    // if sweeps are wanted and the run has them read them
    if (withSweeps) {
        if (run.meta.text("health_only") == "1") {
            std::fprintf(stderr, "%s: recorded with --health-only, it has no sweeps\n", dir.c_str());
            return std::nullopt;
        }
        if (!readSweeps(dir + "/sweeps.csv", run.sweeps)) {
            return std::nullopt;
        }
    }
    return run;
}

bool writeMeta(const std::string& dir, const RunMeta& meta) {
    std::ofstream file(dir + "/meta.txt");
    if (!file) {
        return false;
    }
    for (const auto& [key, value] : meta.values) {
        file << key << '=' << value << '\n';
    }
    return static_cast<bool>(file);
}

std::string healthLine(const HealthRecord& r) {
    char buf[512];
    std::snprintf(buf, sizeof(buf), "%llu,%llu,%zu,%llu,%llu,%llu,%llu,%llu,%llu,%llu,%llu,%d,%llu,%llu,%llu,%.6f,%llu,%llu",
                  static_cast<unsigned long long>(r.sweep), static_cast<unsigned long long>(r.tUs), r.points,
                  static_cast<unsigned long long>(r.sweeps), static_cast<unsigned long long>(r.droppedSweeps),
                  static_cast<unsigned long long>(r.readErrors), static_cast<unsigned long long>(r.framingErrors),
                  static_cast<unsigned long long>(r.parityErrors), static_cast<unsigned long long>(r.overrunErrors),
                  static_cast<unsigned long long>(r.checksumErrors),
                  static_cast<unsigned long long>(r.bufferOverrunErrors), r.uartCountersAvailable ? 1 : 0,
                  static_cast<unsigned long long>(r.syncLoss), static_cast<unsigned long long>(r.callbackErrors),
                  static_cast<unsigned long long>(r.restarts), r.lastSweepHz,
                  static_cast<unsigned long long>(r.lastSweepPeriodUs),
                  static_cast<unsigned long long>(r.lastSweepJitterUs));
    return buf;
}
