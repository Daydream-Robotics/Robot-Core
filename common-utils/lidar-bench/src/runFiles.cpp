#include "runFiles.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <sstream>

namespace {

/**
 * @brief Parses a whole column as a number.
 *
 * @param text The column.
 * @param out Set to the value if it parses.
 * @return bool false if the column isn't a whole number or isn't finite (nan, inf).
 */
bool parseDouble(const std::string& text, double& out) {
    char* end = nullptr;
    out = std::strtod(text.c_str(), &end);
    return !text.empty() && *end == '\0' && std::isfinite(out);
}

/**
 * @brief A parsed column as a counter or stamp: a whole number from 0 to 2^53, the largest a double holds exactly.
 *
 * @param value The column's number.
 * @param out Set to the value if it is one.
 * @return bool false if it's negative, has a fraction or is too large, casting those to uint64_t is undefined.
 */
bool toCount(double value, uint64_t& out) {
    if (!(value >= 0.0 && value <= 9007199254740992.0 && value == std::floor(value))) {
        return false;
    }
    out = static_cast<uint64_t>(value);
    return true;
}

/**
 * @brief Reads a CSV of numbers row by row.
 *
 * @param path File path.
 * @param header The first line it must have.
 * @param columns Columns every row must have.
 * @param onRow Called with each row's numbers, returns false if a value is out of range for its column.
 * @param oldHeader An older first line also accepted, nullptr for none.
 * @param oldColumns Columns every row must have under oldHeader.
 * @return bool false if the file is missing, its header is wrong or a row doesn't parse or is out of range. The
 *         reason is printed.
 */
bool readCsv(const std::string& path, const char* header, std::size_t columns,
             const std::function<bool(const std::vector<double>&)>& onRow, const char* oldHeader = nullptr,
             std::size_t oldColumns = 0) {
    std::ifstream file(path);
    std::string line;
    if (!file || !std::getline(file, line) || (line != header && (!oldHeader || line != oldHeader))) {
        std::fprintf(stderr, "%s: missing or wrong header\n", path.c_str());
        return false;
    }
    if (line != header) {
        columns = oldColumns;
    }

    std::vector<double> row;
    for (std::size_t lineNo = 2; std::getline(file, line); ++lineNo) {
        if (line.empty()) {
            continue;
        }

        // if a row doesn't have every column as a number return false
        row.clear();
        bool ok = line.back() != ',';
        std::stringstream cells(line);
        for (std::string cell; std::getline(cells, cell, ',');) {
            double value = 0.0;
            ok = ok && parseDouble(cell, value);
            row.push_back(value);
        }
        if (!ok || row.size() != columns || !onRow(row)) {
            std::fprintf(stderr, "%s:%zu: bad row\n", path.c_str(), lineNo);
            return false;
        }
    }
    return true;
}

}

std::optional<double> RunMeta::number(const std::string& key) const {
    double value = 0.0;
    const auto found = values.find(key);
    return found != values.end() && parseDouble(found->second, value) ? std::optional<double>(value) : std::nullopt;
}

std::string RunMeta::text(const std::string& key, const std::string& fallback) const {
    const auto found = values.find(key);
    return found == values.end() ? fallback : found->second;
}

int Run::sensor() const {
    return parseSensor(meta.text("sensor", "A")).value_or(-1);
}

std::optional<int> parseSensor(const std::string& text) {
    if (text == "A" || text == "a" || text == "0") {
        return 0;
    }
    if (text == "B" || text == "b" || text == "1") {
        return 1;
    }
    return std::nullopt;
}

const char* sensorLetter(int sensor) {
    return sensor == 0 ? "A" : sensor == 1 ? "B" : "?";
}

std::string Run::name() const {
    // label if there is one, else the last part of the folder path
    const std::string label = meta.text("label");
    if (!label.empty()) {
        return label;
    }
    const std::string trimmed = dir.substr(0, dir.find_last_not_of('/') + 1);
    return trimmed.substr(trimmed.find_last_of('/') + 1);
}

std::optional<Run> readRun(const std::string& dir, bool withSweeps) {
    Run run;
    run.dir = dir;

    // meta.txt: key=value lines, blank lines and # comments skipped
    std::ifstream meta(dir + "/meta.txt");
    if (!meta) {
        std::fprintf(stderr, "%s: no meta.txt, not a lidar_record run\n", dir.c_str());
        return std::nullopt;
    }
    for (std::string line; std::getline(meta, line);) {
        const std::size_t eq = line.find('=');
        if (!line.empty() && line[0] != '#' && eq != std::string::npos) {
            run.meta.values[line.substr(0, eq)] = line.substr(eq + 1);
        }
    }

    // health.csv, one row per sweep in HEALTH_HEADER order, or HEALTH_HEADER_NO_STANDARD for older runs
    const auto onHealth = [&](const std::vector<double>& v) {
        HealthRecord r;
        uint64_t* counters[] = {&r.sweep, &r.tUs, nullptr, &r.sweeps, &r.droppedSweeps, &r.readErrors, &r.framingErrors,
                                &r.parityErrors, &r.overrunErrors, &r.checksumErrors, &r.bufferOverrunErrors, nullptr,
                                &r.syncLoss, &r.callbackErrors, &r.restarts, nullptr, &r.lastSweepPeriodUs,
                                &r.lastSweepJitterUs, &r.standardErrors};
        // every column but lastSweepHz is a whole number, points and uartCountersAvailable included
        for (std::size_t i = 0; i < v.size(); ++i) {
            uint64_t count = 0;
            if (i != 15 && !toCount(v[i], count)) {
                return false;
            }
            if (counters[i]) {
                *counters[i] = count;
            }
        }
        if (v[11] > 1.0 || v[15] < 0.0) {
            return false;
        }
        r.points = static_cast<std::size_t>(v[2]);
        r.uartCountersAvailable = v[11] != 0.0;
        r.lastSweepHz = v[15];
        run.health.push_back(r);
        return true;
    };
    const bool healthOk = readCsv(dir + "/health.csv", HEALTH_HEADER, 19, onHealth, HEALTH_HEADER_NO_STANDARD, 18);
    if (!healthOk) {
        return std::nullopt;
    }

    // if sweeps are wanted read sweeps.csv, one row per return, grouped into sweeps
    if (withSweeps) {
        if (run.meta.text("health_only") == "1") {
            std::fprintf(stderr, "%s: recorded with --health-only, it has no sweeps\n", dir.c_str());
            return std::nullopt;
        }
        const bool sweepsOk = readCsv(dir + "/sweeps.csv", SWEEPS_HEADER, 7, [&](const std::vector<double>& v) {
            // sweep, the three stamps and quality are whole numbers, range and bearing any finite number
            uint64_t index = 0;
            uint64_t tStart = 0;
            uint64_t tEnd = 0;
            uint64_t stamp = 0;
            uint64_t quality = 0;
            if (!toCount(v[0], index) || !toCount(v[1], tStart) || !toCount(v[2], tEnd) || !toCount(v[3], stamp) ||
                !toCount(v[6], quality) || quality > 255) {
                return false;
            }
            if (run.sweeps.empty() || run.sweeps.back().index != index) {
                run.sweeps.push_back({index, tStart, tEnd, {}});
            }
            run.sweeps.back().points.push_back({v[4], v[5], stamp, static_cast<int>(quality)});
            return true;
        });
        if (!sweepsOk) {
            return std::nullopt;
        }
    }
    return run;
}

bool writeMeta(const std::string& dir, const RunMeta& meta) {
    return writeKeyValues(dir + "/meta.txt", meta.values);
}

std::string defaultRunsDir() {
    const char* home = std::getenv("HOME");
    return home ? std::string(home) + "/runs" : "runs";
}

std::map<std::string, std::string> readKeyValues(const std::string& path) {
    std::map<std::string, std::string> values;
    std::ifstream file(path);
    for (std::string line; std::getline(file, line);) {
        // if the line is blank, a comment or has no = skip it
        const std::size_t eq = line.find('=');
        if (line.empty() || line[0] == '#' || eq == std::string::npos) {
            continue;
        }
        values[line.substr(0, eq)] = line.substr(eq + 1);
    }
    return values;
}

bool writeKeyValues(const std::string& path, const std::map<std::string, std::string>& values) {
    std::ofstream file(path);
    for (const auto& [key, value] : values) {
        file << key << '=' << value << '\n';
    }
    return static_cast<bool>(file);
}

std::string lastRunFile(const std::string& sensor) {
    return "last_lidar_" + sensor + ".txt";
}

namespace {

/**
 * @brief When a run was recording, in seconds on the file clock: from its length before meta.txt's last write to
 * that write. The recorder writes meta.txt again when it stops, so its write time is the end of the run.
 *
 * @param dir Run folder.
 * @return std::optional<std::pair<double, double>> Start and end, nothing if meta.txt or its start_us and end_us are missing.
 */
std::optional<std::pair<double, double>> recordedSpan(const std::string& dir) {
    const std::string metaPath = dir + "/meta.txt";
    std::error_code ec;
    const auto written = std::filesystem::last_write_time(metaPath, ec);
    if (ec) {
        return std::nullopt;
    }
    const std::map<std::string, std::string> meta = readKeyValues(metaPath);
    double startUs = 0.0;
    double endUs = 0.0;
    if (!meta.count("start_us") || !meta.count("end_us") || !parseDouble(meta.at("start_us"), startUs) ||
        !parseDouble(meta.at("end_us"), endUs) || endUs < startUs) {
        return std::nullopt;
    }
    const double end = std::chrono::duration<double>(written.time_since_epoch()).count();
    return std::make_pair(end - (endUs - startUs) * 1e-6, end);
}

}

std::vector<std::string> readLastRuns(const std::string& runsDir) {
    // each sensor's last folder, if its file names one
    std::vector<std::string> dirs;
    for (const char* sensor : {"A", "B"}) {
        std::ifstream file(runsDir + "/" + lastRunFile(sensor));
        std::string line;
        if (std::getline(file, line) && !line.empty()) {
            dirs.push_back(line);
        }
    }
    if (dirs.size() < 2) {
        return dirs;
    }

    // if both recordings overlapped in time (with a second of slack) they're one recording, keep both
    const std::optional<std::pair<double, double>> a = recordedSpan(dirs[0]);
    const std::optional<std::pair<double, double>> b = recordedSpan(dirs[1]);
    if (a && b && a->first <= b->second + 1.0 && b->first <= a->second + 1.0) {
        return dirs;
    }

    // otherwise keep the one that finished last, A if that can't be told
    const bool keepB = a && b && b->second > a->second;
    std::fprintf(stderr, "%s wasn't recorded at the same time as %s, using only the newer one\n",
                 dirs[keepB ? 0 : 1].c_str(), dirs[keepB ? 1 : 0].c_str());
    return {dirs[keepB ? 1 : 0]};
}

bool writeLastRun(const std::string& runsDir, const std::string& sensor, const std::string& dir) {
    std::ofstream file(runsDir + "/" + lastRunFile(sensor));
    file << dir << '\n';
    return static_cast<bool>(file);
}
