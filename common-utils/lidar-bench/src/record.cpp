// lidar_record: records one Slamtec sensor to a run folder for lidar_bench. Runs on the Nano.
//
//   lidar_record --dev /dev/ttyUSB0 --out runs/wall_24 --seconds 30 --set wall_in=24 --set label=wall_24
//
// Writes meta.txt (the setup, from --set), sweeps.csv (every return) and health.csv (the driver's
// counters after every sweep). Ctrl-C stops early and still writes everything. See README.md.

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <mutex>
#include <string>
#include <thread>

#include "perception/lidar/lidarDriver.hpp"
#include "runFiles.hpp"

namespace {

std::atomic<bool> g_stop{false}; ///< set by Ctrl-C

/**
 * @brief Ctrl-C handler, asks the main loop to stop.
 *
 * @param signal Signal number, unused.
 */
void onSignal(int signal) {
    (void)signal;
    g_stop = true;
}

/**
 * @brief Monotonic time, the same clock the driver stamps returns with.
 *
 * @return uint64_t Microseconds.
 */
uint64_t monotonicUs() {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(
                                     std::chrono::steady_clock::now().time_since_epoch())
                                     .count());
}

/**
 * @brief Prints how to call the program.
 *
 * @param program argv[0].
 */
void usage(const char* program) {
    std::fprintf(stderr,
                 "usage: %s --dev <port> --out <newDir> [options]\n"
                 "  --seconds <s>        how long to record (default 30)\n"
                 "  --baud <n>           UART baud (default 460800)\n"
                 "  --sensor <id>        sensor id written to the scans (default 0)\n"
                 "  --min-points <n>     driver's minPoints, smaller sweeps are dropped (default 50)\n"
                 "  --health-only        don't write sweeps.csv, for long health runs\n"
                 "  --set key=value      setup for meta.txt, repeat it (see README.md for the keys)\n",
                 program);
}

/**
 * @brief Copies the driver's health into a health.csv row.
 *
 * @param h Driver health.
 * @param sweep Sweep number the row follows.
 * @param points Returns in that sweep.
 * @return HealthRecord The row.
 */
HealthRecord toRecord(const LidarHealth& h, uint64_t sweep, std::size_t points) {
    HealthRecord r;
    r.sweep = sweep;
    r.tUs = monotonicUs();
    r.points = points;
    r.sweeps = h.sweeps;
    r.droppedSweeps = h.droppedSweeps;
    r.readErrors = h.readErrors;
    r.framingErrors = h.framingErrors;
    r.parityErrors = h.parityErrors;
    r.overrunErrors = h.overrunErrors;
    r.checksumErrors = h.checksumErrors;
    r.bufferOverrunErrors = h.bufferOverrunErrors;
    r.uartCountersAvailable = h.uartCountersAvailable;
    r.syncLoss = h.syncLoss;
    r.callbackErrors = h.callbackErrors;
    r.restarts = h.restarts;
    r.lastSweepHz = h.lastSweepHz;
    r.lastSweepPeriodUs = h.lastSweepPeriodUs;
    r.lastSweepJitterUs = h.lastSweepJitterUs;
    return r;
}

}

int main(int argc, char** argv) {
    LidarConfig cfg;
    std::string outDir;
    double seconds = 30.0;
    bool healthOnly = false;
    RunMeta meta;

    // read the options
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        const bool hasValue = i + 1 < argc;
        if (arg == "--dev" && hasValue) {
            cfg.device = argv[++i];
        }
        else if (arg == "--out" && hasValue) {
            outDir = argv[++i];
        }
        else if (arg == "--seconds" && hasValue) {
            seconds = std::atof(argv[++i]);
        }
        else if (arg == "--baud" && hasValue) {
            cfg.baud = std::atoi(argv[++i]);
        }
        else if (arg == "--sensor" && hasValue) {
            cfg.sensorId = static_cast<uint8_t>(std::atoi(argv[++i]));
        }
        else if (arg == "--min-points" && hasValue) {
            cfg.minPoints = static_cast<std::size_t>(std::atoi(argv[++i]));
        }
        else if (arg == "--health-only") {
            healthOnly = true;
        }
        else if (arg == "--set" && hasValue) {
            const std::string kv = argv[++i];
            const std::size_t eq = kv.find('=');
            if (eq == std::string::npos || eq == 0) {
                std::fprintf(stderr, "--set needs key=value, got %s\n", kv.c_str());
                return 2;
            }
            meta.values[kv.substr(0, eq)] = kv.substr(eq + 1);
        }
        else {
            usage(argv[0]);
            return 2;
        }
    }

    // if the port or folder is missing or the time isn't positive print the usage
    if (cfg.device.empty() || outDir.empty() || !(seconds > 0.0)) {
        usage(argv[0]);
        return 2;
    }

    // if the port doesn't exist stop here, the driver crashes when a port doesn't answer
    if (!std::filesystem::exists(cfg.device)) {
        std::fprintf(stderr, "%s doesn't exist, check the port with: ls /dev/ttyUSB* /dev/ttyACM*\n", cfg.device.c_str());
        return 1;
    }

    // if the folder exists don't overwrite it
    std::error_code ec;
    if (std::filesystem::exists(outDir)) {
        std::fprintf(stderr, "%s already exists, pick a new folder\n", outDir.c_str());
        return 1;
    }
    if (!std::filesystem::create_directories(outDir, ec)) {
        std::fprintf(stderr, "couldn't create %s: %s\n", outDir.c_str(), ec.message().c_str());
        return 1;
    }

    std::FILE* sweepsFile = nullptr;
    if (!healthOnly) {
        sweepsFile = std::fopen((outDir + "/sweeps.csv").c_str(), "w");
    }
    std::FILE* healthFile = std::fopen((outDir + "/health.csv").c_str(), "w");
    if ((!healthOnly && !sweepsFile) || !healthFile) {
        std::fprintf(stderr, "couldn't create the files in %s\n", outDir.c_str());
        return 1;
    }
    if (sweepsFile) {
        std::fprintf(sweepsFile, "%s\n", SWEEPS_HEADER);
    }
    std::fprintf(healthFile, "%s\n", HEALTH_HEADER);

    // the setup, written now so a crash still leaves it, and again at the end with the counts
    const uint64_t startUs = monotonicUs();
    meta.values["device"] = cfg.device;
    meta.values["baud"] = std::to_string(cfg.baud);
    meta.values["sensor"] = std::to_string(cfg.sensorId);
    meta.values["min_points"] = std::to_string(cfg.minPoints);
    meta.values["seconds"] = std::to_string(seconds);
    meta.values["start_us"] = std::to_string(startUs);
    meta.values["health_only"] = healthOnly ? "1" : "0";
    writeMeta(outDir, meta);

    // scans from the driver thread wait here for the main thread to write them
    std::mutex queueMutex;
    std::condition_variable queueReady;
    std::deque<Scan> queue;

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    LidarDriver driver(cfg);
    const bool started = driver.start([&](const Scan& scan) {
        {
            std::lock_guard<std::mutex> lock(queueMutex);
            queue.push_back(scan);
        }
        queueReady.notify_one();
    });
    if (!started) {
        std::fprintf(stderr, "the driver didn't start, check the options\n");
        return 1;
    }
    std::fprintf(stderr, "recording %s for %.0f s, Ctrl-C stops early\n", cfg.device.c_str(), seconds);

    const uint64_t endUs = startUs + static_cast<uint64_t>(seconds * 1e6);
    uint64_t sweep = 0;
    uint64_t firstSweepUs = 0;
    uint64_t lastPrintUs = startUs;

    // write each sweep as it arrives until the time is up or Ctrl-C
    while (!g_stop && monotonicUs() < endUs) {
        Scan scan;
        {
            std::unique_lock<std::mutex> lock(queueMutex);
            queueReady.wait_for(lock, std::chrono::milliseconds(200), [&] { return !queue.empty(); });
            if (queue.empty()) {
                continue;
            }
            scan = std::move(queue.front());
            queue.pop_front();
        }

        if (sweep == 0) {
            firstSweepUs = monotonicUs();
        }

        // one sweeps.csv row per return
        if (sweepsFile) {
            for (const LidarPoint& p : scan.points) {
                std::fprintf(sweepsFile, "%llu,%llu,%llu,%llu,%.4f,%.6f,%u\n", static_cast<unsigned long long>(sweep),
                             static_cast<unsigned long long>(scan.tStartUs),
                             static_cast<unsigned long long>(scan.tEndUs), static_cast<unsigned long long>(p.stampUs),
                             p.rangeIn, p.bearingRad, unsigned(p.quality));
            }
        }

        // the driver's counters after this sweep
        std::fprintf(healthFile, "%s\n", healthLine(toRecord(driver.health(), sweep, scan.points.size())).c_str());
        ++sweep;

        // if a second has passed print progress
        const uint64_t now = monotonicUs();
        if (now - lastPrintUs >= 1000000) {
            const LidarHealth h = driver.health();
            std::fprintf(stderr, "  %4.0f s  sweeps %llu  %.1f Hz  points %zu  dropped %llu  errors %llu\n",
                         (now - startUs) / 1e6, static_cast<unsigned long long>(sweep), h.lastSweepHz,
                         scan.points.size(), static_cast<unsigned long long>(h.droppedSweeps),
                         static_cast<unsigned long long>(h.readErrors));
            lastPrintUs = now;
        }
    }

    driver.stop();
    if (sweepsFile) {
        std::fclose(sweepsFile);
    }
    std::fclose(healthFile);

    // the setup again with how the run went
    meta.values["end_us"] = std::to_string(monotonicUs());
    meta.values["sweeps_written"] = std::to_string(sweep);
    meta.values["first_sweep_us"] = std::to_string(firstSweepUs);
    writeMeta(outDir, meta);

    std::fprintf(stderr, "wrote %llu sweeps to %s\n", static_cast<unsigned long long>(sweep), outDir.c_str());
    return sweep > 0 ? 0 : 1;
}
