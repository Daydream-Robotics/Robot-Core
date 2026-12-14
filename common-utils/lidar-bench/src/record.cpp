// lidar_record: records one or two Slamtec sensors to run folders for lidar_bench. Runs on the Nano.
//
//   lidar_record --dev /dev/serial/by-path/<port> --sensor A --out runs/wall_24 --seconds 30 --set wall_in=24 --set label=wall_24
//   lidar_record --label self --on-robot
//   lidar_record --info
//
// Writes meta.txt (the setup, from --set), sweeps.csv (every return) and health.csv (the driver's
// counters after every sweep) for each sensor. Ctrl-C stops early and still writes everything. Without
// --dev it records the sensors saved in ~/runs/sensors.txt. Each sensor's folder is saved to
// ~/runs/last_lidar_A.txt or last_lidar_B.txt for lidar_bench. --info prints what every C1 plugged in
// reports about itself and records nothing. See README.md.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <deque>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "perception/lidar/lidarDriver.hpp"
#include "runFiles.hpp"

namespace {

std::atomic<bool> g_stop{false}; ///< set by Ctrl-C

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
 * @brief The local date and time for folder names.
 *
 * @return std::string YYYYMMDD_HHMMSS.
 */
std::string timeStamp() {
    const std::time_t now = std::time(nullptr);
    std::tm local{};
    localtime_r(&now, &local);
    char text[32];
    std::strftime(text, sizeof(text), "%Y%m%d_%H%M%S", &local);
    return text;
}

/**
 * @brief Prints how to call the program.
 *
 * @param program argv[0].
 */
void usage(const char* program) {
    std::fprintf(stderr,
                 "usage: %s [--dev <port> [--out <dir>]]... [options]\n"
                 "       %s --info [--dev <port>]...\n"
                 "  --dev <port>         a sensor's port. A second --dev records both sensors at once, the --out,\n"
                 "                       --sensor and --expected-serial after each --dev are for that sensor.\n"
                 "                       Without --dev it records the sensors in <runs>/sensors.txt (saved by\n"
                 "                       lidar_bench which), or every C1 (CP210x port) in /dev/serial/by-id/\n"
                 "                       if there's no file\n"
                 "  --label <name>       same as --set label=<name>, names the folders\n"
                 "  --on-robot           same as --set on_robot=1\n"
                 "  --out <dir>          run folder for the --dev before it. Without it the folder is\n"
                 "                       <runs>/<label>_<A|B>_<date>_<time>. If it exists _2, _3... is added\n"
                 "  --runs <dir>         where folders without --out go (default ~/runs)\n"
                 "  --sensor <A|B>       which sensor, picks LIDAR_0_* (A) or LIDAR_1_* (B), 0 or 1 also work\n"
                 "                       (default A for the first --dev, B for the second)\n"
                 "  --expected-serial <hex>  the C1's 32-digit serial, the driver refuses any other sensor. Needed for a\n"
                 "                       /dev/ttyUSB* or /dev/ttyACM* port, those can swap on a reboot\n"
                 "  --seconds <s>        how long to record (default 30)\n"
                 "  --baud <n>           UART baud (default 460800)\n"
                 "  --min-points <n>     driver's minPoints, smaller sweeps are dropped (default 50)\n"
                 "  --health-only        don't write sweeps.csv, for long health runs\n"
                 "  --set key=value      setup for meta.txt, repeat it (see README.md for the keys). With two\n"
                 "                       sensors it goes in both, and a label gets _A or _B added\n"
                 "  --info               print each C1's serial, model, firmware and health and record nothing.\n"
                 "                       Without --dev it checks every C1 (CP210x port) in /dev/serial/by-id/\n",
                 program, program);
}

/**
 * @brief The USB serial ports in /dev/serial/by-id/, split into C1s and everything else.
 */
struct UsbPorts {
    std::vector<std::string> c1; ///< ports with a C1's Silicon Labs CP210x USB-UART bridge, sorted
    std::vector<std::string> other; ///< every other port, such as the V5 brain's when the link is over USB, sorted
};

/**
 * @brief Lists /dev/serial/by-id/ and keeps the C1s apart from the rest.
 *
 * A C1 talks over a Silicon Labs CP210x bridge, its by-id name has "Silicon_Labs" or "CP210" in it. Other ports are
 * never opened: the brain link may be one of them, and a C1 query sent into it would corrupt the link while
 * MPCController runs.
 *
 * @return UsbPorts The C1 ports and the others, both empty if the folder is missing.
 */
UsbPorts usbPorts() {
    UsbPorts ports;
    std::error_code ec;
    for (const auto& entry : std::filesystem::directory_iterator("/dev/serial/by-id", ec)) {
        const std::string name = entry.path().filename().string();
        const bool isC1 = name.find("Silicon_Labs") != std::string::npos || name.find("CP210") != std::string::npos;
        (isC1 ? ports.c1 : ports.other).push_back(entry.path().string());
    }
    std::sort(ports.c1.begin(), ports.c1.end());
    std::sort(ports.other.begin(), ports.other.end());
    return ports;
}

/**
 * @brief What a C1 reports about itself.
 */
struct C1Info {
    bool ok = false; ///< false if the port didn't open or the C1 didn't answer
    std::string error; ///< what failed, empty if ok
    std::string serial; ///< the C1's serial, 32 hex digits, what --expected-serial takes
    unsigned model = 0; ///< model byte, 0x41 for a C1
    unsigned firmwareMajor = 0; ///< firmware version before the dot
    unsigned firmwareMinor = 0; ///< firmware version after the dot
    unsigned hardware = 0; ///< hardware version
    int healthStatus = -1; ///< 0 good, 1 warning, 2 error, -1 if it didn't answer
    unsigned healthCode = 0; ///< the C1's error code, 0 if none
};

/**
 * @brief Opens a port, asks the C1 for its info and health, stops it and closes the port.
 *
 * @param device Serial port.
 * @param baud UART baud.
 * @return C1Info What it reported, ok false with the reason if it didn't.
 */
C1Info queryC1(const std::string& device, int baud) {
    C1Info out;

    // the SDK's serial channel and driver for this port
    auto channelResult = sl::createSerialPortChannel(device, baud);
    if (!channelResult || !*channelResult) {
        out.error = "couldn't create the serial channel";
        return out;
    }
    sl::IChannel* channel = *channelResult;
    auto driverResult = sl::createLidarDriver();
    if (!driverResult || !*driverResult) {
        delete channel;
        out.error = "couldn't create the SDK driver";
        return out;
    }
    sl::ILidarDriver* drv = *driverResult;

    // if the port doesn't open report it and skip the questions
    if (SL_IS_FAIL(drv->connect(channel))) {
        out.error = "the port didn't open. Unplug the USB cable for 5 s and plug it back in, dmesg shows the cause";
    }
    else {
        // ask for the info packet: model, firmware, hardware and serial
        sl_lidar_response_device_info_t info{};
        if (SL_IS_FAIL(drv->getDeviceInfo(info, 500))) {
            out.error = "the port opened but the C1 didn't answer, check its power and the TX and RX wires";
        }
        else {
            // the 16 serial bytes as 32 hex digits, the same form the driver prints and --expected-serial takes
            char serial[33]{};
            for (std::size_t i = 0; i < sizeof(info.serialnum); ++i) {
                std::snprintf(serial + 2 * i, 3, "%02X", unsigned(info.serialnum[i]));
            }
            out.ok = true;
            out.serial = serial;
            out.model = info.model;
            // the firmware version is major in the high byte and minor in the low byte
            out.firmwareMajor = info.firmware_version >> 8;
            out.firmwareMinor = info.firmware_version & 0xFF;
            out.hardware = info.hardware_version;

            // ask for its health, left as "no answer" if it doesn't reply
            sl_lidar_response_device_health_t health{};
            if (SL_IS_OK(drv->getHealth(health, 500))) {
                out.healthStatus = health.status;
                out.healthCode = health.error_code;
            }
        }
        // stop any scan and close the port
        drv->stop(300);
        drv->disconnect();
    }
    delete drv;
    delete channel;
    return out;
}

/**
 * @brief A health status as a string.
 *
 * @param status SDK health status, -1 if it didn't answer.
 * @return const char* "good", "warning", "error" or "no answer".
 */
const char* healthName(int status) {
    switch (status) {
        case SL_LIDAR_STATUS_OK:
            return "good";
        case SL_LIDAR_STATUS_WARNING:
            return "warning";
        case SL_LIDAR_STATUS_ERROR:
            return "error";
        default:
            return "no answer";
    }
}

/**
 * @brief Prints what every port's C1 reports: the ports given, or every C1 port in /dev/serial/by-id/.
 *
 * @param devices Ports from --dev, empty for every C1 by-id port (see usbPorts()).
 * @param baud UART baud.
 * @return int 0 if every C1 answered, 1 otherwise.
 */
int printInfo(std::vector<std::string> devices, int baud) {
    // if no port was given check every C1 port, and list the other USB serial ports without opening them
    if (devices.empty()) {
        const UsbPorts ports = usbPorts();
        for (const std::string& other : ports.other) {
            std::printf("%s\n  not a C1 (no CP210x USB-UART bridge), left alone\n", other.c_str());
        }
        devices = ports.c1;
        if (devices.empty()) {
            std::fprintf(stderr, "no C1 in /dev/serial/by-id/ (no Silicon Labs CP210x port), check the cables and lsusb\n");
            return 1;
        }
    }

    int failed = 0;
    for (const std::string& device : devices) {
        // the tty the name points to, e.g. /dev/ttyUSB0. If it doesn't exist count it as failed
        std::error_code ec;
        const std::filesystem::path resolved = std::filesystem::canonical(device, ec);
        std::printf("%s\n  port %s\n", device.c_str(), ec ? "doesn't exist" : resolved.c_str());
        if (ec) {
            ++failed;
            continue;
        }

        // if the C1 didn't answer print why
        const C1Info info = queryC1(device, baud);
        if (!info.ok) {
            std::printf("  FAILED: %s\n", info.error.c_str());
            ++failed;
            continue;
        }

        // what it reported, and its error code if it has one
        std::printf("  C1 serial %s (--expected-serial)\n  model 0x%02X%s, firmware %u.%02u, hardware %u\n"
                    "  health %s",
                    info.serial.c_str(), info.model, info.model == 0x41 ? " (C1)" : "", info.firmwareMajor,
                    info.firmwareMinor, info.hardware, healthName(info.healthStatus));
        if (info.healthCode != 0) {
            std::printf(", error code 0x%04X", info.healthCode);
        }
        std::printf("\n");
    }
    std::printf("%zu of %zu C1s answered\n", devices.size() - failed, devices.size());
    return failed == 0 ? 0 : 1;
}

/**
 * @brief Writes one health.csv row in HEALTH_HEADER order.
 *
 * @param file health.csv.
 * @param h Driver health.
 * @param sweep Sweep number the row follows.
 * @param points Returns in that sweep.
 */
void writeHealth(std::FILE* file, const LidarHealth& h, uint64_t sweep, std::size_t points) {
    using U = unsigned long long;
    std::fprintf(file, "%llu,%llu,%zu,%llu,%llu,%llu,%llu,%llu,%llu,%llu,%llu,%d,%llu,%llu,%llu,%.6f,%llu,%llu,%llu\n",
                 U(sweep), U(monotonicUs()), points, U(h.sweeps), U(h.droppedSweeps), U(h.readErrors), U(h.framingErrors),
                 U(h.parityErrors), U(h.overrunErrors), U(h.checksumErrors), U(h.bufferOverrunErrors),
                 h.uartCountersAvailable ? 1 : 0, U(h.syncLoss), U(h.callbackErrors), U(h.restarts), h.lastSweepHz,
                 U(h.lastSweepPeriodUs), U(h.lastSweepJitterUs), U(h.standardErrors));
}

/**
 * @brief One sensor being recorded: its options, files and the scans waiting to be written.
 */
struct Recording {
    LidarConfig cfg; ///< driver options, baud and minPoints filled in after parsing
    std::string outDir; ///< run folder
    bool sensorGiven = false; ///< true if --sensor was given for it
    RunMeta meta; ///< meta.txt
    std::FILE* sweepsFile = nullptr; ///< sweeps.csv, null for --health-only
    std::FILE* healthFile = nullptr; ///< health.csv
    std::deque<Scan> queue; ///< scans from the driver thread, guarded by the shared mutex
    std::unique_ptr<LidarDriver> driver; ///< the running driver
    uint64_t sweep = 0; ///< sweeps written
    uint64_t firstSweepUs = 0; ///< when the driver handed over the first sweep (us), set under the queue mutex
};

}

int main(int argc, char** argv) {
    // one entry per --dev, plus the options shared by every sensor
    std::vector<Recording> recordings;
    double seconds = 30.0;
    int baud = LidarConfig{}.baud;
    std::size_t minPoints = LidarConfig{}.minPoints;
    bool healthOnly = false;
    bool info = false;
    RunMeta shared;
    std::string runsDir = defaultRunsDir();

    // the sensor the next --out, --sensor or --expected-serial is for, a new one if there's none yet
    auto current = [&]() -> Recording& {
        if (recordings.empty()) {
            recordings.emplace_back();
        }
        return recordings.back();
    };

    // read the options. --out, --sensor and --expected-serial go to the last --dev, the rest apply to all
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        const bool hasValue = i + 1 < argc;
        if (arg == "--dev" && hasValue) {
            // if the last sensor already has a port start a new one
            if (recordings.empty() || !recordings.back().cfg.device.empty()) {
                recordings.emplace_back();
            }
            recordings.back().cfg.device = argv[++i];
        }
        else if (arg == "--out" && hasValue) {
            current().outDir = argv[++i];
        }
        else if (arg == "--runs" && hasValue) {
            runsDir = argv[++i];
        }
        else if (arg == "--seconds" && hasValue) {
            seconds = std::atof(argv[++i]);
        }
        else if (arg == "--baud" && hasValue) {
            baud = std::atoi(argv[++i]);
        }
        else if (arg == "--sensor" && hasValue) {
            const std::optional<int> sensor = parseSensor(argv[++i]);
            if (!sensor) {
                std::fprintf(stderr, "--sensor is A or B, got %s\n", argv[i]);
                return 2;
            }
            current().cfg.sensorId = *sensor == 1 ? LidarSensor::B : LidarSensor::A;
            current().sensorGiven = true;
        }
        else if (arg == "--expected-serial" && hasValue) {
            current().cfg.expectedSerial = argv[++i];
        }
        else if (arg == "--min-points" && hasValue) {
            minPoints = static_cast<std::size_t>(std::atoi(argv[++i]));
        }
        else if (arg == "--health-only") {
            healthOnly = true;
        }
        else if (arg == "--info") {
            info = true;
        }
        else if (arg == "--label" && hasValue) {
            shared.values["label"] = argv[++i];
        }
        else if (arg == "--on-robot") {
            shared.values["on_robot"] = "1";
        }
        else if (arg == "--set" && hasValue) {
            const std::string kv = argv[++i];
            const std::size_t eq = kv.find('=');
            if (eq == std::string::npos || eq == 0) {
                std::fprintf(stderr, "--set needs key=value, got %s\n", kv.c_str());
                return 2;
            }
            shared.values[kv.substr(0, eq)] = kv.substr(eq + 1);
        }
        else {
            usage(argv[0]);
            return 2;
        }
    }

    // if --info was given print every C1's info for the ports given, or all of them, and record nothing
    if (info) {
        std::vector<std::string> devices;
        for (const Recording& r : recordings) {
            if (!r.cfg.device.empty()) {
                devices.push_back(r.cfg.device);
            }
        }
        return printInfo(devices, baud);
    }

    // if no --dev was given record the ports in sensors.txt (written by lidar_bench which), or every C1 plugged in if
    // there's no file
    if (recordings.empty()) {
        const std::string sensorsPath = runsDir + "/" + SENSORS_FILE;
        const std::map<std::string, std::string> ports = readKeyValues(sensorsPath);
        if (ports.count("A") || ports.count("B")) {
            for (const std::string letter : {"A", "B"}) {
                if (!ports.count(letter)) {
                    continue;
                }
                Recording r;
                r.cfg.device = ports.at(letter);
                r.cfg.sensorId = letter == "A" ? LidarSensor::A : LidarSensor::B;
                r.sensorGiven = true;

                // the saved C1 serial makes the driver refuse any other C1 on that port
                if (ports.count(letter + "_serial")) {
                    r.cfg.expectedSerial = ports.at(letter + "_serial");
                }
                recordings.push_back(std::move(r));
            }
            std::fprintf(stderr, "sensors from %s\n", sensorsPath.c_str());
        }
        else {
            // only the C1 ports, the brain's USB link must not be opened
            const std::vector<std::string> found = usbPorts().c1;
            if (found.empty() || found.size() > 2) {
                std::fprintf(stderr, "%zu C1s in /dev/serial/by-id/, give the sensors with --dev\n", found.size());
                return 2;
            }
            for (const std::string& device : found) {
                Recording r;
                r.cfg.device = device;
                recordings.push_back(std::move(r));
            }
            std::fprintf(stderr, "no %s, recording every C1 plugged in. lidar_bench which saves which one is A and B\n",
                         sensorsPath.c_str());
        }
    }

    // if there are more than two sensors or the time isn't positive print the usage
    if (recordings.size() > 2 || !(seconds > 0.0)) {
        usage(argv[0]);
        return 2;
    }

    // if a sensor is missing its port print the usage, else give it the shared options and a default letter
    for (std::size_t i = 0; i < recordings.size(); ++i) {
        Recording& r = recordings[i];
        if (r.cfg.device.empty()) {
            usage(argv[0]);
            return 2;
        }
        r.cfg.baud = baud;
        r.cfg.minPoints = minPoints;
        if (!r.sensorGiven) {
            r.cfg.sensorId = i == 0 ? LidarSensor::A : LidarSensor::B;
        }
    }
    // if a sensor has no --out name its folder <runs>/<label>_<letter>_<date>_<time>, with "run" if there's no label.
    // trailing slashes come off every folder
    const std::string stamp = timeStamp();
    for (Recording& r : recordings) {
        if (r.outDir.empty()) {
            const std::string label = shared.values.count("label") ? shared.values.at("label") : "run";
            r.outDir = runsDir + "/" + label + "_" + lidarSensorName(r.cfg.sensorId) + "_" + stamp;
        }
        while (r.outDir.size() > 1 && r.outDir.back() == '/') {
            r.outDir.pop_back();
        }
    }

    // if there are two sensors they need different letters, ports and folders
    if (recordings.size() == 2) {
        if (recordings[0].cfg.sensorId == recordings[1].cfg.sensorId) {
            std::fprintf(stderr, "both ports are sensor %s, give one --sensor A and one --sensor B\n",
                         lidarSensorName(recordings[0].cfg.sensorId));
            return 2;
        }
        if (recordings[0].outDir == recordings[1].outDir || recordings[0].cfg.device == recordings[1].cfg.device) {
            std::fprintf(stderr, "the two sensors need different ports and folders\n");
            return 2;
        }
    }

    for (Recording& r : recordings) {
        // if the port doesn't exist stop here, the driver crashes when a port doesn't answer
        if (!std::filesystem::exists(r.cfg.device)) {
            std::fprintf(stderr, "%s doesn't exist, check the port with: ls -l /dev/serial/by-id/\n", r.cfg.device.c_str());
            return 1;
        }

        // the driver refuses a tty name without --expected-serial, say why before making the folder
#ifdef __linux__
        if (r.cfg.expectedSerial.empty() &&
            (r.cfg.device.rfind("/dev/ttyUSB", 0) == 0 || r.cfg.device.rfind("/dev/ttyACM", 0) == 0)) {
            std::fprintf(stderr, "%s can swap with the other sensor on a reboot: use its /dev/serial/by-id/ name, or pass "
                                 "--expected-serial\n",
                         r.cfg.device.c_str());
            return 2;
        }
#endif

        // if the folder exists add _2, _3 and so on until the name is free
        const std::string asked = r.outDir;
        for (int n = 2; std::filesystem::exists(r.outDir); ++n) {
            r.outDir = asked + "_" + std::to_string(n);
        }
        if (r.outDir != asked) {
            std::fprintf(stderr, "%s already exists, writing to %s\n", asked.c_str(), r.outDir.c_str());
        }
    }

    // ask each C1 for its serial for meta.txt. If a port doesn't open or the C1 doesn't answer stop before making folders
    for (Recording& r : recordings) {
        const C1Info c1 = queryC1(r.cfg.device, r.cfg.baud);
        if (!c1.ok) {
            std::fprintf(stderr, "%s: %s\n", r.cfg.device.c_str(), c1.error.c_str());
            return 1;
        }
        r.meta.values["c1_serial"] = c1.serial;
        std::fprintf(stderr, "sensor %s: %s, C1 serial %s, health %s\n", lidarSensorName(r.cfg.sensorId),
                     r.cfg.device.c_str(), c1.serial.c_str(), healthName(c1.healthStatus));
    }

    // make each run folder with its sweeps.csv and health.csv headers
    const uint64_t startUs = monotonicUs();
    for (Recording& r : recordings) {
        std::error_code ec;
        if (!std::filesystem::create_directories(r.outDir, ec)) {
            std::fprintf(stderr, "couldn't create %s: %s\n", r.outDir.c_str(), ec.message().c_str());
            return 1;
        }
        r.sweepsFile = healthOnly ? nullptr : std::fopen((r.outDir + "/sweeps.csv").c_str(), "w");
        r.healthFile = std::fopen((r.outDir + "/health.csv").c_str(), "w");
        if ((!healthOnly && !r.sweepsFile) || !r.healthFile) {
            std::fprintf(stderr, "couldn't create the files in %s\n", r.outDir.c_str());
            return 1;
        }
        if (r.sweepsFile) {
            std::fprintf(r.sweepsFile, "%s\n", SWEEPS_HEADER);
        }
        std::fprintf(r.healthFile, "%s\n", HEALTH_HEADER);

        // the setup, written now so a crash still leaves it, and again at the end with the counts.
        // every --set goes in each run. If there are two sensors a label gets _A or _B added
        for (const auto& [key, value] : shared.values) {
            r.meta.values[key] = value;
        }
        if (recordings.size() == 2 && shared.values.count("label")) {
            r.meta.values["label"] = shared.values.at("label") + "_" + lidarSensorName(r.cfg.sensorId);
        }
        r.meta.values["device"] = r.cfg.device;
        r.meta.values["baud"] = std::to_string(r.cfg.baud);
        r.meta.values["latency_us"] = std::to_string(r.cfg.latencyUs);
        r.meta.values["sensor"] = lidarSensorName(r.cfg.sensorId);
        if (!r.cfg.expectedSerial.empty()) {
            r.meta.values["expected_serial"] = r.cfg.expectedSerial;
        }
        r.meta.values["min_points"] = std::to_string(r.cfg.minPoints);
        r.meta.values["seconds"] = std::to_string(seconds);
        r.meta.values["start_us"] = std::to_string(startUs);
        r.meta.values["health_only"] = healthOnly ? "1" : "0";
        writeMeta(r.outDir, r.meta);
    }

    // scans from the driver threads wait in each sensor's queue for the main thread to write them.
    // one mutex guards every queue and one condition variable wakes the main thread for either sensor
    std::mutex queueMutex;
    std::condition_variable queueReady;

    // Ctrl-C asks the main loop to stop
    std::signal(SIGINT, [](int) { g_stop = true; });
    std::signal(SIGTERM, [](int) { g_stop = true; });

    // start each driver. Its callback puts every scan in that sensor's queue, and notes when the first one arrived
    for (Recording& r : recordings) {
        r.driver = std::make_unique<LidarDriver>(r.cfg);
        Recording* target = &r;
        const bool started = r.driver->start([&queueMutex, &queueReady, target](const Scan& scan) {
            {
                std::lock_guard<std::mutex> lock(queueMutex);
                if (target->firstSweepUs == 0) {
                    target->firstSweepUs = monotonicUs();
                }
                target->queue.push_back(scan);
            }
            queueReady.notify_one();
        });
        // if a driver doesn't start stop the ones already running and quit
        if (!started) {
            std::fprintf(stderr, "the driver didn't start for %s, check the options. A wrong --expected-serial stops it "
                                 "too, the driver prints the C1's serial above\n",
                         r.cfg.device.c_str());
            for (Recording& other : recordings) {
                if (other.driver) {
                    other.driver->stop();
                }
            }
            return 1;
        }
        std::fprintf(stderr, "recording sensor %s on %s for %.0f s, Ctrl-C stops early\n", lidarSensorName(r.cfg.sensorId),
                     r.cfg.device.c_str(), seconds);
    }

    const uint64_t endUs = startUs + static_cast<uint64_t>(seconds * 1e6);
    uint64_t lastPrintUs = startUs;

    // takes every queued scan out of the queues, call with queueMutex held
    const auto takeQueued = [&recordings]() {
        std::vector<std::pair<Recording*, Scan>> taken;
        for (Recording& r : recordings) {
            while (!r.queue.empty()) {
                taken.emplace_back(&r, std::move(r.queue.front()));
                r.queue.pop_front();
            }
        }
        return taken;
    };

    // writes taken scans, one sweeps.csv row per return and one health.csv row per sweep
    const auto writeScans = [](std::vector<std::pair<Recording*, Scan>>& taken) {
        for (auto& [r, scan] : taken) {
            if (r->sweepsFile) {
                for (const LidarPoint& p : scan.points) {
                    std::fprintf(r->sweepsFile, "%llu,%llu,%llu,%llu,%.4f,%.6f,%u\n",
                                 static_cast<unsigned long long>(r->sweep), static_cast<unsigned long long>(scan.tStartUs),
                                 static_cast<unsigned long long>(scan.tEndUs), static_cast<unsigned long long>(p.stampUs),
                                 p.rangeIn, p.bearingRad, unsigned(p.quality));
                }
            }

            // the driver's counters after this sweep
            writeHealth(r->healthFile, r->driver->health(), r->sweep, scan.points.size());
            ++r->sweep;
        }
    };

    // write each sweep as it arrives until the time is up or Ctrl-C
    while (!g_stop && monotonicUs() < endUs) {
        // wait up to 200 ms for a scan from either sensor, then take every queued scan out under the lock
        std::vector<std::pair<Recording*, Scan>> ready;
        {
            std::unique_lock<std::mutex> lock(queueMutex);
            auto anyQueued = [&] {
                for (const Recording& r : recordings) {
                    if (!r.queue.empty()) {
                        return true;
                    }
                }
                return false;
            };
            queueReady.wait_for(lock, std::chrono::milliseconds(200), anyQueued);
            ready = takeQueued();
        }

        // write the taken scans with the lock released
        writeScans(ready);

        // if a second has passed print one progress line per sensor
        const uint64_t now = monotonicUs();
        if (now - lastPrintUs >= 1000000) {
            for (const Recording& r : recordings) {
                const LidarHealth h = r.driver->health();
                std::fprintf(stderr, "  %4.0f s  %s  sweeps %llu  %.1f Hz  dropped %llu  errors %llu\n",
                             (now - startUs) / 1e6, lidarSensorName(r.cfg.sensorId),
                             static_cast<unsigned long long>(r.sweep), h.lastSweepHz,
                             static_cast<unsigned long long>(h.droppedSweeps), static_cast<unsigned long long>(h.readErrors));
            }
            lastPrintUs = now;
        }
    }

    // stop every driver, then write the scans still queued, so a stop keeps every sweep the drivers handed over
    for (Recording& r : recordings) {
        r.driver->stop();
    }
    std::vector<std::pair<Recording*, Scan>> left;
    {
        std::lock_guard<std::mutex> lock(queueMutex);
        left = takeQueued();
    }
    writeScans(left);

    // close each sensor's files. The exit code is 1 if a sensor wrote no sweeps
    bool allWrote = true;
    for (Recording& r : recordings) {
        if (r.sweepsFile) {
            std::fclose(r.sweepsFile);
        }
        std::fclose(r.healthFile);

        // the setup again with how the run went
        r.meta.values["end_us"] = std::to_string(monotonicUs());
        r.meta.values["sweeps_written"] = std::to_string(r.sweep);
        r.meta.values["first_sweep_us"] = std::to_string(r.firstSweepUs);
        writeMeta(r.outDir, r.meta);

        std::fprintf(stderr, "wrote %llu sweeps to %s\n", static_cast<unsigned long long>(r.sweep), r.outDir.c_str());
        allWrote = allWrote && r.sweep > 0;
    }

    // every folder on one line, and each saved as its sensor's last recording for lidar_bench with no run folders.
    // one file per sensor, so two recorders running at once (one per sensor from the UI) don't overwrite each other
    std::printf("runs:");
    std::error_code ec;
    std::filesystem::create_directories(runsDir, ec);
    for (const Recording& r : recordings) {
        std::printf(" %s", r.outDir.c_str());
        const char* letter = lidarSensorName(r.cfg.sensorId);
        if (!writeLastRun(runsDir, letter, std::filesystem::absolute(r.outDir).string())) {
            std::fprintf(stderr, "couldn't save the last recording to %s/%s\n", runsDir.c_str(), lastRunFile(letter).c_str());
        }
    }
    std::printf("\n");
    return allWrote ? 0 : 1;
}
