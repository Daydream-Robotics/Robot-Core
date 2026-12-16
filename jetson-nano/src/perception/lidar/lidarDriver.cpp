#include "perception/lidar/lidarDriver.hpp"
#include <algorithm>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <utility>

#include "config/constants/lidarConstants.hpp"
#include "utils/mathHelpers.hpp"

#ifdef __jetson_nano__
#include <fcntl.h>
#include <linux/serial.h>
#include <pthread.h>
#include <sched.h>
#include <sys/ioctl.h>
#include <unistd.h>
#endif

constexpr double PI = 3.14159265358979323846;

namespace {
constexpr double INCHES_PER_MM = 1.0 / 25.4;

uint64_t nowUs() {
    #ifdef _WIN32
    // std::chrono::steady_clock uses a monotonic clock on Windows (normally QPC).
    // Its epoch is local to this process/platform; do not compare with a Jetson
    // timestamp until both systems are explicitly synchronized.
    return static_cast<uint64_t>(std::chrono::duration_cast<
        std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());
    #else
    // Same clock as the Jetson's other CLOCK_MONOTONIC timestamps (issue #139).
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000ULL +
           static_cast<uint64_t>(ts.tv_nsec) / 1000ULL;
    #endif
}

void sleepInterruptibly(const std::atomic<bool>& running, uint64_t us) {
    for (uint64_t slept = 0; running && slept < us; slept += 10000) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}

// Normalize into (-pi, pi]. 2pi and 0 correspond to the same direction.
double signedBearing(double angleCw) {
    return utils::wrapAngle(angleCw);
}

} // namespace

LidarDriver::LidarDriver(LidarConfig cfg) : m_cfg(std::move(cfg)) {
    m_health.configuredLatencyUs = m_cfg.latencyUs;
    m_building.reserve(1024);
}

LidarDriver::~LidarDriver() { stop(); }

bool LidarDriver::start(ScanCallback onScan) {
    if (!onScan || m_cfg.device.empty() || m_cfg.baud <= 0 ||
        m_cfg.timeoutUs < 250000 || m_cfg.minPoints == 0 ||
        m_cfg.startupGraceUs < m_cfg.timeoutUs || m_cfg.retryBackoffUs == 0 ||
        m_cfg.readThreadPriority < 0 || m_cfg.readThreadPriority > 99) {
        return false;
    }
    if (!m_cfg.expectedSerial.empty() &&
        (m_cfg.expectedSerial.size() != 32 ||
         m_cfg.expectedSerial.find_first_not_of("0123456789abcdefABCDEF") != std::string::npos)) {
        return false;
    }
#ifdef __linux__
    if (m_cfg.expectedSerial.empty() && (m_cfg.device.rfind("/dev/ttyUSB", 0) == 0 ||
                                         m_cfg.device.rfind("/dev/ttyACM", 0) == 0)) {
        std::fprintf(stderr, "[LiDAR %s] use /dev/serial/by-path/ or specify expectedSerial\n",
                     lidarSensorName(m_cfg.sensorId));
        return false;
    }
#endif
    if (m_running.exchange(true)) {
        return false;
    }

    m_onScan = std::move(onScan);
    try {
        m_thread = std::thread(&LidarDriver::run, this);
    }
    catch (...) {
        m_running = false;
        return false;
    }

    return true;
}

void LidarDriver::stop() {
    m_running = false;
    if (m_thread.joinable()) {
        m_thread.join();
    }
    // The worker alone owns the SDK objects. Join must precede cleanup.
}

LidarHealth LidarDriver::health() const {
    std::lock_guard<std::mutex> lock(m_healthMutex);
    return m_health;
}

void LidarDriver::resetSweepState() {
    m_building.clear();
    m_buildingOverflow = false;
    m_tStartUs = 0;
    m_sampleIndex = 0;
    m_syncObs.clear();
    m_syncOutlier = 0;
    m_lastPeriodUs = 0;
    m_startIndex = 0;
}

bool LidarDriver::connectAndStart() {
    resetSweepState();

    std::string device = m_cfg.device;
    #ifdef _WIN32
    // Windows ports above COM9 need the Win32 extended device prefix.
    // Accept familiar CLion command-line args like COM15 as well as \.\COM15.
    if ((device.rfind("COM", 0) == 0 || device.rfind("com", 0) == 0) &&
        device.rfind("\\\\.\\", 0) != 0) {
        device = "\\\\.\\" + device;
    }
    #endif

    auto channelResult = sl::createSerialPortChannel(device, m_cfg.baud);
    if (!channelResult || !*channelResult) {
        std::fprintf(stderr, "[LiDAR %s] createSerialPortChannel failed: %s (%d baud)\n",
                     lidarSensorName(m_cfg.sensorId), device.c_str(), m_cfg.baud);
        return false;
    }
    m_channel = *channelResult;

    auto driverResult = sl::createLidarDriver();
    if (!driverResult || !*driverResult) {
        std::fprintf(stderr, "[LiDAR %s] createLidarDriver failed\n", lidarSensorName(m_cfg.sensorId));
        shutdownConnection(false);
        return false;
    }
    m_drv = *driverResult;
    // Failed connection attempts also poll counters during teardown.
    m_lastChecksumErrors = 0;
    m_lastStandardErrors = 0;
    auto cancelled = [this] {
        if (m_running) return false;
        shutdownConnection(false);
        return true;
    };
    if (cancelled()) return false;

    const sl_result connectionResult = m_drv->connect(m_channel);
    if (SL_IS_FAIL(connectionResult)) {
        std::fprintf(stderr, "[LiDAR %s] connect failed: 0x%08x\n",
                     lidarSensorName(m_cfg.sensorId), unsigned(connectionResult));
        shutdownConnection(false);
        return false;
    }

    if (cancelled()) return false;
    sl_lidar_response_device_info_t info{};
    const sl_result infoResult = m_drv->getDeviceInfo(info, 300);
    if (SL_IS_FAIL(infoResult)) {
        std::fprintf(stderr, "[LiDAR %s] getDeviceInfo failed: 0x%08x\n",
                     lidarSensorName(m_cfg.sensorId), unsigned(infoResult));
        shutdownConnection(false);
        return false;
    }
    char serial[33]{};
    for (size_t i = 0; i < sizeof(info.serialnum); ++i) {
        std::snprintf(serial + 2 * i, 3, "%02X", unsigned(info.serialnum[i]));
    }
    std::fprintf(stderr, "[LiDAR %s] %s C1 serial=%s\n", lidarSensorName(m_cfg.sensorId), device.c_str(), serial);
    if (!m_cfg.expectedSerial.empty() &&
        !std::equal(m_cfg.expectedSerial.begin(), m_cfg.expectedSerial.end(), serial,
                    [](unsigned char a, char b) { return std::toupper(a) == b; })) {
        std::fprintf(stderr, "[LiDAR %s] unexpected sensor serial, refusing scan\n", lidarSensorName(m_cfg.sensorId));
        shutdownConnection(false);
        return false;
    }

    if (cancelled()) return false;
    sl_lidar_response_device_health_t devHealth{};
    const sl_result healthResult = m_drv->getHealth(devHealth, 300);
    if (SL_IS_FAIL(healthResult) || devHealth.status == SL_LIDAR_STATUS_ERROR) {
        std::fprintf(stderr, "[LiDAR %s] getHealth failed: result=0x%08x status=%u\n",
                     lidarSensorName(m_cfg.sensorId), unsigned(healthResult), unsigned(devHealth.status));
        const bool fault = SL_IS_OK(healthResult) && devHealth.status == SL_LIDAR_STATUS_ERROR;
        shutdownConnection(fault && m_running);
        if (fault) sleepInterruptibly(m_running, 1000000); // allow reboot before retry
        return false;
    }

    if (cancelled()) return false;
    m_motorRequested = true;
    const sl_result motorResult = m_drv->setMotorSpeed();
    if (SL_IS_FAIL(motorResult)) {
        std::fprintf(stderr, "[LiDAR %s] setMotorSpeed failed: 0x%08x\n",
                     lidarSensorName(m_cfg.sensorId), unsigned(motorResult));
        shutdownConnection(false);
        return false;
    }

    if (cancelled()) return false;
    sl::LidarScanMode scanMode{};
    const sl_result scanResult = m_drv->startScan(false, true, 0, &scanMode);
    if (SL_IS_FAIL(scanResult) || !std::isfinite(scanMode.us_per_sample) || scanMode.us_per_sample <= 0.0f) {
        std::fprintf(stderr, "[LiDAR %s] startScan failed: result=0x%08x us_per_sample=%.1f\n",
                     lidarSensorName(m_cfg.sensorId), unsigned(scanResult), double(scanMode.us_per_sample));
        shutdownConnection(false);
        return false;
    }

    m_usPerSample = scanMode.us_per_sample;
    m_lastDataRxUs = m_lastSyncRxUs = nowUs();
    m_connected = true;
    openUartCounters();

    std::fprintf(stderr, "[LiDAR %s] scan started: port=%s baud=%d mode=%s ans_type=0x%02x us_per_sample=%.1f "
                         "(allowing %.1f s for first samples)\n",
                 lidarSensorName(m_cfg.sensorId), device.c_str(), m_cfg.baud, scanMode.scan_mode, unsigned(scanMode.ans_type),
                 double(m_usPerSample), double(m_cfg.startupGraceUs) / 1000000.0);

    return true;
}

void LidarDriver::shutdownConnection(bool reset)
{
    pollUartCounters();
    pollDecoderErrors();
    closeUartCounters();
    m_connected = false;

    if (m_channel && m_drv && m_drv->isConnected()) {
        m_channel->clearReadCache(); // flush buffered incoming bytes
    }

    if (m_drv) {
        // These calls can fail on a physically disconnected sensor; still clean up.
        if (m_drv->isConnected()) {
            // Identity checks may have rejected a different sensor.
            if (m_motorRequested) {
                const auto scanStop = m_drv->stop(300);
                const auto motorStop = m_drv->setMotorSpeed(0);

                std::fprintf(stderr,
                    "[LiDAR %s] shutdown: scanStop=0x%08x motorStop=0x%08x\n",
                    lidarSensorName(m_cfg.sensorId),
                    unsigned(scanStop),
                    unsigned(motorStop));
            }

            if (reset) {
                m_drv->reset(300);
            }

            m_drv->disconnect();
        }
        delete m_drv;
        m_drv = nullptr;
    }

    m_motorRequested = false;
    delete m_channel;
    m_channel = nullptr;
    resetSweepState();
}

void LidarDriver::recover(bool wasStreaming) {
    shutdownConnection(true);
    if (m_running && wasStreaming) {
        std::lock_guard<std::mutex> lock(m_healthMutex);
        ++m_health.restarts;
    }
}

void LidarDriver::run() {
    // Set policy before connect so SDK I/O threads consistently inherit it.
    #ifdef __jetson_nano__
    if (m_cfg.readThreadPriority > 0) {
        // Same mechanism as SerialLink::makeRealtime (reader=80, writer=81).
        // Lack of CAP_SYS_NICE is nonfatal; continue under normal scheduling.
        sched_param param{};
        param.sched_priority = m_cfg.readThreadPriority;
        const int error = pthread_setschedparam(
            pthread_self(), SCHED_FIFO, &param);
        if (error != 0) {
            std::fprintf(stderr,
                "[LiDAR %s] SCHED_FIFO priority %d unavailable (error=%d); using normal priority\n",
                lidarSensorName(m_cfg.sensorId), m_cfg.readThreadPriority, error);
        }
    }
    #endif
    sl_u64 stamps[2048];
    sl_lidar_response_measurement_node_hq_t nodes[2048];
    uint64_t startedUs = 0;
    bool reportedData = false;
    bool reportedSync = false;

    while (m_running) {
        if (!m_drv) {
            if (!connectAndStart()) {
                // Failed initial/retry connects are not stream recoveries.
                sleepInterruptibly(m_running, m_cfg.retryBackoffUs);
                continue;
            }
            startedUs = nowUs();
            reportedData = false;
            reportedSync = false;
        }

        size_t count = sizeof(nodes) / sizeof(nodes[0]);
        const sl_result result = m_drv->getTimedSamples(nodes, stamps, count, 5);
        const uint64_t rxUs = nowUs(); // never use time of full-sweep grab

        // Poll health occasionally rather than performing an ioctl per node.
        if (rxUs - m_lastUartPollUs >= 1000000ULL) {
            pollUartCounters();
            pollDecoderErrors();
            m_lastUartPollUs = rxUs;
        }

        if (SL_IS_OK(result) && count > 0) {
            if (!reportedData) {
                std::fprintf(stderr, "[LiDAR %s] first SDK batch: %zu nodes, %llu ms after scan start\n",
                             lidarSensorName(m_cfg.sensorId), count,
                             static_cast<unsigned long long>((rxUs - startedUs) / 1000));
                reportedData = true;
            }
            m_lastDataRxUs = rxUs;
            onSamples(nodes, stamps, count, rxUs);
            if (m_tStartUs && !reportedSync) {
                std::fprintf(stderr, "[LiDAR %s] first revolution sync observed\n",
                             lidarSensorName(m_cfg.sensorId));
                reportedSync = true;
            }
        }
        else if (result != SL_RESULT_OPERATION_TIMEOUT && SL_IS_FAIL(result)) {
            std::fprintf(stderr, "[LiDAR %s] interval SDK read failed: 0x%08x\n",
                         lidarSensorName(m_cfg.sensorId), unsigned(result));
            {
                std::lock_guard<std::mutex> lock(m_healthMutex);
                ++m_health.readErrors;
            }
            recover(reportedData && reportedSync);
            sleepInterruptibly(m_running, m_cfg.retryBackoffUs);
            continue;
        }

        // A working C1 may take longer than 500 ms to spin up. Wait for a
        // bounded startup grace period before judging the stream's health.
        if (rxUs - startedUs < m_cfg.startupGraceUs) {
            continue;
        }

        const bool noData = rxUs - m_lastDataRxUs > m_cfg.timeoutUs;
        const bool noSync = !m_tStartUs || rxUs - m_lastSyncRxUs > m_cfg.timeoutUs;
        if (noData || noSync) {
            std::fprintf(stderr,
                         "[LiDAR %s] stream timeout: noData=%d noSync=%d "
                         "msSinceData=%llu msSinceSync=%llu -> reconnecting\n",
                         lidarSensorName(m_cfg.sensorId), int(noData), int(noSync),
                         static_cast<unsigned long long>((rxUs - m_lastDataRxUs) / 1000),
                         static_cast<unsigned long long>((rxUs - m_lastSyncRxUs) / 1000));
            {
                std::lock_guard<std::mutex> lock(m_healthMutex);
                ++m_health.syncLoss;
                if (m_tStartUs) {
                    ++m_health.droppedSweeps;
                }
            }
            recover(reportedData && reportedSync);
            sleepInterruptibly(m_running, m_cfg.retryBackoffUs);
        }
    }

    shutdownConnection(false);
}

void LidarDriver::onSamples(const sl_lidar_response_measurement_node_hq_t* nodes,
                            const sl_u64* stamps, size_t count, uint64_t rxUs) {
    for (size_t i = 0; i < count; ++i) {
        const uint64_t index = m_sampleIndex++;
        const auto& n = nodes[i];
        const double angleCw = static_cast<double>(n.angle_z_q14) *
                               (90.0 / 16384.0) * (PI / 180.0);

        if (n.flag & SL_LIDAR_RESP_HQ_FLAG_SYNCBIT) {
            const uint64_t syncUs = fitSyncTime(index, stamps[i]);
            // The sync sample ends the previous revolution and begins the next.
            m_lastSyncRxUs = rxUs;
            if (m_tStartUs) {
                finishSweep(syncUs, index);
            }
            m_tStartUs = syncUs;
            m_startIndex = index;
            m_building.clear();
            m_buildingOverflow = false;
        }

        // discard partial first revolution
        if (!m_tStartUs) {
            continue;
        }
        if (n.dist_mm_q2 == 0 || n.quality == 0) {
            continue;
        }
        if (m_building.size() >= LIDAR_MAX_SCAN_SAMPLES) {
            m_buildingOverflow = true;
            continue;
        }

        m_building.push_back({angleCw,
            static_cast<double>(n.dist_mm_q2) * 0.25 * INCHES_PER_MM, n.quality, index});
    }
}

// Decode timestamps include USB batching jitter. Predict each boundary from
// earlier syncs before admitting it to the lower envelope.
uint64_t LidarDriver::fitSyncTime(uint64_t index, uint64_t rawUs) {
    const auto corrected = [this](uint64_t t) {
        return t > m_cfg.latencyUs ? t - m_cfg.latencyUs : 0;
    };
    if (m_syncObs.empty()) {
        m_syncObs.push_back({index, rawUs});
        return corrected(rawUs);
    }
    const SyncObservation& first = m_syncObs.front();
    auto dIndex = [&](const SyncObservation& o) { return static_cast<double>(o.index - first.index); };
    auto dTime = [&](const SyncObservation& o) {
        return double(o.rawUs) - double(first.rawUs);
    };

    // Least-squares slope in us per sample, or the scan mode's value with too few syncs.
    double slope = m_usPerSample;
    if (m_syncObs.size() >= 3) {
        double meanX = 0.0, meanY = 0.0;
        for (const auto& o : m_syncObs) {
            meanX += dIndex(o);
            meanY += dTime(o);
        }
        meanX /= m_syncObs.size();
        meanY /= m_syncObs.size();

        double sxx = 0.0, sxy = 0.0;
        for (const auto& o : m_syncObs) {
            sxx += (dIndex(o) - meanX) * (dIndex(o) - meanX);
            sxy += (dIndex(o) - meanX) * (dTime(o) - meanY);
        }
        const double fitted = sxx > 0.0 ? sxy / sxx : slope;
        if (std::abs(fitted - m_usPerSample) <= LIDAR_SYNC_MAX_SLOPE_ERROR * m_usPerSample) {
            slope = fitted;
        }
    }

    // Lower envelope: the earliest-looking sync had the least read delay.
    double minResidual = 0.0;
    for (const auto& o : m_syncObs) {
        minResidual = std::min(minResidual, dTime(o) - slope * dIndex(o));
    }
    const double predicted = double(first.rawUs) + minResidual + slope * double(index - first.index);
    const double residual = double(rawUs) - predicted;
    if (std::abs(residual) > LIDAR_SYNC_RESYNC_US) {
        const int direction = residual < 0 ? -1 : 1;
        if (m_syncOutlier != direction) {
            m_syncOutlier = direction;
            return corrected(std::llround(predicted));
        }
        // Two shifts in the same direction suggest lost or extra nodes.
        m_syncObs.clear();
    }
    m_syncOutlier = 0;
    m_syncObs.push_back({index, rawUs});
    if (m_syncObs.size() > LIDAR_SYNC_FIT_WINDOW) m_syncObs.pop_front();
    return corrected(m_syncObs.size() == 1 ? rawUs : std::min<uint64_t>(rawUs, std::llround(predicted)));
}

void LidarDriver::finishSweep(uint64_t tEndUs, uint64_t endIndex) {
    if (tEndUs <= m_tStartUs || endIndex <= m_startIndex) {
        std::lock_guard<std::mutex> lock(m_healthMutex);
        ++m_health.syncLoss;
        ++m_health.droppedSweeps;
        return;
    }

    const uint64_t periodUs = tEndUs - m_tStartUs;
    const double hz = 1000000.0 / static_cast<double>(periodUs);
    {
        std::lock_guard<std::mutex> lock(m_healthMutex);
        m_health.lastSweepJitterUs = m_lastPeriodUs ?
            (periodUs > m_lastPeriodUs ? periodUs - m_lastPeriodUs : m_lastPeriodUs - periodUs) : 0;
        m_health.lastSweepPeriodUs = periodUs;
        m_health.lastSweepHz = hz;
    }
    m_lastPeriodUs = periodUs;

    if (hz < 8.0 || hz > 12.0 || m_buildingOverflow ||
        m_building.size() < m_cfg.minPoints) {
        std::lock_guard<std::mutex> lock(m_healthMutex);
        ++m_health.droppedSweeps;
        return;
    }

    Scan scan;
    scan.sensorId = m_cfg.sensorId;
    scan.tStartUs = m_tStartUs;
    scan.tEndUs = tEndUs;
    scan.points.reserve(m_building.size());

    // Count all acquired samples, including filtered returns. Angle jitter
    // across zero cannot move an early point to the end of the revolution.
    const uint64_t samples = endIndex - m_startIndex;
    for (const auto& n : m_building) {
        const uint64_t stamp = scan.tStartUs + (n.index - m_startIndex) * periodUs / samples;
        scan.points.push_back({n.rangeIn, signedBearing(n.angleCwRad), stamp, n.quality});
    }

    {
        std::lock_guard<std::mutex> lock(m_healthMutex);
        ++m_health.sweeps;
    }

    // Callback runs on this sensor's thread. Keep it fast, e.g. push a queue.
    // Do not lock the other sensor or perform expensive processing here.
    try {
        m_onScan(scan);
    }
    catch (...) {
        std::lock_guard<std::mutex> lock(m_healthMutex);
        ++m_health.callbackErrors;
    }
}

// The SDK owns its serial fd. This optional second fd is used for diagnostics
// only. Some USB serial adapters / drivers do not implement TIOCGICOUNT.
void LidarDriver::openUartCounters() {
    #ifdef __jetson_nano__
    closeUartCounters();
    m_uartCountersFd = ::open(m_cfg.device.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    if (m_uartCountersFd >= 0) {
        struct serial_icounter_struct counters{};
        if (::ioctl(m_uartCountersFd, TIOCGICOUNT, &counters) == 0) {
            m_lastFrame = static_cast<uint32_t>(counters.frame);
            m_lastParity = static_cast<uint32_t>(counters.parity);
            m_lastOverrun = static_cast<uint32_t>(counters.overrun);
            m_lastBufferOverrun = static_cast<uint32_t>(counters.buf_overrun);
            m_lastUartPollUs = nowUs();
            std::lock_guard<std::mutex> lock(m_healthMutex);
            m_health.uartCountersAvailable = true;
            return;
        }
        ::close(m_uartCountersFd);
        m_uartCountersFd = -1;
    }

    if (!m_reportedUartCountersUnavailable) {
        std::fprintf(stderr,
            "[LiDAR %s] UART TIOCGICOUNT counters unavailable for %s; "
            "framing/parity/overrun counts cannot be measured\n",
            lidarSensorName(m_cfg.sensorId), m_cfg.device.c_str());
        m_reportedUartCountersUnavailable = true;
    }
    #endif

    std::lock_guard<std::mutex> lock(m_healthMutex);
    m_health.uartCountersAvailable = false;
}

void LidarDriver::pollUartCounters() {
    #ifdef __jetson_nano__
    if (m_uartCountersFd < 0) {
        return;
    }

    struct serial_icounter_struct counters{};
    if (::ioctl(m_uartCountersFd, TIOCGICOUNT, &counters) != 0) {
        closeUartCounters();
        std::lock_guard<std::mutex> lock(m_healthMutex);
        m_health.uartCountersAvailable = false;
        return;
    }

    const auto frame = static_cast<uint32_t>(counters.frame);
    const auto parity = static_cast<uint32_t>(counters.parity);
    const auto overrun = static_cast<uint32_t>(counters.overrun);
    const auto bufferOverrun = static_cast<uint32_t>(counters.buf_overrun);

    // Unsigned subtraction also handles ordinary 32-bit counter wraparound.
    const uint32_t newFrames = frame - m_lastFrame;
    const uint32_t newParity = parity - m_lastParity;
    const uint32_t newOverruns = overrun - m_lastOverrun;
    const uint32_t newBufferOverruns = bufferOverrun - m_lastBufferOverrun;
    m_lastFrame = frame;
    m_lastParity = parity;
    m_lastOverrun = overrun;
    m_lastBufferOverrun = bufferOverrun;

    std::lock_guard<std::mutex> lock(m_healthMutex);
    m_health.framingErrors += newFrames;
    m_health.parityErrors += newParity;
    m_health.overrunErrors += newOverruns;
    m_health.bufferOverrunErrors += newBufferOverruns;
    m_health.readErrors += static_cast<uint64_t>(newFrames) + newParity +
                           newOverruns + newBufferOverruns;
    #endif
}

// Adds packets the SDK dropped for a bad checksum and invalid Standard mode nodes to health.
// Needs the counters added by the SDK patch.
void LidarDriver::pollDecoderErrors() {
    if (!m_drv) {
        return;
    }

    const uint64_t total = m_drv->getChecksumErrorCount();
    const uint64_t standard = m_drv->getStandardErrorCount();
    const uint64_t added = total - m_lastChecksumErrors;
    const uint64_t invalid = standard - m_lastStandardErrors;
    m_lastChecksumErrors = total;
    m_lastStandardErrors = standard;
    if (!added && !invalid) return;
    std::lock_guard<std::mutex> lock(m_healthMutex);
    m_health.checksumErrors += added;
    m_health.standardErrors += invalid;
    m_health.readErrors += added + invalid;
}

void LidarDriver::closeUartCounters() {
    #ifdef __jetson_nano__
    if (m_uartCountersFd >= 0) {
        ::close(m_uartCountersFd);
        m_uartCountersFd = -1;
    }
    #endif
    // Retain the last stream's availability for the final test report.
    // openUartCounters() will update it on the next connection.
}
