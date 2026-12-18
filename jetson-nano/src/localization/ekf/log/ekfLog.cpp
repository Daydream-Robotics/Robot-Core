#include "localization/ekf/log/ekfLog.hpp"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <string>
#include <system_error>
#include <type_traits>

#include "config/constants/ekfConstants.hpp"
#include "utils/fieldCount.hpp"

const char* ekfLogFileName(EkfLogStream stream) {
    switch (stream) {
        case EkfLogStream::SAMPLE:
            return "sample.csv";
        case EkfLogStream::HEADING:
            return "heading.csv";
        case EkfLogStream::INPUTS:
            return "inputs.csv";
        case EkfLogStream::ODOM:
            return "odom.csv";
        case EkfLogStream::MAIN:
            return "main.csv";
        case EkfLogStream::UPDATE:
            return "update.csv";
        case EkfLogStream::RESET:
            return "reset.csv";
        case EkfLogStream::TRUTH:
            return "truth.csv";
        case EkfLogStream::EVENT:
            return "event.csv";
        case EkfLogStream::COMMAND:
            return "command.csv";
    }
    return "";
}

const char* ekfLogHeader(EkfLogStream stream) {
    // column order the log calls write, covariances row by row
    // sample.csv has every Sample field in declaration order, each vector or array is one column with its values joined with ';'
    switch (stream) {
        case EkfLogStream::SAMPLE:
            return "tNanoUs,stateSeq,imeRad,wheelRad,imeStepRad,wheelStepRad,positionDeg,positionsKnown,positionEpoch,omegaRadS,"
                   "groupFlags,wheelFlags,status,lastRequestId,lastError,batteryMv,ctrlAxes,ctrlButtons,rxErrors,tuningId";
        case EkfLogStream::HEADING:
            return "t0Us,t1Us,valid,dTheta";
        case EkfLogStream::INPUTS:
            return "tUs,dt,dsPar,dsPerp,dsLeft,dsRight,dTheta,parValid,perpValid,imeLeftValid,imeRightValid,imuValid";
        case EkfLogStream::ODOM:
            return "tUs,x,y,theta,vx,vy,omega,"
                   "P00,P01,P02,P03,P04,P05,"
                   "P10,P11,P12,P13,P14,P15,"
                   "P20,P21,P22,P23,P24,P25,"
                   "P30,P31,P32,P33,P34,P35,"
                   "P40,P41,P42,P43,P44,P45,"
                   "P50,P51,P52,P53,P54,P55,"
                   "rejectedPar,rejectedPerp,rejectedIme,rejectedImu,"
                   "offeredPar,offeredPerp,offeredIme,offeredImu,slip,predictOnly";
        case EkfLogStream::MAIN:
            return "tUs,x,y,theta,P00,P01,P02,P10,P11,P12,P20,P21,P22";
        case EkfLogStream::UPDATE:
            return "cycleUs,tUs,source,x,y,theta,R00,R01,R02,R10,R11,R12,R20,R21,R22,healthFlags,accepted,nis,tooOld";
        case EkfLogStream::RESET:
            return "tUs,x,y,theta,P00,P01,P02,P10,P11,P12,P20,P21,P22";
        case EkfLogStream::TRUTH:
            return "tUs,x,y,theta";
        case EkfLogStream::EVENT:
            return "tUs,event";
        case EkfLogStream::COMMAND:
            // one value per group joined with ';', modes are packets::GroupMode, values in that mode's units (mV for VOLTAGE)
            return "tUs,cmdSeq,modes,values,aux";
    }
    return "";
}

namespace {

/**
 * @brief Writes a double with 17 significant digits, so reading it back gives the identical value.
 *
 * @param value Double to write.
 * @return std::string The text, with no padding.
 */
std::string exactString(double value) {
    char text[32];
    std::snprintf(text, sizeof(text), "%.17g", value);
    return std::string(text);
}

/**
 * @brief Writes a bool as 1 or 0.
 *
 * @param value Bool to write.
 * @return std::string "1" or "0".
 */
std::string boolString(bool value) {
    return value ? "1" : "0";
}

/**
 * @brief Writes a StampedPose as tUs,x,y,theta, then its covariance row by row.
 *
 * @param p Pose, time and covariance to write.
 * @return std::string The row, without a newline.
 */
std::string stampedPoseRow(const StampedPose& p) {
    // time and pose
    std::string row = std::to_string(p.tUs);
    row += "," + exactString(p.pose.x);
    row += "," + exactString(p.pose.y);
    row += "," + exactString(p.pose.theta);

    // covariance, row by row
    for (Eigen::Index r = 0; r < p.cov.rows(); ++r) {
        for (Eigen::Index c = 0; c < p.cov.cols(); ++c) {
            row += "," + exactString(p.cov(r, c));
        }
    }

    return row;
}

/**
 * @brief Writes a list as one column, its values joined with ';'.
 *
 * @tparam List A vector or array of numbers.
 * @param values Values to write, floats with exactString() and integers as numbers.
 * @return std::string The joined values, empty for an empty list.
 */
template<class List>
std::string joinedString(const List& values) {
    std::string text;
    bool first = true;

    for (const auto& v : values) {
        // if this isn't the first value, add a ';' before it
        if (!first) {
            text += ";";
        }
        else {
            first = false;
        }

        // floats as exact text, integers as numbers so int8_t and uint8_t aren't written as characters
        if constexpr (std::is_floating_point_v<std::decay_t<decltype(v)>>) {
            text += exactString(static_cast<double>(v));
        }
        else {
            text += std::to_string(static_cast<int>(v));
        }
    }

    return text;
}

}

EkfLogger::~EkfLogger() {
    close();
}

bool EkfLogger::open(const std::string& dir, bool startPaused) {
    // if already open, return false
    if (m_open) {
        return false;
    }

    // if the folder already exists, return false so an earlier run isn't overwritten
    std::error_code ec;
    if (std::filesystem::exists(dir, ec) || ec) {
        return false;
    }

    // make the run folder, and if it can't be made return false
    std::filesystem::create_directories(dir, ec);
    if (ec) {
        return false;
    }

    // reset the byte count, each header is added to it below
    m_bytes = 0;

    // one file per stream, each starting with its header
    for (std::size_t i = 0; i < EKF_LOG_STREAM_COUNT; ++i) {
        const EkfLogStream stream = static_cast<EkfLogStream>(i);
        m_files[i] = std::fopen((dir + "/" + ekfLogFileName(stream)).c_str(), "w");

        // if a file can't be opened, close the ones already open and return false
        if (m_files[i] == nullptr) {
            closeFiles();
            return false;
        }

        // write the header row and add its size to the byte count
        const char* header = ekfLogHeader(stream);
        std::fprintf(m_files[i], "%s\n", header);
        m_bytes += std::strlen(header) + 1;
    }

    // reset the drop count, set initial pause state and not capped
    m_dropped = 0;
    m_paused = startPaused;
    m_capped = false;

    // mark open, then start the writer thread
    m_open = true;
    m_writer = std::thread(&EkfLogger::writerLoop, this);

    return true;
}

void EkfLogger::close() {
    // mark closed under the queue lock so writerLoop() cannot miss the wakeup
    {
        std::lock_guard<std::mutex> lock(m_queueMutex);
        m_open = false;
    }
    m_queueCv.notify_all();

    // if the writer thread is running, wait for it to write what's queued and exit
    if (m_writer.joinable()) {
        m_writer.join();
    }

    // close every file
    closeFiles();
}

void EkfLogger::closeFiles() {
    // close each open file and set its slot back to nullptr
    for (std::FILE*& file : m_files) {
        if (file != nullptr) {
            std::fclose(file);
            file = nullptr;
        }
    }
}

bool EkfLogger::isOpen() const {
    return m_open;
}

uint64_t EkfLogger::dropped() const {
    return m_dropped;
}

void EkfLogger::waitForWriter() {
    std::unique_lock<std::mutex> lock(m_queueMutex);

    // wait until the writer thread has taken the queue or the logger is closed
    m_takenCv.wait(lock, [this]() { return m_queue.empty() || !m_open; });
}

void EkfLogger::setPaused(bool paused, int64_t tUs) {
    // if the state doesn't change, return
    if (paused == m_paused) {
        return;
    }

    // if pausing, write the pause row, then pause
    if (paused) {
        logEvent(tUs, EkfLogEvent::PAUSE);
        m_paused = true;
    }
    // otherwise resume, then write the resume row
    else {
        m_paused = false;
        logEvent(tUs, EkfLogEvent::RESUME);
    }
}

bool EkfLogger::isPaused() const {
    return m_paused;
}

bool EkfLogger::isCapped() const {
    return m_capped;
}

std::string EkfLogger::runDir(const std::string& root) {
    // wall-clock time, split into local date and time fields
    const std::time_t now = std::time(nullptr);
    std::tm local{};
#ifdef _WIN32
    const bool ok = localtime_s(&local, &now) == 0;
#else
    const bool ok = localtime_r(&now, &local) != nullptr;
#endif

    // ekf_ followed by the date and time, e.g. ekf_20261203_141502
    char text[32] = "ekf_00000000_000000";
    if (ok) {
        std::strftime(text, sizeof(text), "ekf_%Y%m%d_%H%M%S", &local);
    }
    const std::string base = root + "/" + text;

    // if no folder has that name, use it
    std::error_code ec;
    if (!std::filesystem::exists(base, ec)) {
        return base;
    }

    // otherwise add _1, _2, ... until a name is free
    for (int n = 1;; ++n) {
        const std::string candidate = base + "_" + std::to_string(n);
        if (!std::filesystem::exists(candidate, ec)) {
            return candidate;
        }
    }
}

// 20 fields, ctrlAxes[4] counts as 4
static_assert(utils::fieldCount<SerialLink::Sample>() == 23,
              "SerialLink::Sample changed: update logSample(), the sample.csv header in ekfLogHeader() and readEkfLog()");

void EkfLogger::logSample(const SerialLink::Sample& sample) {
    // write every Sample field to sample.csv in declaration order, starting with its time and sequence number
    std::string row = std::to_string(sample.tNanoUs);
    row += "," + std::to_string(sample.stateSeq);

    // positions since the config was applied, then the change since the previous sample, per group and per wheel
    row += "," + joinedString(sample.imeRad);
    row += "," + joinedString(sample.wheelRad);
    row += "," + joinedString(sample.imeStepRad);
    row += "," + joinedString(sample.wheelStepRad);
    // per group position on the motors' own zero (NaN where no motor read)
    row += "," + joinedString(sample.positionDeg);
    row += "," + boolString(sample.positionsKnown);
    row += "," + std::to_string(sample.positionEpoch);

    // group speeds and fault bits
    row += "," + joinedString(sample.omegaRadS);
    row += "," + joinedString(sample.groupFlags);
    row += "," + joinedString(sample.wheelFlags);

    // brain status, last request and error, battery
    row += "," + std::to_string(sample.status);
    row += "," + std::to_string(sample.lastRequestId);
    row += "," + std::to_string(sample.lastError);
    row += "," + std::to_string(sample.batteryMv);

    // controller, dropped frame count, then the tuning routine armed on the brain
    row += "," + joinedString(sample.ctrlAxes);
    row += "," + std::to_string(sample.ctrlButtons);
    row += "," + std::to_string(sample.rxErrors);
    row += "," + std::to_string(sample.tuningId);

    push(EkfLogStream::SAMPLE, std::move(row));
}

void EkfLogger::logHeading(int64_t t0Us, int64_t t1Us, const std::optional<double>& dTheta) {
    // heading change if the IMU answered, otherwise 0
    const std::string change = dTheta.has_value() ? exactString(*dTheta) : "0";

    // write t0Us,t1Us,valid,dTheta to heading.csv
    std::string row = std::to_string(t0Us) + "," + std::to_string(t1Us) + "," + boolString(dTheta.has_value()) + "," + change;
    push(EkfLogStream::HEADING, std::move(row));
}

static_assert(utils::fieldCount<OdomInputs>() == 12,
              "OdomInputs changed: update logInputs(), the inputs.csv header in ekfLogHeader() and readEkfLog()");

void EkfLogger::logInputs(const OdomInputs& in) {
    // write the inputs to inputs.csv in its column order
    std::string row = std::to_string(in.tUs);
    row += "," + exactString(in.dt);
    row += "," + exactString(in.dsPar);
    row += "," + exactString(in.dsPerp);
    row += "," + exactString(in.dsLeft);
    row += "," + exactString(in.dsRight);
    row += "," + exactString(in.dTheta);
    row += "," + boolString(in.parValid);
    row += "," + boolString(in.perpValid);
    row += "," + boolString(in.imeLeftValid);
    row += "," + boolString(in.imeRightValid);
    row += "," + boolString(in.imuValid);
    push(EkfLogStream::INPUTS, std::move(row));
}

static_assert(utils::fieldCount<OdomHealth>() == 10,
              "OdomHealth changed: update logOdom(), the odom.csv header in ekfLogHeader() and readEkfLog()");

void EkfLogger::logOdom(int64_t tUs, const OdomEkf::State& state, const OdomEkf::Cov& cov, const OdomHealth& health) {
    // write the step to odom.csv in its column order, starting with the time
    std::string row = std::to_string(tUs);

    // state: x, y, theta, v_x, v_y, omega
    for (Eigen::Index i = 0; i < state.size(); ++i) {
        row += "," + exactString(state(i));
    }

    // covariance, row by row
    for (Eigen::Index r = 0; r < cov.rows(); ++r) {
        for (Eigen::Index c = 0; c < cov.cols(); ++c) {
            row += "," + exactString(cov(r, c));
        }
    }

    // row gate counters since startup, rejected then offered
    row += "," + std::to_string(health.rejectedPar);
    row += "," + std::to_string(health.rejectedPerp);
    row += "," + std::to_string(health.rejectedIme);
    row += "," + std::to_string(health.rejectedImu);
    row += "," + std::to_string(health.offeredPar);
    row += "," + std::to_string(health.offeredPerp);
    row += "," + std::to_string(health.offeredIme);
    row += "," + std::to_string(health.offeredImu);

    // this cycle's flags
    row += "," + boolString(health.slipThisCycle);
    row += "," + boolString(health.predictOnly);

    push(EkfLogStream::ODOM, std::move(row));
}

static_assert(utils::fieldCount<StampedPose>() == 3,
              "StampedPose changed: update logMain(), logReset(), the main.csv and reset.csv headers in ekfLogHeader() and readEkfLog()");

void EkfLogger::logMain(const StampedPose& pose) {
    // write main_ekf_'s pose and covariance to main.csv
    push(EkfLogStream::MAIN, stampedPoseRow(pose));
}

static_assert(utils::fieldCount<UpdateRecord>() == 4 && utils::fieldCount<PoseMeasurement>() == 5 &&
              utils::fieldCount<UpdateResult>() == 4,
              "UpdateRecord, PoseMeasurement or UpdateResult changed: update logUpdate(), the update.csv header in ekfLogHeader() and readEkfLog()");

void EkfLogger::logUpdate(const UpdateRecord& record) {
    // write the measurement to update.csv in its column order, starting with its cycle and time
    std::string row = std::to_string(record.cycleUs);
    row += "," + std::to_string(record.measurement.tUs);

    // source as its number, 0 is ICP
    row += "," + std::to_string(static_cast<int>(record.measurement.source));

    // measured pose
    row += "," + exactString(record.measurement.pose.x);
    row += "," + exactString(record.measurement.pose.y);
    row += "," + exactString(record.measurement.pose.theta);

    // measurement covariance as submitted, row by row
    for (Eigen::Index r = 0; r < record.measurement.cov.rows(); ++r) {
        for (Eigen::Index c = 0; c < record.measurement.cov.cols(); ++c) {
            row += "," + exactString(record.measurement.cov(r, c));
        }
    }

    row += "," + std::to_string(record.measurement.healthFlags);

    // gate decision, NIS, and whether it was dropped as too old
    row += "," + boolString(record.result.accepted);
    row += "," + exactString(record.result.nis);
    row += "," + boolString(record.tooOld);

    push(EkfLogStream::UPDATE, std::move(row));
}

void EkfLogger::logReset(const StampedPose& pose) {
    // write the pose and covariance main_ekf_ was reset to to reset.csv
    push(EkfLogStream::RESET, stampedPoseRow(pose));
}

void EkfLogger::logTruth(int64_t tUs, const Pose& pose) {
    // write tUs,x,y,theta of the true pose to truth.csv
    std::string row = std::to_string(tUs);
    row += "," + exactString(pose.x);
    row += "," + exactString(pose.y);
    row += "," + exactString(pose.theta);
    push(EkfLogStream::TRUTH, std::move(row));
}

void EkfLogger::logEvent(int64_t tUs, EkfLogEvent event) {
    // event name for the row
    const char* name = "";
    switch (event) {
        case EkfLogEvent::RESUME:
            name = "resume";
            break;
        case EkfLogEvent::PAUSE:
            name = "pause";
            break;
        case EkfLogEvent::CAP:
            name = "cap";
            break;
    }

    // write tUs,name to event.csv
    std::string row = std::to_string(tUs) + "," + name;
    push(EkfLogStream::EVENT, std::move(row));
}

void EkfLogger::logCommand(const SerialLink::SentCommand& cmd) {
    // each group's mode, value and aux as their own lists
    std::vector<uint8_t> modes;
    std::vector<float> values;
    std::vector<int16_t> aux;
    for (const packets::GroupCmd& g : cmd.groups) {
        modes.push_back(g.mode);
        values.push_back(g.value);
        aux.push_back(g.aux);
    }

    // write tUs,cmdSeq,modes,values,aux to command.csv
    std::string row = std::to_string(cmd.tUs);
    row += "," + std::to_string(cmd.cmdSeq);
    row += "," + joinedString(modes);
    row += "," + joinedString(values);
    row += "," + joinedString(aux);
    push(EkfLogStream::COMMAND, std::move(row));
}

void EkfLogger::push(EkfLogStream stream, std::string text) {
    // if closed or capped, or paused and this isn't an event or reset row, skip the row
    if (!m_open || m_capped || (m_paused && stream != EkfLogStream::EVENT && stream != EkfLogStream::RESET)) {
        return;
    }

    {
        std::lock_guard<std::mutex> lock(m_queueMutex);
        if (!m_open || m_capped) {
            return;
        }

        // if this row would go past EKF_LOG_MAX_BYTES, queue a cap event at the row's time, warn, and stop logging
        if (m_bytes + text.size() + 1 > EKF_LOG_MAX_BYTES) {
            m_capped = true;
            std::string capRow = text.substr(0, text.find(',')) + ",cap";
            m_queue.push_back(Row{EkfLogStream::EVENT, std::move(capRow)});
            std::fprintf(stderr, "[EkfLogger] log reached %llu bytes, logging stopped\n",
                         static_cast<unsigned long long>(EKF_LOG_MAX_BYTES));
            m_queueCv.notify_one();
            return;
        }

        // if the queue is full, count a dropped row
        if (m_queue.size() >= EKF_LOG_QUEUE_MAX) {
            ++m_dropped;
            return;
        }

        // queue the row and add its size to the byte count
        m_bytes += text.size() + 1;
        m_queue.push_back(Row{stream, std::move(text)});
    }

    // wake the writer thread
    m_queueCv.notify_one();
}

void EkfLogger::writerLoop() {
    while (true) {
        // wait until a row is queued, the logger is closed, or EKF_LOG_FLUSH_MS passes
        std::unique_lock<std::mutex> lock(m_queueMutex);
        m_queueCv.wait_for(lock, std::chrono::milliseconds(EKF_LOG_FLUSH_MS), [this]() { return !m_queue.empty() || !m_open; });

        // move every queued row into batch and read m_open, then release the lock
        std::deque<Row> batch;
        batch.swap(m_queue);
        const bool open = m_open;
        lock.unlock();

        // wake anything waiting for the queue to be taken
        m_takenCv.notify_all();

        // write each row and a newline to its stream's file
        for (const Row& row : batch) {
            std::FILE* file = m_files[static_cast<std::size_t>(row.stream)];
            std::fputs(row.text.c_str(), file);
            std::fputc('\n', file);
        }

        // flush every open file
        for (std::FILE* file : m_files) {
            if (file != nullptr) {
                std::fflush(file);
            }
        }

        // if closed and nothing was left to write, exit the thread
        if (!open && batch.empty()) {
            return;
        }
    }
}

LoggingHeadingSource::LoggingHeadingSource(const HeadingSource& inner, EkfLogger* log)
    : m_inner(inner),
      m_log(log) {}

std::optional<double> LoggingHeadingSource::headingIncrement(int64_t t0Us, int64_t t1Us) const {
    const std::optional<double> dTheta = m_inner.headingIncrement(t0Us, t1Us);

    if (m_log != nullptr) {
        m_log->logHeading(t0Us, t1Us, dTheta);
        return dTheta;
    }
    return dTheta;
}

std::optional<double> LoggingHeadingSource::headingIncrement(int64_t t0Us, int64_t t1Us, Chain& chain) const {
    const std::optional<double> dTheta = m_inner.headingIncrement(t0Us, t1Us, chain);

    if (m_log != nullptr) {
        m_log->logHeading(t0Us, t1Us, dTheta);
    }
    return dTheta;
}
