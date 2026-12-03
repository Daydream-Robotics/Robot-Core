#include "localization/ekf/log/ekfLog.hpp"

#include "config/constants.h"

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
    }
    return "";
}

const char* ekfLogHeader(EkfLogStream stream) {
    // column order the log calls write, covariances row by row
    // the per-group and per-wheel vectors in sample.csv are one column each, values joined with ';'
    switch (stream) {
        case EkfLogStream::SAMPLE:
            return "tNanoUs,stateSeq,positionsKnown,status,batteryMv,imeStepRad,groupFlags,wheelStepRad,wheelFlags,omegaRadS";
        case EkfLogStream::HEADING:
            return "t0Us,t1Us,valid,dTheta";
        case EkfLogStream::INPUTS:
            return "tUs,dt,dsPar,dsPerp,dsLeft,dsRight,dTheta,parValid,perpValid,imeValid,imuValid";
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
    }
    return "";
}

EkfLogger::~EkfLogger() {
    close();
}

bool EkfLogger::open(const std::string& dir) {
    // TODO(#192): if already open, return false
    // TODO(#192): create dir (std::filesystem::create_directories), open every stream file, write its header
    // TODO(#192): if a file fails to open, close the ones already open and return false
    // TODO(#192): reset m_dropped, m_bytes (then add the header sizes), set m_paused and clear m_capped
    // TODO(#192): set m_open, start m_writer on writerLoop()
    (void)dir;
    return false;
}

void EkfLogger::close() {
    // TODO(#192): clear m_open and wake m_writer, join it (it writes what's left), then close every file
}

bool EkfLogger::isOpen() const {
    return m_open;
}

uint64_t EkfLogger::dropped() const {
    return m_dropped;
}

void EkfLogger::setPaused(bool paused, int64_t tUs) {
    // TODO(#192): if paused equals m_paused, return so a steady state writes nothing
    // TODO(#192): if pausing, logEvent(tUs, PAUSE) first and then set m_paused, so the pause row isn't skipped
    // TODO(#192): if resuming, set m_paused and then logEvent(tUs, RESUME)
    (void)paused;
    (void)tUs;
}

bool EkfLogger::isPaused() const {
    return m_paused;
}

bool EkfLogger::isCapped() const {
    return m_capped;
}

std::string EkfLogger::runDirName() {
    // TODO(#192): "ekf_" + local wall time as YYYYmmdd_HHMMSS
    return "ekf_run";
}

void EkfLogger::logSample(const SerialLink::Sample& sample) {
    // TODO(#192): format with %.17g in the sample.csv column order and push()
    (void)sample;
}

void EkfLogger::logHeading(int64_t t0Us, int64_t t1Us, const std::optional<double>& dTheta) {
    // TODO(#192): valid is 1 with the value, or 0 with 0 for dTheta
    (void)t0Us;
    (void)t1Us;
    (void)dTheta;
}

void EkfLogger::logInputs(const OdomInputs& in) {
    // TODO(#192): format in the inputs.csv column order and push()
    (void)in;
}

void EkfLogger::logOdom(int64_t tUs, const OdomEkf::State& state, const OdomEkf::Cov& cov, const OdomHealth& health) {
    // TODO(#192): format in the odom.csv column order and push()
    (void)tUs;
    (void)state;
    (void)cov;
    (void)health;
}

void EkfLogger::logMain(const StampedPose& pose) {
    // TODO(#192): format in the main.csv column order and push()
    (void)pose;
}

void EkfLogger::logUpdate(const UpdateRecord& record) {
    // TODO(#192): format in the update.csv column order and push()
    (void)record;
}

void EkfLogger::logReset(const StampedPose& pose) {
    // TODO(#192): format in the reset.csv column order and push()
    (void)pose;
}

void EkfLogger::logTruth(int64_t tUs, const Pose& pose) {
    // TODO(#192): format in the truth.csv column order and push()
    (void)tUs;
    (void)pose;
}

void EkfLogger::logEvent(int64_t tUs, EkfLogEvent event) {
    // TODO(#192): format tUs,resume|pause|cap and push() to EVENT
    (void)tUs;
    (void)event;
}

void EkfLogger::push(EkfLogStream stream, std::string text) {
    // TODO(#192): if not open or capped, return so a closed or full logger costs nothing
    // TODO(#192): if paused and stream isn't EVENT, return
    // TODO(#192): if m_bytes + text.size() + 1 is over EKF_LOG_MAX_BYTES, set m_capped, queue a CAP event row
    //             (bypassing this check) with the time from the row, print one warning, and return
    // TODO(#192): under m_queueMutex, if m_queue is at EKF_LOG_QUEUE_MAX count a drop and return,
    //             otherwise add text.size() + 1 to m_bytes, append and notify
    (void)stream;
    (void)text;
}

void EkfLogger::writerLoop() {
    // TODO(#192): wait on m_queueCv for rows or EKF_LOG_FLUSH_MS, swap the queue out under the lock,
    // write each row and a newline to its file outside the lock, fflush every file, and repeat until
    // closed and the queue is empty
}

LoggingHeadingSource::LoggingHeadingSource(const HeadingSource& inner, EkfLogger* log)
    : m_inner(inner),
      m_log(log) {}

std::optional<double> LoggingHeadingSource::headingIncrement(int64_t t0Us, int64_t t1Us) const {
    const std::optional<double> dTheta = m_inner.headingIncrement(t0Us, t1Us);

    // TODO(#192): if m_log isn't nullptr, logHeading(t0Us, t1Us, dTheta)
    return dTheta;
}
