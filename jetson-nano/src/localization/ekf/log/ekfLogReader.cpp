#include "localization/ekf/log/ekfLogReader.hpp"

std::optional<EkfLog> readEkfLog(const std::string& dir) {
    // TODO(#192): for each stream, open dir/ekfLogFileName(stream), check the first line equals ekfLogHeader(stream)
    // TODO(#192): parse each row back into its record (std::strtod / std::strtoll), in the same column order the logger writes
    // TODO(#192): truth.csv is optional, every other missing file or bad row returns nullopt
    (void)dir;
    return std::nullopt;
}

bool writeEkfLog(const EkfLog& log, const std::string& dir) {
    // TODO(#192): open an EkfLogger on dir, call the matching log*() for every record of every stream, close it
    (void)log;
    (void)dir;
    return false;
}

ReplayHeadingSource::ReplayHeadingSource(const std::vector<HeadingRecord>& records) {
    // store each logged interval's answer, keyed by its start and end
    for (const HeadingRecord& record : records) {
        m_byInterval[{record.t0Us, record.t1Us}] = record.dTheta;
    }
}

std::optional<double> ReplayHeadingSource::headingIncrement(int64_t t0Us, int64_t t1Us) const {
    const auto found = m_byInterval.find({t0Us, t1Us});

    // if this interval wasn't logged, count a miss and return nothing
    if (found == m_byInterval.end()) {
        ++m_misses;
        return std::nullopt;
    }
    return found->second;
}

std::size_t ReplayHeadingSource::misses() const {
    return m_misses;
}
