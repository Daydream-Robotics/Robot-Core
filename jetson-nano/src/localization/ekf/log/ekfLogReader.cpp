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
    // TODO(#192): fill m_byInterval with {t0Us, t1Us} -> dTheta for every record
    (void)records;
}

std::optional<double> ReplayHeadingSource::headingIncrement(int64_t t0Us, int64_t t1Us) const {
    // TODO(#192): if {t0Us, t1Us} is in m_byInterval return its answer, otherwise count a miss and return nothing
    (void)t0Us;
    (void)t1Us;
    return std::nullopt;
}

std::size_t ReplayHeadingSource::misses() const {
    return m_misses;
}
