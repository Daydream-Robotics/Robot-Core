#include "tuning/tuningRunner.hpp"

#include <iostream>
#include <utility>

#include "tuning/tuningRoutines.hpp"

TuningRunner::TuningRunner(SerialLink& link, EkfLoop& ekf)
    : m_link(link), m_ekf(ekf) {}

std::optional<TuningId> TuningRunner::armed() const {
    // TODO(#193): 1. if there's no latestSample() return nothing
    // TODO(#193): 2. if its status has packets::status::FIELD return nothing, tuning doesn't run on field control
    // TODO(#193): 3. if its tuningId is 0 (NONE) or not below TuningId::COUNT return nothing
    // TODO(#193): 4. return it cast to TuningId
    return std::nullopt;
}

bool TuningRunner::run(TuningId id, std::function<bool()> over) {
    // TODO(#193): 1. find the TUNING_ROUTINES entry whose id matches, if there's none print it and return false
    // TODO(#193): 2. print "Tuning: <name> started, tunes <tunes>" with tuningName()
    // TODO(#193): 3. build a TuningContext{m_link, m_ekf, std::move(over)} and call the routine through its run pointer
    // TODO(#193): 4. stop every drive group, a routine that stopped early can leave a voltage set
    // TODO(#193): 5. print whether it finished and return that
    (void)id;
    (void)over;
    (void)m_ekf;
    return false;
}
