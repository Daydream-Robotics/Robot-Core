#include "tuning/tuningRunner.hpp"

#include <iostream>
#include <utility>

#include "tuning/tuningRoutines.hpp"

TuningRunner::TuningRunner(SerialLink& link, EkfLoop& ekf)
    : m_link(link), m_ekf(ekf) {}

std::optional<TuningId> TuningRunner::armed() const {
    // if no state has arrived from the brain nothing is armed
    const std::optional<SerialLink::Sample> sample = m_link.latestSample();
    if (!sample) {
        return std::nullopt;
    }

    // if the field is connected don't run tuning
    if ((sample->status & packets::status::FIELD) != 0) {
        return std::nullopt;
    }

    // if the id is NONE or past the last routine nothing is armed
    const uint8_t id = sample->tuningId;
    if (id == static_cast<uint8_t>(TuningId::NONE) || id >= static_cast<uint8_t>(TuningId::COUNT)) {
        return std::nullopt;
    }

    return static_cast<TuningId>(id);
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
