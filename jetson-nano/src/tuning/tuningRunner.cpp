#include "tuning/tuningRunner.hpp"

#include <iostream>
#include <utility>

#include "config/constants.h"
#include "tuning/tuningRoutines.hpp"
#include "utils/helpers.hpp"

TuningRunner::TuningRunner(SerialLink& link, EkfLoop& ekf, const HeadingSource& imu)
    : m_link(link), m_ekf(ekf), m_imu(imu) {}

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
    const char* name = tuningName(static_cast<uint8_t>(id));

    // find the entry for this id
    const TuningRoutine* entry = nullptr;
    for (std::size_t i = 0; i < TUNING_ROUTINE_COUNT; ++i) {
        if (TUNING_ROUTINES[i].id == id) {
            entry = &TUNING_ROUTINES[i];
            break;
        }
    }

    // if there's no entry don't run anything
    if (entry == nullptr) {
        std::cout << "Tuning: no routine for " << name << std::endl;
        return false;
    }

    std::cout << "Tuning: " << name << " started, tunes " << entry->tunes << std::endl;

    // true if the brain link is down or over() is true, prints the link drop once
    bool linkDropped = false;
    const auto routineOver = [this, &linkDropped, name, over = std::move(over)]() {
        if (!m_link.linkUp()) {
            if (!linkDropped) {
                std::cout << "Tuning: " << name << " stopped because the brain link dropped" << std::endl;
                linkDropped = true;
            }
            return true;
        }
        return over();
    };

    // run it, then stop the drive in case it stopped early with a voltage set
    TuningContext ctx{m_link, m_ekf, m_imu, routineOver};
    const bool finished = entry->run(ctx);
    stopDrive(ctx);

    std::cout << "Tuning: " << name << (finished ? " done" : " stopped early") << std::endl;

    // if it finished and ekf_calib fits it with only the log say how, tracking_repeat prints its own with the distance
    if (finished && id != TuningId::TRACKING_REPEAT && id != TuningId::FWD_REV_STOP_GO) {
        std::cout << "Tuning: stop MPCController (Ctrl+C) and run: tune fit " << name << std::endl;
    }

    // brake until the brain is disabled or the link drops
    std::cout << "Tuning: braking until the robot is disabled" << std::endl;
    Ticker ticker(MPC_SAMPLE_PERIOD);
    while (!routineOver()) {
        brakeDrive(ctx);
        ticker.wait();
    }
    return finished;
}
