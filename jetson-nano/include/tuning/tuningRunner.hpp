#pragma once

#include <functional>
#include <optional>

#include "localization/ekf/ekfLoop.hpp"
#include "localization/imu/headingSource.hpp"
#include "protocol/serial.hpp"
#include "tuning/tuningIds.hpp"

/**
 * @class TuningRunner
 * @brief Runs the tuning routine armed on the brain's screen in place of the paths.
 *
 * The brain sends the armed TuningId in every state. When an auton starts with one armed, Autonomous
 * runs it from TUNING_ROUTINES instead of the paths. The brain clears it when the auton ends.
 */
class TuningRunner {
public:
    /**
     * @param link Brain link, read for the armed id and used for the drive.
     * @param ekf Both EKFs, handed to the routines.
     * @param imu BNO085 heading increments, handed to the routines.
     */
    TuningRunner(SerialLink& link, EkfLoop& ekf, const HeadingSource& imu);

    /**
     * @brief The routine armed on the brain, from the newest sample.
     *
     * @return std::optional<TuningId> The armed id, nothing if there's no sample, it's NONE or it's past the last id.
     */
    std::optional<TuningId> armed() const;

    /**
     * @brief Runs a routine from TUNING_ROUTINES and stops the drive after it.
     *
     * The routine also stops if the brain link drops.
     *
     * @param id Routine to run.
     * @param over Returns true once the autonomous period is over or shutdown was requested.
     * @return bool false if id has no routine or the routine stopped early.
     */
    bool run(TuningId id, std::function<bool()> over);

private:
    SerialLink& m_link; ///< armed id and drive
    EkfLoop& m_ekf; ///< handed to the routines
    const HeadingSource& m_imu; ///< handed to the routines
};
