#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "localization/ekf/fullEkf.hpp"
#include "localization/ekf/log/ekfLog.hpp"
#include "localization/ekf/odomEkf.hpp"
#include "localization/ekf/odomInputs.hpp"
#include "localization/imu/headingSource.hpp"
#include "localization/pose.hpp"
#include "protocol/serial.hpp"

/**
 * @brief One row of heading.csv.
 */
struct HeadingRecord {
    int64_t t0Us = 0; ///< start of the interval (us)
    int64_t t1Us = 0; ///< end of the interval (us)
    std::optional<double> dTheta; ///< heading change CW+ (rad), nothing if the IMU had none
};

/**
 * @brief One row of odom.csv.
 */
struct OdomRecord {
    int64_t tUs = 0; ///< time of the step (us)
    OdomEkf::State state = OdomEkf::State::Zero(); ///< (x, y, theta, v_x, v_y, omega)
    OdomEkf::Cov cov = OdomEkf::Cov::Zero(); ///< 6x6 covariance
    OdomHealth health; ///< row gate counters and flags
};

/**
 * @brief One row of truth.csv, simulated runs only.
 */
struct TruthRecord {
    int64_t tUs = 0; ///< time of the pose (us)
    Pose pose{0.0, 0.0, 0.0}; ///< true field pose
};

/**
 * @brief One row of event.csv.
 */
struct EventRecord {
    int64_t tUs = 0; ///< time of the event (us)
    EkfLogEvent event = EkfLogEvent::RESUME; ///< what happened
};

/**
 * @brief Every stream of one run folder, in file order.
 */
struct EkfLog {
    std::vector<SerialLink::Sample> samples; ///< sample.csv
    std::vector<HeadingRecord> heading; ///< heading.csv
    std::vector<OdomInputs> inputs; ///< inputs.csv
    std::vector<OdomRecord> odom; ///< odom.csv
    std::vector<StampedPose> main; ///< main.csv
    std::vector<UpdateRecord> updates; ///< update.csv
    std::vector<StampedPose> resets; ///< reset.csv
    std::vector<TruthRecord> truth; ///< truth.csv, empty for robot runs
    std::vector<EventRecord> events; ///< event.csv, each RESUME starts a segment replay runs on its own
};

/**
 * @brief Reads every stream of a run folder.
 *
 * truth.csv may be missing (robot runs). Every other file must be there with the header from
 * ekfLogHeader() or an older header the reader accepts, or the read fails. Columns an older header
 * doesn't have read as their default (tuningId 0 for sample.csv from before tuningId).
 *
 * @param dir Run folder written by EkfLogger.
 * @return std::optional<EkfLog> Nothing if a required file is missing, or a header or row doesn't parse.
 */
std::optional<EkfLog> readEkfLog(const std::string& dir);

/**
 * @brief Writes a whole EkfLog to a new run folder through EkfLogger, for replay output.
 *
 * @param log Records to write.
 * @param dir Run folder to create.
 * @return bool False if the folder or a file couldn't be created.
 */
bool writeEkfLog(const EkfLog& log, const std::string& dir);

/**
 * @brief Serves logged heading increments, so the adapter sees the robot's IMU answers in replay.
 */
class ReplayHeadingSource : public HeadingSource {
public:
    /**
     * @brief Indexes the logged increments by interval.
     *
     * @param records heading.csv rows.
     */
    explicit ReplayHeadingSource(const std::vector<HeadingRecord>& records);

    /**
     * @brief The logged answer for exactly this interval.
     *
     * @param t0Us Start time (us).
     * @param t1Us End time (us).
     * @return std::optional<double> Logged answer, nothing if it was nothing or the interval wasn't logged.
     */
    std::optional<double> headingIncrement(int64_t t0Us, int64_t t1Us) const override;
    // logged answers don't change, so the chained overload just looks the interval up
    using HeadingSource::headingIncrement;

    /**
     * @brief Intervals asked for that weren't in the log, a sign the replay diverged from the robot.
     *
     * @return std::size_t Miss count.
     */
    std::size_t misses() const;

private:
    std::map<std::pair<int64_t, int64_t>, std::optional<double>> m_byInterval; ///< (t0Us, t1Us) to the logged answer
    mutable std::size_t m_misses = 0; ///< intervals not found, counted from the const lookup
};
