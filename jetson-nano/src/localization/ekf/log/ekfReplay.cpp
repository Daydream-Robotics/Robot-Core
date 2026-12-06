#include "localization/ekf/log/ekfReplay.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <vector>

#include "localization/ekf/odomEkf.hpp"
#include "localization/ekf/odomInputs.hpp"
#include "utils/mathHelpers.hpp"

namespace {

using UpdatesByCycle = std::map<int64_t, std::vector<PoseMeasurement>>;

/**
 * @brief Start time of each replay segment, one per RESUME event.
 *
 * @param events event.csv rows.
 * @return std::vector<int64_t> Each RESUME's time in order, or one start before every row if there are no RESUMEs.
 */
std::vector<int64_t> segmentStarts(const std::vector<EventRecord>& events) {
    std::vector<int64_t> starts;

    // each RESUME starts a segment
    for (const EventRecord& record : events) {
        if (record.event == EkfLogEvent::RESUME) {
            starts.push_back(record.tUs);
        }
    }

    // if there are no RESUMEs the whole log is one segment
    if (starts.empty()) {
        starts.push_back(std::numeric_limits<int64_t>::min());
    }

    return starts;
}

/**
 * @brief Logged measurements grouped by the cycle whose predict() took them.
 *
 * @param updates update.csv rows.
 * @return UpdatesByCycle cycleUs to that cycle's measurements, in logged order.
 */
UpdatesByCycle updatesByCycle(const std::vector<UpdateRecord>& updates) {
    UpdatesByCycle byCycle;

    // each measurement under the cycle that took it, keeping their order
    for (const UpdateRecord& record : updates) {
        byCycle[record.cycleUs].push_back(record.measurement);
    }

    return byCycle;
}

/**
 * @brief Index of the first row at or after a time, in rows sorted by time.
 *
 * @tparam Row Row type.
 * @tparam TimeOf Function taking a row and returning its time (us).
 * @param rows Rows sorted by time.
 * @param tUs Time to search from (us).
 * @param timeOf Gets a row's time.
 * @return std::size_t Index of the first row with time >= tUs, rows.size() if there is none.
 */
template<class Row, class TimeOf>
std::size_t firstAtOrAfter(const std::vector<Row>& rows, int64_t tUs, TimeOf timeOf) {
    // first row whose time isn't before tUs
    const auto it = std::partition_point(rows.begin(), rows.end(), [&](const Row& row) { return timeOf(row) < tUs; });

    return static_cast<std::size_t>(it - rows.begin());
}

/**
 * @brief Replays one segment through fresh filters and adds what they write to out.
 *
 * odom_ekf_ is restored from the segment's first odom.csv row and the adapter is seeded with the
 * sample at that row's time. main.csv rows are only recorded once the segment's first reset is applied.
 *
 * @param in Logged run.
 * @param startUs Segment start, its RESUME's time (us).
 * @param endUs Next segment's start, or the largest int64_t for the last segment (us).
 * @param byCycle Logged measurements by cycle, from updatesByCycle().
 * @param noise main_ekf_ settings.
 * @param out Replay output, rows are added to it.
 * @return std::size_t Heading intervals the adapter asked for that weren't logged.
 */
std::size_t replaySegment(const EkfLog& in, int64_t startUs, int64_t endUs, const UpdatesByCycle& byCycle,
                          const FullEkfNoise& noise, EkfLog& out) {
    // TODO(#192): sample range [firstAtOrAfter(samples, startUs), firstAtOrAfter(samples, endUs)), odom row
    // firstAtOrAfter(odom, startUs), if there's no odom row in the segment return 0
    // TODO(#192): fresh OdomInputAdapter, OdomEkf, FullEkf(noise), ReplayHeadingSource(in.heading), bool mainStarted
    // TODO(#192): odom.restore(row.state, row.cov, row.tUs), then convert() the sample at row.tUs to seed the adapter
    // TODO(#192): odom.onIncrement: submit() byCycle's measurements for inc.t1Us, predict(inc), if mainStarted
    // push_back main.latest() into out.main
    // TODO(#192): main.onUpdate: if mainStarted push_back the record into out.updates
    // TODO(#192): main.onPoseReset: push_back the pose into out.resets
    // TODO(#192): each later sample in the segment: setPose() every reset in the segment with tUs <= sample.tNanoUs
    // and set mainStarted, then convert(), and if there are inputs push_back them, step(), push_back the odom row
    // TODO(#192): return the heading source's misses()
    (void)in;
    (void)startUs;
    (void)endUs;
    (void)byCycle;
    (void)noise;
    (void)out;
    return 0;
}

/**
 * @brief Matches replayed main.csv rows to logged ones by time and records the largest difference.
 *
 * @param logged main.csv rows from the robot.
 * @param replayed main.csv rows from the replay.
 * @param result mainCompared and maxPoseDiff are set.
 */
void compareMain(const std::vector<StampedPose>& logged, const std::vector<StampedPose>& replayed, ReplayResult& result) {
    // each logged main row's index by its time
    std::map<int64_t, std::size_t> loggedAt;
    for (std::size_t i = 0; i < logged.size(); ++i) {
        loggedAt[logged[i].tUs] = i;
    }

    for (const StampedPose& row : replayed) {
        const auto found = loggedAt.find(row.tUs);

        // if the robot has no main row at this time skip it
        if (found == loggedAt.end()) {
            continue;
        }

        // count the match and keep the largest x, y or wrapped theta difference
        const StampedPose& twin = logged[found->second];
        ++result.mainCompared;
        const double dx = std::abs(row.pose.x - twin.pose.x);
        const double dy = std::abs(row.pose.y - twin.pose.y);
        const double dTheta = std::abs(utils::wrapAngle(row.pose.theta - twin.pose.theta));
        result.maxPoseDiff = std::max({result.maxPoseDiff, dx, dy, dTheta});
    }
}

}

EkfReplay::EkfReplay(const FullEkfNoise& noise)
    : m_noise(noise) {}

ReplayResult EkfReplay::run(const EkfLog& in) {
    ReplayResult result;

    // TODO(#192): copy samples, heading, events and truth from in into result.out, the replay doesn't change them
    // TODO(#192): starts = segmentStarts(in.events), byCycle = updatesByCycle(in.updates)
    // TODO(#192): replaySegment() for each start, ending at the next start or the largest int64_t, add up headingMisses
    // TODO(#192): compareMain(in.main, result.out.main, result)
    (void)in;
    return result;
}
