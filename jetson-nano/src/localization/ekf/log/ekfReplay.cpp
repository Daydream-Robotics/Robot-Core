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
 * odom_ekf_ is restored from the segment's second odom.csv row, with the first used for the forward
 * acceleration, and the adapter is seeded with the sample at that row's time. main.csv rows are only
 * recorded once the segment's first reset is applied.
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
    // time of a sample, an odom row, an inputs row and a reset
    const auto sampleTime = [](const SerialLink::Sample& s) {
        return s.tNanoUs;
    };
    const auto odomTime = [](const OdomRecord& o) {
        return o.tUs;
    };
    const auto inputsTime = [](const OdomInputs& i) {
        return i.tUs;
    };
    const auto resetTime = [](const StampedPose& p) {
        return p.tUs;
    };

    // one past the segment's last sample
    const std::size_t lastSample = firstAtOrAfter(in.samples, endUs, sampleTime);

    // first odom step in this segment
    const std::size_t odomRow = firstAtOrAfter(in.odom, startUs, odomTime);
    if (odomRow >= in.odom.size() || in.odom[odomRow].tUs >= endUs) {
        return 0;
    }

    // fresh filters and the logged heading answers for this segment
    OdomInputAdapter adapter;
    OdomEkf odom;
    FullEkf main(noise);
    const ReplayHeadingSource heading(in.heading);
    bool mainStarted = false;

    std::size_t loopStartSample = firstAtOrAfter(in.samples, startUs, sampleTime);
    int64_t seedTimeUs = startUs;

    // For a resumed segment (odomRow > 0), odom_ekf_ kept running while paused so we restore from the
    // second step using the first two steps to recover accelY. For the initial segment (odomRow == 0),
    // odom_ekf_ starts fresh from the first sample so no step or reset at segment start is skipped.
    if (odomRow > 0) {
        if (odomRow + 1 >= in.odom.size() || in.odom[odomRow + 1].tUs >= endUs) {
            return 0;
        }

        const OdomRecord& prevRow = in.odom[odomRow];
        const OdomRecord& row = in.odom[odomRow + 1];

        const std::size_t seedSample = firstAtOrAfter(in.samples, row.tUs, sampleTime);
        if (seedSample >= lastSample || in.samples[seedSample].tNanoUs != row.tUs) {
            return 0;
        }

        const std::size_t inputsRow = firstAtOrAfter(in.inputs, row.tUs, inputsTime);
        if (inputsRow == in.inputs.size() || in.inputs[inputsRow].tUs != row.tUs ||
            std::llround(in.inputs[inputsRow].dt * 1e6) != row.tUs - prevRow.tUs) {
            return 0;
        }

        const double accelY = std::abs(row.state[4] - prevRow.state[4]) / in.inputs[inputsRow].dt;
        odom.restore(row.state, row.cov, row.tUs, accelY);
        adapter.convert(in.samples[seedSample], heading);

        loopStartSample = seedSample + 1;
        seedTimeUs = row.tUs;
    }

    odom.onIncrement([&](const PoseIncrement& inc) {
        // submit the measurements the robot's predict took in this cycle
        const auto found = byCycle.find(inc.t1Us);
        if (found != byCycle.end()) {
            for (const PoseMeasurement& m : found->second) {
                main.submit(m);
            }
        }

        main.predict(inc);

        // if main_ekf_ has had its first reset record its pose after this predict
        if (mainStarted) {
            out.main.push_back(main.latest());
        }
    });

    // if main_ekf_ has had its first reset record each measurement it takes
    main.onUpdate([&](const UpdateRecord& record) {
        if (mainStarted) {
            out.updates.push_back(record);
        }
    });

    // record each reset and start recording main_ekf_ from the first one
    main.onPoseReset([&](const StampedPose& pose) {
        out.resets.push_back(pose);
        mainStarted = true;
    });

    // if a reset was logged while paused before startUs, seed main_ekf_ with the latest one
    std::size_t resetRow = firstAtOrAfter(in.resets, startUs, resetTime);
    if (resetRow > 0) {
        main.setPose(in.resets[resetRow - 1]);
    }

    // for resumed segments, also apply any resets at or before seedTimeUs before the loop starts
    if (odomRow > 0) {
        while (resetRow < in.resets.size() && in.resets[resetRow].tUs < endUs &&
               in.resets[resetRow].tUs <= seedTimeUs) {
            main.setPose(in.resets[resetRow]);
            ++resetRow;
        }
    }

    // each sample from loopStartSample, in order
    for (std::size_t i = loopStartSample; i < lastSample; ++i) {
        const SerialLink::Sample& sample = in.samples[i];

        // reset main_ekf_ with every logged reset in this segment stamped at or before this sample
        while (resetRow < in.resets.size() && in.resets[resetRow].tUs < endUs &&
               in.resets[resetRow].tUs <= sample.tNanoUs) {
            main.setPose(in.resets[resetRow]);
            ++resetRow;
        }

        // record the inputs, step odom_ekf_ and record its state, the same order as EkfLoop::cycle()
        const std::optional<OdomInputs> inputs = adapter.convert(sample, heading);
        if (inputs) {
            out.inputs.push_back(*inputs);
            odom.step(*inputs);
            out.odom.push_back(OdomRecord{inputs->tUs, odom.state(), odom.covariance(), odom.health()});
        }
    }

    return heading.misses();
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

    // copy the streams the replay reads but doesn't change
    result.out.samples = in.samples;
    result.out.heading = in.heading;
    result.out.events = in.events;
    result.out.truth = in.truth;

    // segment starts and the logged measurements by cycle
    const std::vector<int64_t> starts = segmentStarts(in.events);
    const UpdatesByCycle byCycle = updatesByCycle(in.updates);

    // replay each segment up to the next one's start and add up the heading misses
    for (std::size_t i = 0; i < starts.size(); ++i) {
        const int64_t endUs = (i + 1 < starts.size()) ? starts[i + 1] : std::numeric_limits<int64_t>::max();
        result.headingMisses += replaySegment(in, starts[i], endUs, byCycle, m_noise, result.out);
    }

    // match the replayed main rows to the logged ones
    compareMain(in.main, result.out.main, result);

    return result;
}
