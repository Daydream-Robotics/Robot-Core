#include "localization/ekf/log/ekfReplay.hpp"

#include "localization/ekf/odomEkf.hpp"
#include "localization/ekf/odomInputs.hpp"

EkfReplay::EkfReplay(const FullEkfNoise& noise)
    : m_noise(noise) {}

ReplayResult EkfReplay::run(const EkfLog& in) {
    ReplayResult result;

    // TODO(#192): split in.samples into segments at each RESUME in in.events (one segment if there are no events)
    // TODO(#192): per segment: fresh OdomInputAdapter, OdomEkf, FullEkf(m_noise) and ReplayHeadingSource(in.heading),
    // OdomEkf::restore() from the segment's first odom row, seed the adapter with the sample at that row's time,
    // and start main_ekf_ at the segment's first reset
    // TODO(#192): group in.updates by cycleUs so each predict() can find its measurements
    // TODO(#192): odom.onIncrement: submit() every logged measurement for inc.t1Us, then predict(inc), then record main.latest() into result.out.main
    // TODO(#192): full.onUpdate: record each UpdateRecord into result.out.updates
    // TODO(#192): for each sample in order: apply every reset with tUs <= sample.tNanoUs (setPose, record it),
    // convert() with the replay heading source, and if there are inputs record them, step odom_ekf_, record its state
    // TODO(#192): copy in.truth into result.out.truth so the consistency check sees it
    // TODO(#192): match result.out.main to in.main by tUs, fill mainCompared and maxPoseDiff, and headingMisses
    (void)in;
    return result;
}
