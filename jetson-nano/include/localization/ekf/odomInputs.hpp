#pragma once

#include <optional>

#include "localization/ekf/odomInputsData.hpp"
#include "localization/imu/headingSource.hpp"
#include "protocol/serial.hpp"

/**
 * @brief Converts link samples into OdomInputs.
 */
class OdomInputAdapter {
public:
    /**
     * @brief Builds the increments since the previous sample.
     *
     * Wheel and IME travel come from the cumulative positions since the previous converted sample
     *
     * @param sample Latest sample from the brain.
     * @param imu Heading source for the change over the same interval, the BNO085 live or logged increments in replay.
     * @return std::optional<OdomInputs> Nothing for the first sample (no previous one to difference).
     */
    std::optional<OdomInputs> convert(const SerialLink::Sample& sample, const HeadingSource& imu);

    /**
     * @brief Forgets the previous sample (call on link reconnect or brain restart).
     */
    void reset();

private:
    /**
     * @brief Makes sample the start of the next cycle: its time and positions.
     *
     * @param sample Sample to start from.
     */
    void rememberSample(const SerialLink::Sample& sample);

    std::optional<int64_t> m_lastTUs; ///< tNanoUs of the previous sample, empty until the first one
    std::vector<double> m_lastImeRad; ///< imeRad of the sample m_lastTUs came from
    std::vector<double> m_lastWheelRad; ///< wheelRad of the sample m_lastTUs came from
    uint32_t m_lastEpoch = 0; ///< positionEpoch of the sample m_lastTUs came from
    HeadingSource::Chain m_headingChain; ///< this adapter's last heading answer, so its increments add up exactly
};
