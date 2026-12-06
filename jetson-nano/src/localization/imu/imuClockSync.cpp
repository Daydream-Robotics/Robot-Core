#include "localization/imu/imuClockSync.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

ImuClockSync::ImuClockSync(double nominalPeriodUs, int64_t halfPollUs, std::size_t window, std::size_t minSamples)
    : m_nominalUs(nominalPeriodUs),
      m_halfPollUs(halfPollUs),
      m_window(std::max<std::size_t>(window, 2)),
      m_minSamples(std::max<std::size_t>(minSamples, 2)),
      m_points(m_window),
      m_periodUs(nominalPeriodUs),
      m_fittedUs(std::numeric_limits<double>::quiet_NaN()) {}

void ImuClockSync::reset() {
    m_head = 0;
    m_count = 0;
    m_have = false;
    m_n = 0;
    m_periodUs = m_nominalUs;
    m_fittedUs = std::numeric_limits<double>::quiet_NaN();
}

void ImuClockSync::setNominalPeriod(double nominalPeriodUs) {
    m_nominalUs = nominalPeriodUs;
    reset();
}

int64_t ImuClockSync::stamp(uint8_t seq, int64_t guessUs, int64_t readUs) {
    // if the sequence number repeats or went backwards, or reports stopped long enough for it to wrap (half its
    // 256 range), the place on the chip's clock is lost, so start a new fit
    if (m_have) {
        const uint8_t step = static_cast<uint8_t>(seq - m_lastSeq);
        const bool wrapRisk = static_cast<double>(readUs - m_lastReadUs) > 128.0 * m_nominalUs;
        if (step == 0 || step >= 128 || wrapRisk) {
            reset();
        }
        else {
            m_n += step;
            // a step over 1 means reports were dropped or missed
            m_skipped += static_cast<uint32_t>(step - 1);
        }
    }

    // the first report after a reset is n = 0, and the fit works relative to its guess
    if (!m_have) {
        m_have = true;
        m_n = 0;
        m_refUs = guessUs;
    }
    m_lastSeq = seq;
    m_lastReadUs = readUs;

    // add it to the window, overwriting the oldest when full
    m_points[m_head] = Point{static_cast<double>(m_n), static_cast<double>(guessUs - m_refUs)};
    m_head = (m_head + 1) % m_window;
    m_count = std::min(m_count + 1, m_window);

    // until the fit has enough reports, use the guess, never newer than the read
    if (m_count < m_minSamples) {
        m_periodUs = m_nominalUs;
        return std::min(guessUs, readUs);
    }

    // first pass, slope over every report, then the offset from the earliest one against it
    double slope = fitSlope({});
    double minResidual = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < m_count; ++i) {
        minResidual = std::min(minResidual, m_points[i].guess - slope * m_points[i].n);
    }

    // second pass, refit the slope without reports read late, more than two poll periods above the earliest
    std::vector<bool> skip(m_count, false);
    std::size_t kept = 0;
    for (std::size_t i = 0; i < m_count; ++i) {
        skip[i] = m_points[i].guess - slope * m_points[i].n > minResidual + 4.0 * static_cast<double>(m_halfPollUs);
        kept += skip[i] ? 0 : 1;
    }
    if (kept >= m_minSamples && kept < m_count) {
        slope = fitSlope(skip);
        m_fittedUs = rawSlope(skip);
    }
    else {
        // too few left to refit, use every report for the offset too
        std::fill(skip.begin(), skip.end(), false);
        m_fittedUs = rawSlope({});
    }
    m_periodUs = slope;

    // offset is the median residual of the reports kept. the guesses spread evenly around the true time when the
    // chip's reports drift through the poll period, and stay where they are when the two clocks run in step, where no
    // offset can do better. the median isn't pulled by the few late reads left
    std::vector<double> residuals;
    residuals.reserve(m_count);
    for (std::size_t i = 0; i < m_count; ++i) {
        if (!skip[i]) {
            residuals.push_back(m_points[i].guess - slope * m_points[i].n);
        }
    }
    const auto mid = residuals.begin() + static_cast<std::ptrdiff_t>(residuals.size() / 2);
    std::nth_element(residuals.begin(), mid, residuals.end());
    const double offset = *mid;
    const int64_t tUs = m_refUs + static_cast<int64_t>(std::llround(offset + slope * static_cast<double>(m_n)));

    // a report can't be newer than the read that brought it. counted, since many of these mean the fit is off
    if (tUs > readUs) {
        ++m_clamped;
        return readUs;
    }
    return tUs;
}

double ImuClockSync::fitSlope(const std::vector<bool>& skip) const {
    // if the fit can't be made or is more than 10% off the nominal period, use the nominal one
    const double slope = rawSlope(skip);
    if (!std::isfinite(slope) || std::abs(slope - m_nominalUs) > 0.1 * m_nominalUs) {
        return m_nominalUs;
    }
    return slope;
}

double ImuClockSync::rawSlope(const std::vector<bool>& skip) const {
    // means of n and guess over the points used
    double sumN = 0.0;
    double sumG = 0.0;
    std::size_t used = 0;
    for (std::size_t i = 0; i < m_count; ++i) {
        if (!skip.empty() && skip[i]) {
            continue;
        }
        sumN += m_points[i].n;
        sumG += m_points[i].guess;
        ++used;
    }
    if (used < 2) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    const double meanN = sumN / static_cast<double>(used);
    const double meanG = sumG / static_cast<double>(used);

    // slope = Σ(n - n̄)(g - ḡ) / Σ(n - n̄)²
    double num = 0.0;
    double den = 0.0;
    for (std::size_t i = 0; i < m_count; ++i) {
        if (!skip.empty() && skip[i]) {
            continue;
        }
        const double dn = m_points[i].n - meanN;
        num += dn * (m_points[i].guess - meanG);
        den += dn * dn;
    }

    // every report has the same n
    if (den <= 0.0) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    return num / den;
}
