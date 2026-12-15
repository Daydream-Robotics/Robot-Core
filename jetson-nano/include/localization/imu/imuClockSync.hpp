#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

/**
 * @brief Puts IMU reports on the Nano's clock using the chip's own report timing.
 *
 * Without the INT pin, the driver can only guess when the chip raised its interrupt: the middle of the last poll
 * period. That puts each report's time up to half a poll period early or late, and later still when the read thread
 * runs late. Two reports read together can also land on almost the same time.
 *
 * The chip makes its reports at a steady period, and each report carries a sequence number. The sequence number gives
 * the report's place on the chip's clock, n periods from the first. A line t = a + b·n is fitted over the last
 * window of reports:
 * - the slope b is the period, a least-squares fit, so it follows the chip's oscillator. Reports read late, more than
 *   two poll periods above the earliest against the first fit, are left out of a second pass.
 * - the offset a is the median of the kept reports against that line. The guesses spread evenly around the true time
 *   while the chip's reports drift through the poll period, so the median lands on it, and the few late reads left
 *   don't pull it. When the two clocks run in step the guesses don't spread, and no offset can do better than theirs.
 *
 * Each report's time is then the line at its n, never newer than the read that brought it.
 */
class ImuClockSync {
public:
    /**
     * @brief Sets up an empty sync.
     *
     * @param nominalPeriodUs Report period the chip confirmed (us), the slope used until the fit has enough reports or
     *                        if the fit is off by more than 10%.
     * @param halfPollUs Half the read thread's poll period (us), the most a guess can be early. Reports more than four
     *                   times this above the earliest are treated as read late.
     * @param window Reports kept for the fit, at least 2.
     * @param minSamples Reports needed before the fit is used, until then the guess is returned, held to at most readUs.
     */
    ImuClockSync(double nominalPeriodUs, int64_t halfPollUs, std::size_t window, std::size_t minSamples);

    /**
     * @brief Forgets every report, the next one starts a new fit. Call when the chip resets or reports stop.
     */
    void reset();

    /**
     * @brief Changes the nominal period, for example after the chip confirms a different one. Also resets.
     *
     * @param nominalPeriodUs Report period (us).
     */
    void setNominalPeriod(double nominalPeriodUs);

    /**
     * @brief Time of one report on the Nano's clock.
     *
     * @param seq The report's 8-bit sequence number.
     * @param guessUs The driver's own time for it, from the poll-period guess (us), not clamped to readUs.
     * @param readUs When the read that brought it started (us), taken before the I2C transfer.
     * @return int64_t The report's time (us), at most readUs.
     */
    int64_t stamp(uint8_t seq, int64_t guessUs, int64_t readUs);

    /**
     * @brief Period the last stamp() used (us), the fitted slope or the nominal one.
     */
    double periodUs() const { return m_periodUs; }

    /**
     * @brief Reports missing from the sequence numbers since construction, summed over the gaps the fit continued
     *        across. A gap that restarts the fit (repeated or backwards sequence number, a step of 128 or more, or a
     *        pause long enough for the number to wrap) is not counted.
     */
    uint32_t skippedReports() const { return m_skipped; }

    /**
     * @brief The fitted slope before the 10% guard (us), NaN until the fit has enough reports. Far from the nominal
     *        period means the sequence numbers don't step once per report period.
     */
    double fittedPeriodUs() const { return m_fittedUs; }

    /**
     * @brief Stamps that came out newer than their read and were held to readUs, since construction. Should be rare,
     *        many mean the fit's offset is wrong.
     */
    uint32_t clampedReports() const { return m_clamped; }

private:
    /**
     * @brief One report in the fit window.
     */
    struct Point {
        double n = 0.0; ///< reports since the first, from the sequence numbers
        double guess = 0.0; ///< guessUs minus m_refUs (us)
    };

    /**
     * @brief Least-squares slope of guess against n over the window, skipping points flagged in skip.
     *
     * @param skip Per point, true to leave it out. Empty to use every point.
     * @return double The slope (us per report), or the nominal period if it can't be fitted or is more than 10% off.
     */
    double fitSlope(const std::vector<bool>& skip) const;

    /**
     * @brief Least-squares slope of guess against n over the window, with no guard.
     *
     * @param skip Per point, true to leave it out. Empty to use every point.
     * @return double The slope (us per report), or NaN with fewer than 2 points or all at the same n.
     */
    double rawSlope(const std::vector<bool>& skip) const;

    double m_nominalUs; ///< nominal report period (us)
    int64_t m_halfPollUs; ///< most a guess can be early (us)
    std::size_t m_window; ///< reports kept
    std::size_t m_minSamples; ///< reports needed before the fit is used

    std::vector<Point> m_points; ///< ring of the last m_window reports
    std::size_t m_head = 0; ///< next slot to write
    std::size_t m_count = 0; ///< reports stored

    bool m_have = false; ///< false until the first report after a reset
    uint8_t m_lastSeq = 0; ///< sequence number of the previous report
    int64_t m_n = 0; ///< reports since the first, unwrapped from the sequence numbers
    int64_t m_refUs = 0; ///< first report's guess (us), the fit works relative to it so doubles keep the precision
    int64_t m_lastReadUs = 0; ///< readUs of the previous report, to spot a gap long enough to wrap the sequence number
    double m_periodUs; ///< period the last stamp() used (us)
    double m_fittedUs; ///< last fitted slope before the guard (us), NaN until fitted
    uint32_t m_skipped = 0; ///< reports missing from the sequence numbers, not cleared by reset()
    uint32_t m_clamped = 0; ///< stamps held to readUs, not cleared by reset()
};
