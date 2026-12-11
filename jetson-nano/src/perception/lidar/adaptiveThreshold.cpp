#include "perception/lidar/adaptiveThreshold.hpp"

#include "utils/mathHelpers.hpp"

#include <algorithm>
#include <cmath>

AdaptiveThreshold::AdaptiveThreshold(double tau0In, double decayIn, double tauMinIn, double tauMaxIn, double rMaxIn)
    : m_tau0(tau0In), m_decay(decayIn), m_tauMin(tauMinIn), m_tauMax(tauMaxIn), m_rMax(rMaxIn) {
    reset();
}

void AdaptiveThreshold::reset() {
    double sigma0 = m_tau0 / 3.0;
    m_meanSq = sigma0 * sigma0;
}

double AdaptiveThreshold::sigma() const {
    return tau() / 3.0;
}

double AdaptiveThreshold::tau() const {
    // 3 sigma of the recent corrections, kept wide enough to find matches and narrow enough to stay fast
    return std::clamp(3.0 * std::sqrt(m_meanSq), m_tauMin, m_tauMax);
}

void AdaptiveThreshold::update(const Pose& tInit, const Pose& tResult) {
    // how far ICP moved the position from the guess (in)
    double deltaTrans = std::hypot(tResult.x - tInit.x, tResult.y - tInit.y);

    // how far ICP turned the heading from the guess (rad), wrapped
    double deltaTheta = utils::wrapAngle(tResult.theta - tInit.theta);

    // how far that heading change moves a point at max range (chord length, in)
    // a small heading error moves far points the most
    double deltaRot = 2.0 * m_rMax * std::sin(std::abs(deltaTheta) / 2.0);

    // worst-case point displacement caused by the guess error
    double delta = deltaRot + deltaTrans;

    // a NaN would stay in the average for good (std::min passes it through) and stop every later ICP, so skip it
    if (!std::isfinite(delta)) {
        return;
    }

    // blend the squared displacement into the moving average, so old corrections fade instead of staying for good.
    // every frame counts, small corrections too, or a past large one would never be diluted
    m_meanSq = (1.0 - m_decay) * m_meanSq + m_decay * delta * delta;

    // keep the average at or below the tau ceiling, so tau starts tightening on the next frame after a large correction
    const double sigmaMax = m_tauMax / 3.0;
    m_meanSq = std::min(m_meanSq, sigmaMax * sigmaMax);
}

void AdaptiveThreshold::widen(double rate) {
    // blend toward the ceiling's average, so tau grows over a few rejections and never past the ceiling
    const double sigmaMax = m_tauMax / 3.0;
    m_meanSq = (1.0 - rate) * m_meanSq + rate * sigmaMax * sigmaMax;
}