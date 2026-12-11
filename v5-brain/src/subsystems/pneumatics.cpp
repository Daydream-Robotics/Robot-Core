#include "subsystems/pneumatics.hpp"

namespace daydream {

Pneumatics::Pneumatics(
    pros::Controller& controller,
    pros::adi::Pneumatics& ballBlocker,
    pros::adi::Pneumatics& scoringLifter,
    pros::adi::Pneumatics& matchloader,
    pros::adi::Pneumatics& descorer)
    : m_controller(controller),
      m_ballBlocker(ballBlocker),
      m_scoringLifter(scoringLifter),
      m_matchloader(matchloader),
      m_descorer(descorer) {}

void Pneumatics::initialize() {
    setBallBlocker(false);
    setScoringLifter(false);
    setMatchloader(false);
    setDescorer(false);
}

void Pneumatics::control() {
    while (!pros::competition::is_disabled() && !pros::competition::is_autonomous()) {
        // TODO: this season's pneumatic buttons
        pros::delay(20);
    }
}

void Pneumatics::setBallBlocker(bool extended) {
    m_ballBlocker.set_value(extended);
}

void Pneumatics::setScoringLifter(bool raised) {
    m_scoringLifterRaised = raised;
    m_scoringLifter.set_value(raised);
}

void Pneumatics::setMatchloader(bool extended) {
    m_matchloader.set_value(extended);
}

void Pneumatics::setDescorer(bool extended) {
    m_descorer.set_value(extended);
}

} // namespace daydream
