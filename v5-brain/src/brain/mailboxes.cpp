/** @file mailboxes.cpp
 *  @brief Thread-safe latest-value state mailbox shared between Brain tasks.
 */

#include "brain/mailboxes.hpp"

#include <mutex>

namespace brain {

void BrainStateMailbox::publish(const BrainState& state) {
    std::lock_guard<pros::Mutex> lock(m_mutex);
    m_state = state;
    m_hasValue = true;
}

bool BrainStateMailbox::read(BrainState& state) const {
    std::lock_guard<pros::Mutex> lock(m_mutex);
    if (!m_hasValue) return false;
    state = m_state;
    return true;
}

} // namespace brain
