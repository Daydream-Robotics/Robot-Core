/** @file mailboxes.cpp
 *  @brief Thread-safe latest-value state mailbox shared between Brain tasks.
 */

#include "brain/mailboxes.hpp"

#include <mutex>

namespace brain {

void BrainStateMailbox::publish(const BrainState& state) {
    std::lock_guard<pros::Mutex> lock(mutex_);
    state_ = state;
    hasValue_ = true;
}

bool BrainStateMailbox::read(BrainState& state) const {
    std::lock_guard<pros::Mutex> lock(mutex_);
    if (!hasValue_) return false;
    state = state_;
    return true;
}

} // namespace brain
