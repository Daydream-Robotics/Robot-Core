/** @file mailboxes.hpp
 *  @brief Thread-safe latest-value handoff points between Brain tasks.
 */

#pragma once

#include "pros/rtos.hpp"

#include "brain/types.hpp"

namespace brain {

/** @brief Shares the most recently published BrainState between tasks. */
class BrainStateMailbox {
public:
    /** @brief Publish a new state snapshot for readers.
     *  @param state State value to copy into the mailbox.
     */
    void publish(const BrainState& state);
    /** @brief Read the most recently published state.
     *  @param state Receives the copied state when one has been published.
     *  @return True if a state value is available; false before the first publish.
     */
    bool read(BrainState& state) const;

private:
    /// Protects the state and availability flag during cross-task access.
    mutable pros::Mutex m_mutex;
    /// Latest value supplied to @ref publish.
    BrainState m_state{};
    /// True after the first successful publication.
    bool m_hasValue = false;
};

} // namespace brain
