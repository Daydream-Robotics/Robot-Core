#pragma once

#include <cstdint>

namespace daydream {

/**
 * @class TapHoldButton
 * @brief Tells a tap from a hold on one controller button. Call update() every loop.
 */
class TapHoldButton {
public:
    /** @brief What the button did this loop. */
    enum class Event {
        Up,      ///< not pressed, and wasn't last loop
        Held,    ///< pressed
        Tapped,  ///< just let go after less than the tap time
        Released ///< just let go after the tap time or longer
    };

    /**
     * @brief Reads the button for this loop.
     *
     * @param pressed Whether the button is down now.
     * @param nowMs Current time (ms).
     * @param tapMs A press let go before this counts as a tap (ms).
     * @return Event What the button did.
     */
    Event update(bool pressed, uint32_t nowMs, uint32_t tapMs) {
        if (pressed) {
            if (!m_down) {
                m_down = true;
                m_pressStartMs = nowMs;
            }
            return Event::Held;
        }
        if (!m_down) {
            return Event::Up;
        }
        m_down = false;
        return nowMs - m_pressStartMs < tapMs ? Event::Tapped : Event::Released;
    }

    /**
     * @brief Forgets a press in progress, so letting go of it is neither a tap nor a release.
     */
    void reset() {
        m_down = false;
    }

private:
    bool m_down = false; ///< the button was down last loop
    uint32_t m_pressStartMs = 0; ///< when the current press started (ms)
};

}
