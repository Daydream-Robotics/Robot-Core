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
        DoubleTapped, ///< just let go of a tap that started soon enough after the last tap ended
        Released ///< just let go after the tap time or longer
    };

    /**
     * @brief Reads the button for this loop.
     *
     * @param pressed Whether the button is down now.
     * @param nowMs Current time (ms).
     * @param tapMs A press let go before this counts as a tap (ms).
     * @param doubleTapMs A tap that starts within this of the last tap's end is a double tap (ms), 0 turns double
     * taps off.
     * @return Event What the button did.
     */
    Event update(bool pressed, uint32_t nowMs, uint32_t tapMs, uint32_t doubleTapMs = 0) {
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

        if (nowMs - m_pressStartMs >= tapMs) {
            m_lastTapValid = false;
            return Event::Released;
        }
        // if double taps are on and this tap started soon after the last one ended it's a double tap
        if (doubleTapMs > 0 && m_lastTapValid && m_pressStartMs - m_lastTapEndMs <= doubleTapMs) {
            m_lastTapValid = false;
            return Event::DoubleTapped;
        }
        m_lastTapValid = true;
        m_lastTapEndMs = nowMs;
        return Event::Tapped;
    }

    /**
     * @brief Forgets a press in progress and the last tap, so letting go is neither a tap nor a release.
     */
    void reset() {
        m_down = false;
        m_lastTapValid = false;
    }

private:
    bool m_down = false; ///< the button was down last loop
    uint32_t m_pressStartMs = 0; ///< when the current press started (ms)
    bool m_lastTapValid = false; ///< the last press was a single tap, so the next tap can be a double tap
    uint32_t m_lastTapEndMs = 0; ///< when the last single tap was let go (ms)
};

}
