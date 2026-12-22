#pragma once

#include <stdint.h>
#include "../hal/hardware_io.h"

/**
 * @file button_manager.h
 * @brief Non-blocking software-debounced reader for the three active-LOW
 *        user control pushbuttons (Auto Clean, Goto L, Goto R).
 */

namespace control {

enum class ButtonEvent : uint8_t {
    None = 0,
    AutoCleanPressed,  // Button 1
    GotoLPressed,      // Button 2
    GotoRPressed       // Button 3
};

class ButtonManager {
public:
    ButtonManager(hal::IHardwareIO& io,
                  uint8_t pin_auto_clean,
                  uint8_t pin_goto_l,
                  uint8_t pin_goto_r);

    void begin();

    /**
     * @brief Polls all three buttons with software debounce and returns a
     *        rising-edge press event (once per physical button press).
     */
    ButtonEvent poll();

private:
    struct DebounceChannel {
        uint8_t pin;
        bool stable_pressed;
        bool last_raw_pressed;
        uint32_t last_change_ms;
    };

    bool updateChannel(DebounceChannel& ch, uint32_t now_ms);

    hal::IHardwareIO& io_;
    DebounceChannel channels_[3];
};

}  // namespace control
