#include "button_manager.h"

#include "../../config.h"

namespace control {

ButtonManager::ButtonManager(hal::IHardwareIO& io,
                             uint8_t pin_auto_clean,
                             uint8_t pin_goto_l,
                             uint8_t pin_goto_r)
    : io_(io),
      channels_{
          {pin_auto_clean, false, false, 0},
          {pin_goto_l,     false, false, 0},
          {pin_goto_r,     false, false, 0}
      } {}

void ButtonManager::begin() {
    const uint32_t now_ms = io_.millisNow();
    for (uint8_t i = 0; i < 3; ++i) {
        io_.setPinMode(channels_[i].pin, hal::PinMode::InputPullup);
        const bool pressed = !io_.readDigital(channels_[i].pin);
        channels_[i].stable_pressed   = pressed;
        channels_[i].last_raw_pressed = pressed;
        channels_[i].last_change_ms   = now_ms;
    }
}

ButtonEvent ButtonManager::poll() {
    const uint32_t now_ms = io_.millisNow();

    if (updateChannel(channels_[0], now_ms)) {
        return ButtonEvent::AutoCleanPressed;
    }
    if (updateChannel(channels_[1], now_ms)) {
        return ButtonEvent::GotoLPressed;
    }
    if (updateChannel(channels_[2], now_ms)) {
        return ButtonEvent::GotoRPressed;
    }
    return ButtonEvent::None;
}

bool ButtonManager::updateChannel(DebounceChannel& ch, uint32_t now_ms) {
    // Active-LOW input with internal pull-up: LOW == pressed
    const bool raw_pressed = !io_.readDigital(ch.pin);

    if (raw_pressed != ch.last_raw_pressed) {
        ch.last_raw_pressed = raw_pressed;
        ch.last_change_ms = now_ms;
    }

    if (static_cast<uint32_t>(now_ms - ch.last_change_ms) >= robot_cfg::BUTTON_DEBOUNCE_MS) {
        if (raw_pressed != ch.stable_pressed) {
            ch.stable_pressed = raw_pressed;
            if (ch.stable_pressed) {
                return true;  // Rising edge of a clean press
            }
        }
    }

    return false;
}

}  // namespace control
