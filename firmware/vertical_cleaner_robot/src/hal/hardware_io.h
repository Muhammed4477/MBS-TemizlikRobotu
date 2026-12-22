#pragma once

#include <stdint.h>

/**
 * @file hardware_io.h
 * @brief Lightweight Hardware Abstraction Layer (HAL) interface.
 *
 * Isolates pin I/O and monotonic timers from core embedded logic so that
 * kinematics, motion planning, and the finite state machine can be compiled
 * and verified both on AVR (Arduino Uno) and on host machines (x86/ARM).
 */

namespace hal {

enum class PinMode : uint8_t {
    Input,
    InputPullup,
    Output
};

class IHardwareIO {
public:
    virtual ~IHardwareIO() = default;

    virtual void setPinMode(uint8_t pin, PinMode mode) = 0;
    virtual void writeDigital(uint8_t pin, bool high) = 0;
    virtual bool readDigital(uint8_t pin) const = 0;
    virtual void writePwm(uint8_t pin, uint8_t duty) = 0;
    virtual uint32_t millisNow() const = 0;
    virtual uint32_t microsNow() const = 0;
};

#ifdef ARDUINO
#include <Arduino.h>

class ArduinoHardwareIO final : public IHardwareIO {
public:
    void setPinMode(uint8_t pin, PinMode mode) override {
        switch (mode) {
            case PinMode::Input:
                ::pinMode(pin, INPUT);
                break;
            case PinMode::InputPullup:
                ::pinMode(pin, INPUT_PULLUP);
                break;
            case PinMode::Output:
                ::pinMode(pin, OUTPUT);
                break;
        }
    }

    void writeDigital(uint8_t pin, bool high) override {
        ::digitalWrite(pin, high ? HIGH : LOW);
    }

    bool readDigital(uint8_t pin) const override {
        return ::digitalRead(pin) == HIGH;
    }

    void writePwm(uint8_t pin, uint8_t duty) override {
        ::analogWrite(pin, duty);
    }

    uint32_t millisNow() const override {
        return ::millis();
    }

    uint32_t microsNow() const override {
        return ::micros();
    }
};
#endif

}  // namespace hal
