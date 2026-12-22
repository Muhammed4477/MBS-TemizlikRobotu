#pragma once

#include <stdint.h>
#include "../hal/hardware_io.h"

/**
 * @file cleaning_motor.h
 * @brief Non-blocking PWM soft-start/soft-stop controller for the rotating
 *        surface-cleaning DC motor to limit inrush current on 5V powerbanks.
 */

namespace control {

class CleaningMotor {
public:
    CleaningMotor(hal::IHardwareIO& io, uint8_t pwm_pin);

    void begin();
    void start(uint8_t target_pwm);
    void stop();
    void emergencyStop();
    void update();

    bool isRunning() const { return current_pwm_ > 0 || target_pwm_ > 0; }
    uint8_t currentPwm() const { return current_pwm_; }

private:
    hal::IHardwareIO& io_;
    uint8_t pwm_pin_;
    uint8_t current_pwm_;
    uint8_t target_pwm_;
    uint32_t last_ramp_ms_;
};

}  // namespace control
