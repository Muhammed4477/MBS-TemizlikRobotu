#pragma once

#include <stdint.h>
#include "../hal/hardware_io.h"

/**
 * @file stepper_28byj.h
 * @brief Non-blocking 8-phase half-step driver for a 28BYJ-48 stepper motor
 *        driven through a ULN2003 Darlington array.
 */

namespace motion {

class Stepper28BYJ {
public:
    Stepper28BYJ(hal::IHardwareIO& io,
                 uint8_t pin_in1,
                 uint8_t pin_in2,
                 uint8_t pin_in3,
                 uint8_t pin_in4,
                 int8_t dir_sign);

    void begin();

    /**
     * @brief Advances the motor by one half-step.
     * @param delta +1 to pay out cable (increase length), -1 to reel in cable.
     */
    void stepOnce(int8_t delta);

    /**
     * @brief De-energizes all four stator coils to reduce heating/current draw.
     */
    void release();

    void setCurrentSteps(int32_t steps) { current_steps_ = steps; }
    int32_t currentSteps() const { return current_steps_; }

private:
    void applyPhase(uint8_t phase_index);

    hal::IHardwareIO& io_;
    uint8_t pins_[4];
    int8_t dir_sign_;
    uint8_t phase_index_;
    int32_t current_steps_;
};

}  // namespace motion
