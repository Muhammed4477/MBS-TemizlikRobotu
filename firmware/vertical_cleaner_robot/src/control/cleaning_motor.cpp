#include "cleaning_motor.h"

#include "../../config.h"

namespace control {

CleaningMotor::CleaningMotor(hal::IHardwareIO& io, uint8_t pwm_pin)
    : io_(io),
      pwm_pin_(pwm_pin),
      current_pwm_(0),
      target_pwm_(0),
      last_ramp_ms_(0) {}

void CleaningMotor::begin() {
    io_.setPinMode(pwm_pin_, hal::PinMode::Output);
    io_.writePwm(pwm_pin_, 0);
    current_pwm_ = 0;
    target_pwm_  = 0;
    last_ramp_ms_ = io_.millisNow();
}

void CleaningMotor::start(uint8_t target_pwm) {
    target_pwm_ = target_pwm;
}

void CleaningMotor::stop() {
    target_pwm_ = 0;
}

void CleaningMotor::emergencyStop() {
    target_pwm_  = 0;
    current_pwm_ = 0;
    io_.writePwm(pwm_pin_, 0);
}

void CleaningMotor::update() {
    if (current_pwm_ == target_pwm_) {
        return;
    }

    const uint32_t now_ms = io_.millisNow();
    if (static_cast<uint32_t>(now_ms - last_ramp_ms_) < robot_cfg::CLEAN_MOTOR_RAMP_MS) {
        return;
    }
    last_ramp_ms_ = now_ms;

    if (current_pwm_ < target_pwm_) {
        const uint16_t next = static_cast<uint16_t>(current_pwm_) + robot_cfg::CLEAN_MOTOR_RAMP_STEP;
        current_pwm_ = (next > target_pwm_) ? target_pwm_ : static_cast<uint8_t>(next);
    } else {
        if (current_pwm_ > static_cast<uint16_t>(target_pwm_) + robot_cfg::CLEAN_MOTOR_RAMP_STEP) {
            current_pwm_ = static_cast<uint8_t>(current_pwm_ - robot_cfg::CLEAN_MOTOR_RAMP_STEP);
        } else {
            current_pwm_ = target_pwm_;
        }
    }

    io_.writePwm(pwm_pin_, current_pwm_);
}

}  // namespace control
