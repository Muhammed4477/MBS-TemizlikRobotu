#include "stepper_28byj.h"

namespace motion {

namespace {

// 8-phase half-step excitation sequence for 28BYJ-48 (4096 half-steps/rev)
constexpr uint8_t HALF_STEP_SEQ[8][4] = {
    {1, 0, 0, 0},
    {1, 1, 0, 0},
    {0, 1, 0, 0},
    {0, 1, 1, 0},
    {0, 0, 1, 0},
    {0, 0, 1, 1},
    {0, 0, 0, 1},
    {1, 0, 0, 1}
};

}  // namespace

Stepper28BYJ::Stepper28BYJ(hal::IHardwareIO& io,
                           uint8_t pin_in1,
                           uint8_t pin_in2,
                           uint8_t pin_in3,
                           uint8_t pin_in4,
                           int8_t dir_sign)
    : io_(io),
      pins_{pin_in1, pin_in2, pin_in3, pin_in4},
      dir_sign_(dir_sign >= 0 ? 1 : -1),
      phase_index_(0),
      current_steps_(0) {}

void Stepper28BYJ::begin() {
    for (uint8_t i = 0; i < 4; ++i) {
        io_.setPinMode(pins_[i], hal::PinMode::Output);
        io_.writeDigital(pins_[i], false);
    }
}

void Stepper28BYJ::stepOnce(int8_t delta) {
    if (delta == 0) {
        return;
    }

    const int8_t logical_dir = (delta > 0) ? 1 : -1;
    const int8_t physical_dir = static_cast<int8_t>(logical_dir * dir_sign_);

    if (physical_dir > 0) {
        phase_index_ = static_cast<uint8_t>((phase_index_ + 1U) & 0x07U);
    } else {
        phase_index_ = static_cast<uint8_t>((phase_index_ + 7U) & 0x07U);
    }

    applyPhase(phase_index_);
    current_steps_ += logical_dir;
}

void Stepper28BYJ::release() {
    for (uint8_t i = 0; i < 4; ++i) {
        io_.writeDigital(pins_[i], false);
    }
}

void Stepper28BYJ::applyPhase(uint8_t phase_index) {
    for (uint8_t i = 0; i < 4; ++i) {
        io_.writeDigital(pins_[i], HALF_STEP_SEQ[phase_index][i] != 0);
    }
}

}  // namespace motion
