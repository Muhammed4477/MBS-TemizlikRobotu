#pragma once

#include <stdint.h>

/**
 * @file config.h
 * @brief Centralized hardware pinout, mechanical geometry, stepper kinematics,
 *        and cleaning-cycle configuration for the Cable-Driven Vertical
 *        Surface Cleaning Robot (Arduino Uno + 2x 28BYJ-48/ULN2003 + DC Motor).
 */

namespace robot_cfg {

// ============================================================================
// 1. Hardware Pin Mapping (Arduino Uno — ATmega328P)
//    Note: D0/D1 reserved for UART Serial telemetry; A4/A5 free for I2C OLED.
// ============================================================================

// Left Winch Stepper (28BYJ-48 via ULN2003) — Cable anchored at B (0, 50)
constexpr uint8_t PIN_LEFT_STEPPER_IN1 = 2;
constexpr uint8_t PIN_LEFT_STEPPER_IN2 = 3;
constexpr uint8_t PIN_LEFT_STEPPER_IN3 = 4;
constexpr uint8_t PIN_LEFT_STEPPER_IN4 = 5;

// Right Winch Stepper (28BYJ-48 via ULN2003) — Cable anchored at A (100, 50)
constexpr uint8_t PIN_RIGHT_STEPPER_IN1 = 6;
constexpr uint8_t PIN_RIGHT_STEPPER_IN2 = 7;
constexpr uint8_t PIN_RIGHT_STEPPER_IN3 = 8;
constexpr uint8_t PIN_RIGHT_STEPPER_IN4 = 9;

// Cleaning Head DC Motor (PWM via N-Channel MOSFET / NPN + flyback diode)
constexpr uint8_t PIN_CLEAN_MOTOR_PWM = 10;

// Optional Status Peripherals (Assignment Req. #8)
constexpr uint8_t PIN_BUZZER = 11;       // Passive/active buzzer (optional)
constexpr uint8_t PIN_STATUS_LED = 13;   // Arduino Uno built-in LED
constexpr bool ENABLE_BUZZER = false;

// User Control Pushbuttons (Active-LOW with internal INPUT_PULLUP)
// Using A0-A2 as digital inputs keeps hardware PWM & UART pins uncluttered.
constexpr uint8_t PIN_BTN_AUTO_CLEAN = 14;  // A0 — Button 1: Full cleaning cycle
constexpr uint8_t PIN_BTN_GOTO_L     = 15;  // A1 — Button 2: Move to L (0, 25)
constexpr uint8_t PIN_BTN_GOTO_R     = 16;  // A2 — Button 3: Move to R (50, 0)

// ============================================================================
// 2. Vertical Board & Chassis Geometry (All dimensions in centimeters)
// ============================================================================

// Board coordinate system:
//   B (0, 50) ------------------ A (100, 50)
//   |                                      |
//   L (0, 25)       HOME (50, 25)          |
//   |                                      |
//   C (0, 0) -------- R (50, 0) -- D (100, 0)
constexpr float BOARD_WIDTH_CM  = 100.0f;
constexpr float BOARD_HEIGHT_CM = 50.0f;

// Spool exit-point offsets relative to the robot chassis center (cm).
// Measure center-to-spool distances on your acrylic chassis and update here.
constexpr float SPOOL_OFFSET_X_CM = 7.0f;   // Horizontal offset from robot center
constexpr float SPOOL_OFFSET_Y_CM = 4.5f;   // Vertical offset above robot center

// Workspace safety margins (cm) from board borders to robot center.
// Prevents chassis overrun outside the 100x50 cm board (Assignment Req. #6 & #7)
// while maximizing reachable cleaning coverage near edges.
constexpr float MARGIN_LEFT_CM   = 9.0f;
constexpr float MARGIN_RIGHT_CM  = 9.0f;
constexpr float MARGIN_BOTTOM_CM = 6.5f;
constexpr float MARGIN_TOP_CM    = 6.5f;

constexpr float WORKSPACE_X_MIN_CM = MARGIN_LEFT_CM;
constexpr float WORKSPACE_X_MAX_CM = BOARD_WIDTH_CM - MARGIN_RIGHT_CM;
constexpr float WORKSPACE_Y_MIN_CM = MARGIN_BOTTOM_CM;
constexpr float WORKSPACE_Y_MAX_CM = BOARD_HEIGHT_CM - MARGIN_TOP_CM;

// Key reference coordinates defined by the specification
constexpr float HOME_X_CM = 50.0f;
constexpr float HOME_Y_CM = 25.0f;

constexpr float POINT_A_X_CM = BOARD_WIDTH_CM;   // Clamped to WORKSPACE_X_MAX_CM
constexpr float POINT_A_Y_CM = BOARD_HEIGHT_CM;  // Clamped to WORKSPACE_Y_MAX_CM

constexpr float POINT_B_X_CM = 0.0f;             // Clamped to WORKSPACE_X_MIN_CM
constexpr float POINT_B_Y_CM = BOARD_HEIGHT_CM;  // Clamped to WORKSPACE_Y_MAX_CM

constexpr float POINT_D_X_CM = BOARD_WIDTH_CM;   // Clamped to WORKSPACE_X_MAX_CM
constexpr float POINT_D_Y_CM = 0.0f;             // Clamped to WORKSPACE_Y_MIN_CM

constexpr float POINT_L_X_CM = 0.0f;             // Clamped to WORKSPACE_X_MIN_CM
constexpr float POINT_L_Y_CM = 25.0f;

constexpr float POINT_R_X_CM = 50.0f;
constexpr float POINT_R_Y_CM = 0.0f;             // Clamped to WORKSPACE_Y_MIN_CM

// ============================================================================
// 3. Stepper Motor & Spool Calibration (28BYJ-48, 5V, 64:1 Gear Reduction)
// ============================================================================

// Standard 28BYJ-48 half-step resolution: 64 half-steps/rotor rev * 63.68395:1 ≈ 4076
// (4096 is the nominal datasheet figure; calibrate on actual spool for best accuracy).
constexpr float STEPS_PER_REV = 4096.0f;

// Effective winding diameter of the 3D-printed/bottle-cap spool (cm).
// Measure with calipers including one layer of fishing line/thread.
constexpr float SPOOL_DIAMETER_CM = 3.2f;

constexpr float PI_F = 3.14159265f;
constexpr float SPOOL_CIRCUMFERENCE_CM = PI_F * SPOOL_DIAMETER_CM;
constexpr float STEPS_PER_CM = STEPS_PER_REV / SPOOL_CIRCUMFERENCE_CM;

// Minimum delay between consecutive half-steps (microseconds).
// 28BYJ-48 at 5V reliably runs around 1200–1800 us per half-step under load.
constexpr uint32_t STEP_INTERVAL_US = 1500UL;

// Motor polarity flags: flip to -1 if a spool winds in the opposite direction
// when cable length increases (paying out line).
constexpr int8_t LEFT_MOTOR_DIR_SIGN  = 1;
constexpr int8_t RIGHT_MOTOR_DIR_SIGN = -1;

// Hold torque vs thermal protection when idle.
// Keep false on smooth surfaces where gravity might back-drive spools;
// set true if the 64:1 gearbox friction holds position safely without power.
constexpr bool RELEASE_COILS_WHEN_IDLE = false;

// ============================================================================
// 4. Trajectory & Cleaning Parameters
// ============================================================================

// Cartesian linear-interpolation sub-segment length (cm).
// Subdividing long moves eliminates cable-geometry bowing on horizontal sweeps.
constexpr float INTERP_SEGMENT_CM = 1.0f;

// Number of horizontal boustrophedon (serpentine) cleaning passes.
// MUST be an EVEN number >= 2 so that starting at top-right A (sweeping left to B)
// guarantees the final sweep finishes at bottom-right D per Assignment Req. #5.
constexpr uint8_t SWEEP_ROW_COUNT = 4;

// Cleaning DC motor PWM parameters (0..255)
constexpr uint8_t CLEAN_MOTOR_TARGET_PWM = 210;
constexpr uint8_t CLEAN_MOTOR_RAMP_STEP  = 5;
constexpr uint32_t CLEAN_MOTOR_RAMP_MS   = 15UL;

// Pushbutton debounce duration (milliseconds)
constexpr uint32_t BUTTON_DEBOUNCE_MS = 40UL;

// Serial telemetry interval during motion (milliseconds)
constexpr uint32_t TELEMETRY_INTERVAL_MS = 500UL;

// ============================================================================
// 5. Compile-Time Safety Assertions
// ============================================================================

static_assert(SWEEP_ROW_COUNT >= 2 && (SWEEP_ROW_COUNT % 2 == 0),
              "SWEEP_ROW_COUNT must be an even integer >= 2 so sweep ends at D.");
static_assert(WORKSPACE_X_MIN_CM < WORKSPACE_X_MAX_CM,
              "Invalid X workspace bounds: margins exceed board width.");
static_assert(WORKSPACE_Y_MIN_CM < WORKSPACE_Y_MAX_CM,
              "Invalid Y workspace bounds: margins exceed board height.");
static_assert(SPOOL_OFFSET_X_CM <= MARGIN_LEFT_CM && SPOOL_OFFSET_X_CM <= MARGIN_RIGHT_CM,
              "Horizontal margins must be >= SPOOL_OFFSET_X_CM to prevent anchor collision.");
static_assert(SPOOL_OFFSET_Y_CM <= MARGIN_TOP_CM,
              "Top margin must be >= SPOOL_OFFSET_Y_CM to prevent anchor collision.");

}  // namespace robot_cfg
