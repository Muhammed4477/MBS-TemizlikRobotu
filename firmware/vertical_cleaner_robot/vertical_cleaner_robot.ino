/**
 * @file vertical_cleaner_robot.ino
 * @brief Main firmware entrypoint for the Cable-Driven Vertical Surface
 *        Cleaning Robot (Arduino Uno / ATmega328P).
 *
 * Compatible with both Arduino IDE (1.8 / 2.x) and PlatformIO.
 *
 * Architecture:
 *   - Hardware Abstraction Layer (src/hal/hardware_io.h)
 *   - 2D Cable-Driven Kinematics + Workspace Clamping (src/kinematics/)
 *   - Non-Blocking 8-Phase 28BYJ-48 Driver & Segmented DDA Planner (src/motion/)
 *   - Debounced 3-Button Interface, Soft-Start DC Motor & FSM (src/control/)
 */

#include <Arduino.h>

#include "config.h"
#include "src/hal/hardware_io.h"
#include "src/kinematics/kinematics.h"
#include "src/motion/stepper_28byj.h"
#include "src/motion/motion_planner.h"
#include "src/control/button_manager.h"
#include "src/control/cleaning_motor.h"
#include "src/control/robot_fsm.h"

namespace {

hal::ArduinoHardwareIO g_io;

motion::Stepper28BYJ g_left_stepper(
    g_io,
    robot_cfg::PIN_LEFT_STEPPER_IN1,
    robot_cfg::PIN_LEFT_STEPPER_IN2,
    robot_cfg::PIN_LEFT_STEPPER_IN3,
    robot_cfg::PIN_LEFT_STEPPER_IN4,
    robot_cfg::LEFT_MOTOR_DIR_SIGN);

motion::Stepper28BYJ g_right_stepper(
    g_io,
    robot_cfg::PIN_RIGHT_STEPPER_IN1,
    robot_cfg::PIN_RIGHT_STEPPER_IN2,
    robot_cfg::PIN_RIGHT_STEPPER_IN3,
    robot_cfg::PIN_RIGHT_STEPPER_IN4,
    robot_cfg::RIGHT_MOTOR_DIR_SIGN);

motion::MotionPlanner g_planner(g_io, g_left_stepper, g_right_stepper);

control::ButtonManager g_buttons(
    g_io,
    robot_cfg::PIN_BTN_AUTO_CLEAN,
    robot_cfg::PIN_BTN_GOTO_L,
    robot_cfg::PIN_BTN_GOTO_R);

control::CleaningMotor g_cleaning_motor(g_io, robot_cfg::PIN_CLEAN_MOTOR_PWM);

control::RobotFSM g_fsm(g_io, g_planner, g_buttons, g_cleaning_motor);

control::RobotState g_last_logged_state = control::RobotState::Idle;
uint32_t g_last_telemetry_ms = 0;

void logTelemetry(bool force) {
    const uint32_t now_ms = millis();
    const control::RobotState current_state = g_fsm.state();

    const bool state_changed = (current_state != g_last_logged_state);
    const bool interval_elapsed =
        (current_state != control::RobotState::Idle) &&
        (static_cast<uint32_t>(now_ms - g_last_telemetry_ms) >= robot_cfg::TELEMETRY_INTERVAL_MS);

    if (!force && !state_changed && !interval_elapsed) {
        return;
    }

    g_last_logged_state = current_state;
    g_last_telemetry_ms = now_ms;

    const kinematics::Point2D pos = g_planner.currentPosition();
    Serial.print(F("[STATE] "));
    Serial.print(control::RobotFSM::stateName(current_state));
    Serial.print(F(" | POS=("));
    Serial.print(pos.x_cm, 1);
    Serial.print(F(", "));
    Serial.print(pos.y_cm, 1);
    Serial.print(F(") cm | STEPS=(L:"));
    Serial.print(g_left_stepper.currentSteps());
    Serial.print(F(", R:"));
    Serial.print(g_right_stepper.currentSteps());
    Serial.print(F(") | CLEAN_PWM="));
    Serial.println(g_cleaning_motor.currentPwm());
}

}  // namespace

void setup() {
    Serial.begin(115200);
    Serial.println(F("===================================================="));
    Serial.println(F(" Cable-Driven Vertical Surface Cleaning Robot v1.0 "));
    Serial.println(F(" Board: 100x50 cm | MCU: Arduino Uno (ATmega328P)  "));
    Serial.println(F("===================================================="));
    Serial.println(F("Place robot at HOME (50, 25) cm before powering on."));
    Serial.println(F("Controls: BTN1=Auto Clean | BTN2=Point L | BTN3=Point R"));
    Serial.println(F("Press any button during motion for immediate E-STOP."));

    g_fsm.begin();
    logTelemetry(true);
}

void loop() {
    g_fsm.update();
    logTelemetry(false);
}
