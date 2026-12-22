#include "robot_fsm.h"

#include <math.h>

namespace control {

RobotFSM::RobotFSM(hal::IHardwareIO& io,
                   motion::MotionPlanner& planner,
                   ButtonManager& buttons,
                   CleaningMotor& cleaning_motor)
    : io_(io),
      planner_(planner),
      buttons_(buttons),
      cleaning_motor_(cleaning_motor),
      state_(RobotState::Idle),
      sweep_waypoints_{},
      sweep_idx_(0),
      last_blink_ms_(0),
      led_on_(false) {}

void RobotFSM::begin() {
    io_.setPinMode(robot_cfg::PIN_STATUS_LED, hal::PinMode::Output);
    io_.writeDigital(robot_cfg::PIN_STATUS_LED, false);

    if (robot_cfg::ENABLE_BUZZER) {
        io_.setPinMode(robot_cfg::PIN_BUZZER, hal::PinMode::Output);
        io_.writeDigital(robot_cfg::PIN_BUZZER, false);
    }

    buttons_.begin();
    cleaning_motor_.begin();
    planner_.begin(kinematics::Point2D{robot_cfg::HOME_X_CM, robot_cfg::HOME_Y_CM});

    buildBoustrophedonPlan();
    transitionTo(RobotState::Idle);
}

void RobotFSM::update() {
    const ButtonEvent event = buttons_.poll();

    // Emergency Stop / Safe Abort: pressing any button while actively moving
    if (state_ != RobotState::Idle &&
        state_ != RobotState::EmergencyStop &&
        event != ButtonEvent::None) {
        triggerEmergencyStop();
    }

    const bool still_moving = planner_.update();
    cleaning_motor_.update();

    switch (state_) {
        case RobotState::Idle:
            planner_.handleIdlePower();
            if (event == ButtonEvent::AutoCleanPressed) {
                startAutoCleanCycle();
            } else if (event == ButtonEvent::GotoLPressed) {
                cleaning_motor_.stop();
                planner_.moveTo(kinematics::Point2D{robot_cfg::POINT_L_X_CM, robot_cfg::POINT_L_Y_CM});
                transitionTo(RobotState::GotoPointL);
            } else if (event == ButtonEvent::GotoRPressed) {
                cleaning_motor_.stop();
                planner_.moveTo(kinematics::Point2D{robot_cfg::POINT_R_X_CM, robot_cfg::POINT_R_Y_CM});
                transitionTo(RobotState::GotoPointR);
            }
            break;

        case RobotState::CleaningEnsureHome:
            if (!still_moving) {
                planner_.moveTo(kinematics::Point2D{robot_cfg::POINT_A_X_CM, robot_cfg::POINT_A_Y_CM});
                transitionTo(RobotState::CleaningTransitToA);
            }
            break;

        case RobotState::CleaningTransitToA:
            if (!still_moving) {
                sweep_idx_ = 0;
                cleaning_motor_.start(robot_cfg::CLEAN_MOTOR_TARGET_PWM);
                planner_.moveTo(sweep_waypoints_[sweep_idx_]);
                transitionTo(RobotState::CleaningSweep);
            }
            break;

        case RobotState::CleaningSweep:
            if (!still_moving) {
                ++sweep_idx_;
                if (sweep_idx_ < kSweepWaypointCount) {
                    planner_.moveTo(sweep_waypoints_[sweep_idx_]);
                } else {
                    // Bottom-right point D has been cleaned; return to center
                    cleaning_motor_.stop();
                    planner_.moveTo(kinematics::Point2D{robot_cfg::HOME_X_CM, robot_cfg::HOME_Y_CM});
                    transitionTo(RobotState::CleaningReturnHome);
                }
            }
            break;

        case RobotState::CleaningReturnHome:
            if (!still_moving) {
                transitionTo(RobotState::Idle);
            }
            break;

        case RobotState::GotoPointL:
        case RobotState::GotoPointR:
            if (!still_moving) {
                transitionTo(RobotState::Idle);
            }
            break;

        case RobotState::EmergencyStop:
            // Immediately settle back into Idle once halted
            transitionTo(RobotState::Idle);
            break;
    }

    updateStatusIndicators();
}

const char* RobotFSM::stateName(RobotState state) {
    switch (state) {
        case RobotState::Idle:               return "IDLE";
        case RobotState::CleaningEnsureHome: return "CLEANING_ENSURE_HOME";
        case RobotState::CleaningTransitToA: return "CLEANING_TRANSIT_TO_A";
        case RobotState::CleaningSweep:      return "CLEANING_SWEEP";
        case RobotState::CleaningReturnHome: return "CLEANING_RETURN_HOME";
        case RobotState::GotoPointL:         return "GOTO_POINT_L";
        case RobotState::GotoPointR:         return "GOTO_POINT_R";
        case RobotState::EmergencyStop:      return "EMERGENCY_STOP";
    }
    return "UNKNOWN";
}

kinematics::Point2D RobotFSM::sweepWaypoint(uint8_t index) const {
    if (index >= kSweepWaypointCount) {
        return kinematics::Point2D{robot_cfg::HOME_X_CM, robot_cfg::HOME_Y_CM};
    }
    return sweep_waypoints_[index];
}

void RobotFSM::buildBoustrophedonPlan() {
    // Generates an even number of horizontal passes starting from A (top-right):
    //   Pass 0 (y_max): A -> B (right to left)
    //   Pass 1:         step down on left, sweep left to right
    //   ...
    //   Pass N-1 (y_min): step down on left, sweep left to right -> ends at D!
    const float x_min = robot_cfg::WORKSPACE_X_MIN_CM;
    const float x_max = robot_cfg::WORKSPACE_X_MAX_CM;
    const float y_min = robot_cfg::WORKSPACE_Y_MIN_CM;
    const float y_max = robot_cfg::WORKSPACE_Y_MAX_CM;
    const float row_step = (y_max - y_min) / static_cast<float>(robot_cfg::SWEEP_ROW_COUNT - 1U);

    uint8_t idx = 0;
    for (uint8_t row = 0; row < robot_cfg::SWEEP_ROW_COUNT; ++row) {
        const float y = (row == (robot_cfg::SWEEP_ROW_COUNT - 1U))
                            ? y_min
                            : (y_max - (row_step * static_cast<float>(row)));

        const bool sweep_right_to_left = ((row % 2U) == 0U);
        const float start_x = sweep_right_to_left ? x_max : x_min;
        const float end_x   = sweep_right_to_left ? x_min : x_max;

        // Vertical drop to the next row (row 0 already starts at point A)
        if (row > 0U) {
            sweep_waypoints_[idx++] = kinematics::Point2D{start_x, y};
        }
        // Horizontal cleaning pass across the board
        sweep_waypoints_[idx++] = kinematics::Point2D{end_x, y};
    }
}

void RobotFSM::startAutoCleanCycle() {
    cleaning_motor_.stop();

    const kinematics::Point2D cur = planner_.currentPosition();
    const float dx = cur.x_cm - robot_cfg::HOME_X_CM;
    const float dy = cur.y_cm - robot_cfg::HOME_Y_CM;

    // Assignment Req. #5: begin cleaning cycle from board center (50, 25)
    if (((dx * dx) + (dy * dy)) > 0.25f) {
        planner_.moveTo(kinematics::Point2D{robot_cfg::HOME_X_CM, robot_cfg::HOME_Y_CM});
        transitionTo(RobotState::CleaningEnsureHome);
    } else {
        planner_.moveTo(kinematics::Point2D{robot_cfg::POINT_A_X_CM, robot_cfg::POINT_A_Y_CM});
        transitionTo(RobotState::CleaningTransitToA);
    }
}

void RobotFSM::triggerEmergencyStop() {
    planner_.stopImmediately();
    cleaning_motor_.emergencyStop();
    transitionTo(RobotState::EmergencyStop);
}

void RobotFSM::transitionTo(RobotState next_state) {
    state_ = next_state;
}

void RobotFSM::updateStatusIndicators() {
    const uint32_t now_ms = io_.millisNow();

    if (state_ == RobotState::Idle) {
        if (led_on_) {
            led_on_ = false;
            io_.writeDigital(robot_cfg::PIN_STATUS_LED, false);
        }
        return;
    }

    // Blink LED faster during active cleaning sweep than during transit
    const uint32_t period_ms = (state_ == RobotState::CleaningSweep) ? 150UL : 450UL;
    if (static_cast<uint32_t>(now_ms - last_blink_ms_) >= period_ms) {
        last_blink_ms_ = now_ms;
        led_on_ = !led_on_;
        io_.writeDigital(robot_cfg::PIN_STATUS_LED, led_on_);
    }
}

}  // namespace control
