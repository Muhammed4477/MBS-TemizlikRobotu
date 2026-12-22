#pragma once

#include <stdint.h>
#include "../../config.h"
#include "../hal/hardware_io.h"
#include "../kinematics/kinematics.h"
#include "../motion/motion_planner.h"
#include "button_manager.h"
#include "cleaning_motor.h"

/**
 * @file robot_fsm.h
 * @brief Deterministic Finite State Machine (FSM) governing all operational
 *        modes required by the vertical cleaning robot specification:
 *          - Button 1: Center -> A -> Boustrophedon sweep (B..D) -> Center
 *          - Button 2: Move to Point L (0, 25)
 *          - Button 3: Move to Point R (50, 0)
 *          - Any button pressed while active triggers an immediate safe abort.
 */

namespace control {

enum class RobotState : uint8_t {
    Idle = 0,
    CleaningEnsureHome,
    CleaningTransitToA,
    CleaningSweep,
    CleaningReturnHome,
    GotoPointL,
    GotoPointR,
    EmergencyStop
};

class RobotFSM {
public:
    static constexpr uint8_t kSweepWaypointCount =
        static_cast<uint8_t>((2U * robot_cfg::SWEEP_ROW_COUNT) - 1U);

    RobotFSM(hal::IHardwareIO& io,
             motion::MotionPlanner& planner,
             ButtonManager& buttons,
             CleaningMotor& cleaning_motor);

    void begin();
    void update();

    RobotState state() const { return state_; }
    static const char* stateName(RobotState state);

    uint8_t sweepWaypointIndex() const { return sweep_idx_; }
    kinematics::Point2D sweepWaypoint(uint8_t index) const;

private:
    void buildBoustrophedonPlan();
    void transitionTo(RobotState next_state);
    void startAutoCleanCycle();
    void triggerEmergencyStop();
    void updateStatusIndicators();

    hal::IHardwareIO& io_;
    motion::MotionPlanner& planner_;
    ButtonManager& buttons_;
    CleaningMotor& cleaning_motor_;

    RobotState state_;
    kinematics::Point2D sweep_waypoints_[kSweepWaypointCount];
    uint8_t sweep_idx_;
    uint32_t last_blink_ms_;
    bool led_on_;
};

}  // namespace control
