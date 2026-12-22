#pragma once

#include <stdint.h>
#include "../hal/hardware_io.h"
#include "../kinematics/kinematics.h"
#include "stepper_28byj.h"

/**
 * @file motion_planner.h
 * @brief Non-blocking Cartesian trajectory interpolator with synchronized
 *        dual-cable Bresenham/DDA stepping.
 *
 * Because cable lengths vary nonlinearly with (x, y), each straight Cartesian
 * move is subdivided into short micro-segments (INTERP_SEGMENT_CM) and executed
 * with synchronized stepping so the robot tracks linear paths without sagging.
 */

namespace motion {

class MotionPlanner {
public:
    MotionPlanner(hal::IHardwareIO& io,
                  Stepper28BYJ& left_motor,
                  Stepper28BYJ& right_motor);

    /**
     * @brief Initializes motor drivers and sets the logical startup reference
     *        position (typically board center HOME = (50, 25)).
     */
    void begin(kinematics::Point2D home_position);

    /**
     * @brief Commands a non-blocking straight-line move to target (cm).
     *        Target coordinates are automatically clamped to safe workspace bounds.
     */
    void moveTo(kinematics::Point2D target);

    /**
     * @brief Periodic non-blocking tick; call as frequently as possible in loop().
     * @return true while a move is still in progress, false when idle/arrived.
     */
    bool update();

    /**
     * @brief Immediately halts motion and recalculates current Cartesian position
     *        from live motor step counters via forward kinematics.
     */
    void stopImmediately();

    /**
     * @brief Releases stepper coils if RELEASE_COILS_WHEN_IDLE is enabled.
     */
    void handleIdlePower();

    bool isMoving() const { return moving_; }
    kinematics::Point2D currentPosition() const { return current_pos_; }
    kinematics::Point2D targetPosition() const { return target_pos_; }

private:
    void prepareNextSegment();
    void loadSegmentSteps(kinematics::CableSteps goal_steps);

    hal::IHardwareIO& io_;
    Stepper28BYJ& left_motor_;
    Stepper28BYJ& right_motor_;

    bool moving_;
    kinematics::Point2D start_pos_;
    kinematics::Point2D current_pos_;
    kinematics::Point2D target_pos_;

    uint16_t total_segments_;
    uint16_t current_segment_;

    // Active sub-segment Bresenham/DDA state
    int32_t seg_abs_left_;
    int32_t seg_abs_right_;
    int8_t  seg_dir_left_;
    int8_t  seg_dir_right_;
    int32_t seg_major_steps_;
    int32_t seg_step_idx_;
    int32_t seg_err_accum_;
    bool    seg_left_is_major_;

    uint32_t last_step_us_;
};

}  // namespace motion
