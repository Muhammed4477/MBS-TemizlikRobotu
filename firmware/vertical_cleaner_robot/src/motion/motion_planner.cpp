#include "motion_planner.h"

#include <math.h>
#include <stdlib.h>
#include "../../config.h"

namespace motion {

MotionPlanner::MotionPlanner(hal::IHardwareIO& io,
                             Stepper28BYJ& left_motor,
                             Stepper28BYJ& right_motor)
    : io_(io),
      left_motor_(left_motor),
      right_motor_(right_motor),
      moving_(false),
      start_pos_{robot_cfg::HOME_X_CM, robot_cfg::HOME_Y_CM},
      current_pos_{robot_cfg::HOME_X_CM, robot_cfg::HOME_Y_CM},
      target_pos_{robot_cfg::HOME_X_CM, robot_cfg::HOME_Y_CM},
      total_segments_(0),
      current_segment_(0),
      seg_abs_left_(0),
      seg_abs_right_(0),
      seg_dir_left_(0),
      seg_dir_right_(0),
      seg_major_steps_(0),
      seg_step_idx_(0),
      seg_err_accum_(0),
      seg_left_is_major_(true),
      last_step_us_(0) {}

void MotionPlanner::begin(kinematics::Point2D home_position) {
    left_motor_.begin();
    right_motor_.begin();

    current_pos_ = kinematics::clampToWorkspace(home_position);
    start_pos_   = current_pos_;
    target_pos_  = current_pos_;
    moving_      = false;

    const kinematics::CableSteps home_steps = kinematics::positionToSteps(current_pos_);
    left_motor_.setCurrentSteps(home_steps.left);
    right_motor_.setCurrentSteps(home_steps.right);
    last_step_us_ = io_.microsNow();
}

void MotionPlanner::moveTo(kinematics::Point2D target) {
    const kinematics::Point2D clamped = kinematics::clampToWorkspace(target);
    start_pos_  = current_pos_;
    target_pos_ = clamped;

    const float dx = target_pos_.x_cm - start_pos_.x_cm;
    const float dy = target_pos_.y_cm - start_pos_.y_cm;
    const float dist_cm = sqrtf((dx * dx) + (dy * dy));

    if (dist_cm < 0.01f) {
        current_pos_ = target_pos_;
        moving_ = false;
        return;
    }

    const float raw_segments = ceilf(dist_cm / robot_cfg::INTERP_SEGMENT_CM);
    total_segments_  = (raw_segments < 1.0f) ? 1U : static_cast<uint16_t>(raw_segments);
    current_segment_ = 0;
    moving_          = true;
    last_step_us_    = io_.microsNow() - robot_cfg::STEP_INTERVAL_US;

    prepareNextSegment();
}

bool MotionPlanner::update() {
    if (!moving_) {
        return false;
    }

    const uint32_t now_us = io_.microsNow();
    if (static_cast<uint32_t>(now_us - last_step_us_) < robot_cfg::STEP_INTERVAL_US) {
        return true;
    }
    last_step_us_ = now_us;

    // Advance past any zero-step sub-segments immediately
    while (moving_ && (seg_step_idx_ >= seg_major_steps_)) {
        if (current_segment_ >= total_segments_) {
            current_pos_ = target_pos_;
            moving_ = false;
            return false;
        }
        prepareNextSegment();
    }

    if (!moving_) {
        return false;
    }

    // Execute one synchronized Bresenham/DDA tick
    if (seg_left_is_major_) {
        left_motor_.stepOnce(seg_dir_left_);
        seg_err_accum_ += seg_abs_right_;
        if ((seg_err_accum_ * 2) >= seg_abs_left_) {
            right_motor_.stepOnce(seg_dir_right_);
            seg_err_accum_ -= seg_abs_left_;
        }
    } else {
        right_motor_.stepOnce(seg_dir_right_);
        seg_err_accum_ += seg_abs_left_;
        if ((seg_err_accum_ * 2) >= seg_abs_right_) {
            left_motor_.stepOnce(seg_dir_left_);
            seg_err_accum_ -= seg_abs_right_;
        }
    }

    ++seg_step_idx_;

    if (seg_step_idx_ >= seg_major_steps_) {
        // Update tracked Cartesian coordinate at sub-segment completion
        const float ratio = static_cast<float>(current_segment_) /
                            static_cast<float>(total_segments_);
        current_pos_.x_cm = start_pos_.x_cm + (target_pos_.x_cm - start_pos_.x_cm) * ratio;
        current_pos_.y_cm = start_pos_.y_cm + (target_pos_.y_cm - start_pos_.y_cm) * ratio;

        if (current_segment_ >= total_segments_) {
            current_pos_ = target_pos_;
            moving_ = false;
            return false;
        }
    }

    return true;
}

void MotionPlanner::stopImmediately() {
    moving_ = false;
    total_segments_ = 0;
    current_segment_ = 0;
    seg_major_steps_ = 0;
    seg_step_idx_ = 0;

    // Recover exact Cartesian pose from actual motor step counts
    const kinematics::CableLengths live_lengths{
        kinematics::stepsToCm(left_motor_.currentSteps()),
        kinematics::stepsToCm(right_motor_.currentSteps())
    };
    current_pos_ = kinematics::clampToWorkspace(kinematics::forwardKinematics(live_lengths));
    target_pos_  = current_pos_;
}

void MotionPlanner::handleIdlePower() {
    if (!moving_ && robot_cfg::RELEASE_COILS_WHEN_IDLE) {
        left_motor_.release();
        right_motor_.release();
    }
}

void MotionPlanner::prepareNextSegment() {
    ++current_segment_;
    const float ratio = static_cast<float>(current_segment_) /
                        static_cast<float>(total_segments_);

    const kinematics::Point2D waypoint{
        start_pos_.x_cm + (target_pos_.x_cm - start_pos_.x_cm) * ratio,
        start_pos_.y_cm + (target_pos_.y_cm - start_pos_.y_cm) * ratio
    };

    loadSegmentSteps(kinematics::positionToSteps(waypoint));
}

void MotionPlanner::loadSegmentSteps(kinematics::CableSteps goal_steps) {
    const int32_t d_left  = goal_steps.left  - left_motor_.currentSteps();
    const int32_t d_right = goal_steps.right - right_motor_.currentSteps();

    seg_dir_left_  = (d_left  >= 0) ? 1 : -1;
    seg_dir_right_ = (d_right >= 0) ? 1 : -1;
    seg_abs_left_  = (d_left  >= 0) ? d_left  : -d_left;
    seg_abs_right_ = (d_right >= 0) ? d_right : -d_right;

    seg_left_is_major_ = (seg_abs_left_ >= seg_abs_right_);
    seg_major_steps_   = seg_left_is_major_ ? seg_abs_left_ : seg_abs_right_;
    seg_step_idx_      = 0;
    seg_err_accum_     = 0;
}

}  // namespace motion
