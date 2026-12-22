#include "kinematics.h"

#include <math.h>
#include "../../config.h"

namespace kinematics {

namespace {

float clampFloat(float value, float min_val, float max_val) {
    if (value < min_val) {
        return min_val;
    }
    if (value > max_val) {
        return max_val;
    }
    return value;
}

}  // namespace

Point2D clampToWorkspace(Point2D target) {
    return Point2D{
        clampFloat(target.x_cm, robot_cfg::WORKSPACE_X_MIN_CM, robot_cfg::WORKSPACE_X_MAX_CM),
        clampFloat(target.y_cm, robot_cfg::WORKSPACE_Y_MIN_CM, robot_cfg::WORKSPACE_Y_MAX_CM)
    };
}

bool isWithinWorkspace(Point2D point) {
    return (point.x_cm >= robot_cfg::WORKSPACE_X_MIN_CM) &&
           (point.x_cm <= robot_cfg::WORKSPACE_X_MAX_CM) &&
           (point.y_cm >= robot_cfg::WORKSPACE_Y_MIN_CM) &&
           (point.y_cm <= robot_cfg::WORKSPACE_Y_MAX_CM);
}

CableLengths inverseKinematics(Point2D center) {
    const Point2D safe = clampToWorkspace(center);

    // Left spool exit connects to top-left anchor B = (0, BOARD_HEIGHT_CM)
    const float left_dx = safe.x_cm - robot_cfg::SPOOL_OFFSET_X_CM;
    const float left_dy = robot_cfg::BOARD_HEIGHT_CM - (safe.y_cm + robot_cfg::SPOOL_OFFSET_Y_CM);

    // Right spool exit connects to top-right anchor A = (BOARD_WIDTH_CM, BOARD_HEIGHT_CM)
    const float right_dx = robot_cfg::BOARD_WIDTH_CM - (safe.x_cm + robot_cfg::SPOOL_OFFSET_X_CM);
    const float right_dy = left_dy;

    CableLengths result{};
    result.left_cm  = sqrtf((left_dx * left_dx) + (left_dy * left_dy));
    result.right_cm = sqrtf((right_dx * right_dx) + (right_dy * right_dy));
    return result;
}

int32_t cmToSteps(float length_cm) {
    return static_cast<int32_t>(lroundf(length_cm * robot_cfg::STEPS_PER_CM));
}

float stepsToCm(int32_t steps) {
    return static_cast<float>(steps) / robot_cfg::STEPS_PER_CM;
}

CableSteps positionToSteps(Point2D center) {
    const CableLengths lengths = inverseKinematics(center);
    return CableSteps{
        cmToSteps(lengths.left_cm),
        cmToSteps(lengths.right_cm)
    };
}

Point2D forwardKinematics(CableLengths lengths) {
    // Effective horizontal distance between the two spool exit points when
    // projected onto the anchor baseline.
    const float w_eff = robot_cfg::BOARD_WIDTH_CM - (2.0f * robot_cfg::SPOOL_OFFSET_X_CM);
    const float h_eff = robot_cfg::BOARD_HEIGHT_CM - robot_cfg::SPOOL_OFFSET_Y_CM;

    const float l1_sq = lengths.left_cm * lengths.left_cm;
    const float l2_sq = lengths.right_cm * lengths.right_cm;

    const float u = (l1_sq - l2_sq + (w_eff * w_eff)) / (2.0f * w_eff);
    float v_sq = l1_sq - (u * u);
    if (v_sq < 0.0f) {
        v_sq = 0.0f;
    }
    const float v = sqrtf(v_sq);

    return Point2D{
        u + robot_cfg::SPOOL_OFFSET_X_CM,
        h_eff - v
    };
}

}  // namespace kinematics
