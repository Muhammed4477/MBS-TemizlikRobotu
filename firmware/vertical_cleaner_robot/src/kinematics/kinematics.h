#pragma once

#include <stdint.h>

/**
 * @file kinematics.h
 * @brief 2D dual-cable (polargraph / V-plotter) inverse & forward kinematics
 *        with workspace boundary clamping for the 100 cm x 50 cm board.
 */

namespace kinematics {

struct Point2D {
    float x_cm;
    float y_cm;
};

struct CableLengths {
    float left_cm;   // Distance from anchor B (0, H) to left spool exit
    float right_cm;  // Distance from anchor A (W, H) to right spool exit
};

struct CableSteps {
    int32_t left;
    int32_t right;
};

/**
 * @brief Clamps a requested Cartesian coordinate to the safe workspace bounds.
 *        Guarantees the robot never attempts to travel outside the board.
 */
Point2D clampToWorkspace(Point2D target);

/**
 * @brief Returns true if the coordinate lies within the safe workspace bounds.
 */
bool isWithinWorkspace(Point2D point);

/**
 * @brief Inverse Kinematics (IK): Cartesian center (x, y) -> cable lengths (cm).
 *        Automatically clamps the input to safe workspace bounds.
 */
CableLengths inverseKinematics(Point2D center);

/**
 * @brief Inverse Kinematics directly to absolute motor step counts.
 */
CableSteps positionToSteps(Point2D center);

/**
 * @brief Forward Kinematics (FK): cable lengths (cm) -> Cartesian center (x, y).
 *        Useful for closed-loop validation, telemetry, and unit tests.
 */
Point2D forwardKinematics(CableLengths lengths);

/**
 * @brief Converts a cable length (cm) to integer half-step counts.
 */
int32_t cmToSteps(float length_cm);

/**
 * @brief Converts integer half-step counts back to cable length (cm).
 */
float stepsToCm(int32_t steps);

}  // namespace kinematics
