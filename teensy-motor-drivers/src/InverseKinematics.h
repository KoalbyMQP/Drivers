#pragma once

#include <stddef.h>
#include "RobotKinematics.h"

namespace RobotKinematics {

// Joint angles are in degrees; input and output arrays contain jointCount elements.
// seedJointAnglesDeg selects a starting configuration for the solver.
// Returns true when a solution was found.
bool inverse(const Pose& targetPose,
             const float* seedJointAnglesDeg,
             size_t jointCount,
             float* jointAnglesDeg);

}  // namespace RobotKinematics
