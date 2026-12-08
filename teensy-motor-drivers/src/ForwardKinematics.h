#pragma once

#include <stddef.h>
#include "RobotKinematics.h"

namespace RobotKinematics {

// Joint angles are in degrees; position coordinates use the robot model's length unit.
// Returns true when the pose was computed successfully.
bool forward(const float* jointAnglesDeg, size_t jointCount, Pose& endEffectorPose);

}  // namespace RobotKinematics
