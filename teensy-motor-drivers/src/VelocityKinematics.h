#pragma once

#include <stddef.h>
#include "RobotKinematics.h"

namespace RobotKinematics {

// Joint positions are in degrees and joint velocities in degrees per second.
// Linear velocity uses the robot model's length unit per second.
// The Jacobian is computed numerically from forward(), so these return false until
// forward() is implemented for the chain. Angular components are rates of the
// Pose::orientationDeg Euler angles (not a body angular velocity vector).
// Returns true when the end-effector velocity was computed successfully.
bool velocityForward(const float* jointAnglesDeg, const float* jointVelocitiesDegPerSec, size_t jointCount, Twist& endEffectorVelocity);

// Returns true when a joint-velocity solution was computed successfully.
bool velocityInverse(const float* jointAnglesDeg, size_t jointCount, const Twist& endEffectorVelocity, float* jointVelocitiesDegPerSec);}
