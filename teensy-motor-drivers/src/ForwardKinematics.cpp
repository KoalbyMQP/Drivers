#include "ForwardKinematics.h"

namespace RobotKinematics {

bool forward(const float* jointAnglesDeg,
             size_t jointCount,
             Pose& endEffectorPose) {
  // TODO: Validate the joint input and count against the selected robot chain.
  // TODO: Compose the joint transforms using the robot's link dimensions and offsets.
  // TODO: Convert the resulting transform into endEffectorPose.
  (void)jointAnglesDeg;
  (void)jointCount;
  (void)endEffectorPose;
  return false;
}

}  // namespace RobotKinematics
