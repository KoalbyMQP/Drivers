#include "InverseKinematics.h"

namespace RobotKinematics {

bool inverse(const Pose& targetPose,
             const float* seedJointAnglesDeg,
             size_t jointCount,
             float* jointAnglesDeg) {
  // TODO: Validate the target, seed configuration, and output buffer.
  // TODO: Select and implement a solver for the target robot chain.
  // TODO: Check joint limits and report whether a valid solution was found.
  (void)targetPose;
  (void)seedJointAnglesDeg;
  (void)jointCount;
  (void)jointAnglesDeg;
  return false;
}

}  // namespace RobotKinematics
