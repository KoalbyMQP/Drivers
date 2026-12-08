#pragma once

namespace RobotKinematics {

// Shared kinematics data types. Position units must be consistent with the robot model.
struct Vector3 {
  float x;
  float y;
  float z;
};

struct Pose {
  Vector3 position;
  Vector3 orientationDeg;
};

struct Twist {
  Vector3 linear;
  Vector3 angularDegPerSec;
};

}  // namespace RobotKinematics
