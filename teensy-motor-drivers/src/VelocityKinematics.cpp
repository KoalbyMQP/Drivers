#include "VelocityKinematics.h"

#include <math.h>
#include "ForwardKinematics.h"

namespace RobotKinematics {

namespace {

// Largest chain supported (static buffers, no heap use on the Teensy).
constexpr size_t kMaxJoints = 8;
constexpr size_t kTwistDim = 6;

// Finite-difference step used to build the Jacobian numerically (degrees).
constexpr float kJacobianStepDeg = 0.1f;

// Damping for the damped-least-squares inverse; keeps joint velocities bounded
// near singular configurations. Units match the Jacobian (length/deg, deg/deg).
constexpr float kDamping = 0.05f;

// Wrap an angle difference into [-180, 180) degrees.
float wrapDeg(float a) {
  while (a >= 180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

bool validInputs(const float* q, size_t n) {
  if (q == nullptr || n == 0 || n > kMaxJoints) return false;
  for (size_t i = 0; i < n; i++) {
    if (!isfinite(q[i])) return false;
  }
  return true;
}

// Fill out[0..5] with (pose b - pose a): linear deltas, then wrapped orientation deltas.
void poseDelta(const Pose& a, const Pose& b, float* out) {
  out[0] = b.position.x - a.position.x;
  out[1] = b.position.y - a.position.y;
  out[2] = b.position.z - a.position.z;
  out[3] = wrapDeg(b.orientationDeg.x - a.orientationDeg.x);
  out[4] = wrapDeg(b.orientationDeg.y - a.orientationDeg.y);
  out[5] = wrapDeg(b.orientationDeg.z - a.orientationDeg.z);
}

// Numerical 6xN Jacobian of forward() at q, by central differences.
// J[row][col]: row = twist component, col = joint. Units per degree of joint motion.
bool computeJacobian(const float* q, size_t n, float J[kTwistDim][kMaxJoints]) {
  float qWork[kMaxJoints];
  for (size_t i = 0; i < n; i++) qWork[i] = q[i];

  for (size_t j = 0; j < n; j++) {
    Pose plus, minus;
    qWork[j] = q[j] + kJacobianStepDeg;
    if (!forward(qWork, n, plus)) return false;
    qWork[j] = q[j] - kJacobianStepDeg;
    if (!forward(qWork, n, minus)) return false;
    qWork[j] = q[j];

    float d[kTwistDim];
    poseDelta(minus, plus, d);
    for (size_t r = 0; r < kTwistDim; r++) {
      J[r][j] = d[r] / (2.0f * kJacobianStepDeg);
    }
  }
  return true;
}

// Solve A x = b in place for a 6x6 system (Gaussian elimination, partial pivoting).
bool solve6(float A[kTwistDim][kTwistDim], float b[kTwistDim]) {
  for (size_t c = 0; c < kTwistDim; c++) {
    size_t pivot = c;
    for (size_t r = c + 1; r < kTwistDim; r++) {
      if (fabsf(A[r][c]) > fabsf(A[pivot][c])) pivot = r;
    }
    if (fabsf(A[pivot][c]) < 1e-9f) return false;
    if (pivot != c) {
      for (size_t k = 0; k < kTwistDim; k++) {
        float t = A[c][k]; A[c][k] = A[pivot][k]; A[pivot][k] = t;
      }
      float t = b[c]; b[c] = b[pivot]; b[pivot] = t;
    }
    for (size_t r = c + 1; r < kTwistDim; r++) {
      float f = A[r][c] / A[c][c];
      for (size_t k = c; k < kTwistDim; k++) A[r][k] -= f * A[c][k];
      b[r] -= f * b[c];
    }
  }
  for (int c = kTwistDim - 1; c >= 0; c--) {
    float s = b[c];
    for (size_t k = c + 1; k < kTwistDim; k++) s -= A[c][k] * b[k];
    b[c] = s / A[c][c];
  }
  return true;
}

}  // namespace

bool velocityForward(const float* jointAnglesDeg, const float* jointVelocitiesDegPerSec, size_t jointCount, Twist& endEffectorVelocity) {

  if (!validInputs(jointAnglesDeg, jointCount) || !validInputs(jointVelocitiesDegPerSec, jointCount)) {
    return false;
  }

  float J[kTwistDim][kMaxJoints];
  if (!computeJacobian(jointAnglesDeg, jointCount, J)) {
    return false;
  }

  // twist = J * qdot
  float v[kTwistDim] = {0};
  for (size_t r = 0; r < kTwistDim; r++) {
    for (size_t j = 0; j < jointCount; j++) {
      v[r] += J[r][j] * jointVelocitiesDegPerSec[j];
    }
  }

  endEffectorVelocity.linear = {v[0], v[1], v[2]};
  endEffectorVelocity.angularDegPerSec = {v[3], v[4], v[5]};
  return true;
}

bool velocityInverse(const float* jointAnglesDeg, size_t jointCount, const Twist& endEffectorVelocity, float* jointVelocitiesDegPerSec) {
  if (!validInputs(jointAnglesDeg, jointCount) || jointVelocitiesDegPerSec == nullptr) {
    return false;
  }

  float v[kTwistDim] = {
    endEffectorVelocity.linear.x, endEffectorVelocity.linear.y, endEffectorVelocity.linear.z,
    endEffectorVelocity.angularDegPerSec.x, endEffectorVelocity.angularDegPerSec.y,
    endEffectorVelocity.angularDegPerSec.z,
  };
  for (size_t r = 0; r < kTwistDim; r++) {
    if (!isfinite(v[r])) return false;
  }

  float J[kTwistDim][kMaxJoints];
  if (!computeJacobian(jointAnglesDeg, jointCount, J)) return false;

  // Damped least squares: qdot = J^T (J J^T + lambda^2 I)^-1 v
  // Works for chains with fewer than 6 joints and stays bounded near singularities.
  float A[kTwistDim][kTwistDim];
  for (size_t r = 0; r < kTwistDim; r++) {
    for (size_t c = 0; c < kTwistDim; c++) {
      float s = 0.0f;
      for (size_t j = 0; j < jointCount; j++) s += J[r][j] * J[c][j];
      A[r][c] = s + (r == c ? kDamping * kDamping : 0.0f);
    }
  }

  for (size_t j = 0; j < jointCount; j++) {
    float s = 0.0f;
    for (size_t r = 0; r < kTwistDim; r++) s += J[r][j] * v[r];
    if (!isfinite(s)) return false;
    jointVelocitiesDegPerSec[j] = s;
  }
  return true;
}

} 
