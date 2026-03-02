/************************************************
Copyright(C), 2020, PerceptIn
**************************************************/

#pragma once

#define M_PI 3.14159265358979323846
#include <Eigen/Dense>
#include <cmath>

/*
 *  @brief Create a skew-symmetric matrix from a 3-element vector.
 *  @note Performs the operation:
 *  w   ->  [  0 -w3  w2]
 *          [ w3   0 -w1]
 *          [-w2  w1   0]
 */
inline Eigen::Matrix3d skewSymmetric(const Eigen::Vector3d& w) {
  Eigen::Matrix3d w_hat;
  w_hat(0, 0) = 0;
  w_hat(0, 1) = -w(2);
  w_hat(0, 2) = w(1);
  w_hat(1, 0) = w(2);
  w_hat(1, 1) = 0;
  w_hat(1, 2) = -w(0);
  w_hat(2, 0) = -w(1);
  w_hat(2, 1) = w(0);
  w_hat(2, 2) = 0;
  return w_hat;
}

/*
 * @brief Normalize the given quaternion to unit quaternion.
 */
inline void quaternionNormalize(Eigen::Vector4d& q) {
  double norm = q.norm();
  q = q / norm;
  return;
}

inline Eigen::Vector4d quaternionInverse(const Eigen::Vector4d& q) {
  Eigen::Vector4d q_inv;
  q_inv(0) = -q(0);
  q_inv(1) = -q(1);
  q_inv(2) = -q(2);
  q_inv(3) = q(3);
  return q_inv;
}

/*
 * @brief Perform q1 * q2
 */
inline Eigen::Vector4d quaternionMultiplication(const Eigen::Vector4d& q1, const Eigen::Vector4d& q2) {
  Eigen::Matrix4d L;
  L(0, 0) = q1(3);
  L(0, 1) = q1(2);
  L(0, 2) = -q1(1);
  L(0, 3) = q1(0);
  L(1, 0) = -q1(2);
  L(1, 1) = q1(3);
  L(1, 2) = q1(0);
  L(1, 3) = q1(1);
  L(2, 0) = q1(1);
  L(2, 1) = -q1(0);
  L(2, 2) = q1(3);
  L(2, 3) = q1(2);
  L(3, 0) = -q1(0);
  L(3, 1) = -q1(1);
  L(3, 2) = -q1(2);
  L(3, 3) = q1(3);

  Eigen::Vector4d q = L * q2;
  quaternionNormalize(q);
  return q;
}

/*
 * @brief Convert the vector part of a quaternion to a
 *    full quaternion.
 * @note This function is useful to convert delta quaternion
 *    which is usually a 3x1 vector to a full quaternion.
 *    For more details, check Section 3.2 "Kalman Filter Update" in
 *    "Indirect Kalman Filter for 3D Attitude Estimation:
 *    A Tutorial for quaternion Algebra".
 */
inline Eigen::Vector4d smallAngleQuaternion(const Eigen::Vector3d& dtheta) {
  Eigen::Vector3d dq = dtheta / 2.0;
  Eigen::Vector4d q;
  double dq_square_norm = dq.squaredNorm();

  if (dq_square_norm <= 1) {
    q.head<3>() = dq;
    q(3) = std::sqrt(1 - dq_square_norm);
  } else {
    q.head<3>() = dq;
    q(3) = 1;
    q = q / std::sqrt(1 + dq_square_norm);
  }

  return q;
}

/*
 * @brief Convert a quaternion to the corresponding rotation matrix
 * @note Pay attention to the convention used. The function follows the
 *    conversion in "Indirect Kalman Filter for 3D Attitude Estimation:
 *    A Tutorial for Quaternion Algebra", Equation (78).
 *
 *    The input quaternion should be in the form
 *      [q1, q2, q3, q4(scalar)]^T
 */
inline Eigen::Matrix3d quaternionToRotation(const Eigen::Vector4d& q) {
  const Eigen::Vector3d& q_vec = q.block(0, 0, 3, 1);
  const double& q4 = q(3);
  Eigen::Matrix3d R =
      (2 * q4 * q4 - 1) * Eigen::Matrix3d::Identity() - 2 * q4 * skewSymmetric(q_vec) + 2 * q_vec * q_vec.transpose();
  // TODO: Is it necessary to use the approximation equation
  //    (Equation (87)) when the rotation angle is small?
  return R;
}

/*
 * @brief Convert a rotation matrix to a quaternion.
 * @note Pay attention to the convention used. The function follows the
 *    conversion in "Indirect Kalman Filter for 3D Attitude Estimation:
 *    A Tutorial for Quaternion Algebra", Equation (78).
 *
 *    The input quaternion should be in the form
 *      [q1, q2, q3, q4(scalar)]^T
 */
inline Eigen::Vector4d rotationToQuaternion(const Eigen::Matrix3d& R) {
  Eigen::Vector4d score;
  score(0) = R(0, 0);
  score(1) = R(1, 1);
  score(2) = R(2, 2);
  score(3) = R.trace();

  int max_row = 0, max_col = 0;
  score.maxCoeff(&max_row, &max_col);

  Eigen::Vector4d q = Eigen::Vector4d::Zero();
  if (max_row == 0) {
    q(0) = std::sqrt(1 + 2 * R(0, 0) - R.trace()) / 2.0;
    q(1) = (R(0, 1) + R(1, 0)) / (4 * q(0));
    q(2) = (R(0, 2) + R(2, 0)) / (4 * q(0));
    q(3) = (R(1, 2) - R(2, 1)) / (4 * q(0));
  } else if (max_row == 1) {
    q(1) = std::sqrt(1 + 2 * R(1, 1) - R.trace()) / 2.0;
    q(0) = (R(0, 1) + R(1, 0)) / (4 * q(1));
    q(2) = (R(1, 2) + R(2, 1)) / (4 * q(1));
    q(3) = (R(2, 0) - R(0, 2)) / (4 * q(1));
  } else if (max_row == 2) {
    q(2) = std::sqrt(1 + 2 * R(2, 2) - R.trace()) / 2.0;
    q(0) = (R(0, 2) + R(2, 0)) / (4 * q(2));
    q(1) = (R(1, 2) + R(2, 1)) / (4 * q(2));
    q(3) = (R(0, 1) - R(1, 0)) / (4 * q(2));
  } else {
    q(3) = std::sqrt(1 + R.trace()) / 2.0;
    q(0) = (R(1, 2) - R(2, 1)) / (4 * q(3));
    q(1) = (R(2, 0) - R(0, 2)) / (4 * q(3));
    q(2) = (R(0, 1) - R(1, 0)) / (4 * q(3));
  }

  if (q(3) < 0) q = -q;
  quaternionNormalize(q);
  return q;
}

inline Eigen::Matrix4d Qleft(const Eigen::Vector4d& q) {
  Eigen::Matrix4d L;
  L(0, 0) = q(3);
  L(0, 1) = q(2);
  L(0, 2) = -q(1);
  L(0, 3) = q(0);
  L(1, 0) = -q(2);
  L(1, 1) = q(3);
  L(1, 2) = q(0);
  L(1, 3) = q(1);
  L(2, 0) = q(1);
  L(2, 1) = -q(0);
  L(2, 2) = q(3);
  L(2, 3) = q(2);
  L(3, 0) = -q(0);
  L(3, 1) = -q(1);
  L(3, 2) = -q(2);
  L(3, 3) = q(3);
  return L;
}

inline Eigen::Matrix4d Qright(const Eigen::Vector4d& p) {
  Eigen::Matrix4d R;
  R(0, 0) = p(3);
  R(0, 1) = -p(2);
  R(0, 2) = p(1);
  R(0, 3) = p(0);
  R(1, 0) = p(2);
  R(1, 1) = p(3);
  R(1, 2) = -p(0);
  R(1, 3) = p(1);
  R(2, 0) = -p(1);
  R(2, 1) = p(0);
  R(2, 2) = p(3);
  R(2, 3) = p(2);
  R(3, 0) = -p(0);
  R(3, 1) = -p(1);
  R(3, 2) = -p(2);
  R(3, 3) = p(3);
  return R;
}

inline Eigen::Vector4d EulerAnglesToQuaternion(double yaw, double pitch, double roll)  // yaw (Z), pitch (Y), roll (X)
{
  // Abbreviations for the various angular functions
  double cy = cos(yaw * 0.5);
  double sy = sin(yaw * 0.5);
  double cp = cos(pitch * 0.5);
  double sp = sin(pitch * 0.5);
  double cr = cos(roll * 0.5);
  double sr = sin(roll * 0.5);

  Eigen::Vector4d q;
  q.w() = cy * cp * cr + sy * sp * sr;
  q.x() = cy * cp * sr - sy * sp * cr;
  q.y() = sy * cp * sr + cy * sp * cr;
  q.z() = sy * cp * cr - cy * sp * sr;

  return q;
}

struct EulerAngles {
  double roll, pitch, yaw;
};

inline EulerAngles QuaternionToEulerAngles(Eigen::Vector4d q) {
  EulerAngles angles;

  // roll (x-axis rotation)
  double sinr_cosp = +2.0 * (q.w() * q.x() + q.y() * q.z());
  double cosr_cosp = +1.0 - 2.0 * (q.x() * q.x() + q.y() * q.y());
  angles.roll = atan2(sinr_cosp, cosr_cosp);

  // pitch (y-axis rotation)
  double sinp = +2.0 * (q.w() * q.y() - q.z() * q.x());
  if (fabs(sinp) >= 1)
    angles.pitch = copysign(M_PI / 2, sinp);  // use 90 degrees if out of range
  else
    angles.pitch = asin(sinp);

  // yaw (z-axis rotation)
  double siny_cosp = +2.0 * (q.w() * q.z() + q.x() * q.y());
  double cosy_cosp = +1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z());
  angles.yaw = atan2(siny_cosp, cosy_cosp);

  return angles;
}

inline EulerAngles RotationToToEulerAngles(const Eigen::Matrix3d& R) {
  return QuaternionToEulerAngles(rotationToQuaternion(R));
}

/*
 * @brief extract yaw from quaternion returns radians
 * NOTE: https://en.wikipedia.org/wiki/Conversion_between_quaternions_and_Euler_angles
 */
inline double quaternionToYaw(const Eigen::Vector4d& q) {
  double siny = +2.0 * (q.w() * q.z() + q.x() * q.y());
  double cosy = +1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z());
  double yaw = atan2(siny, cosy);  //*(180.0/M_PI);
  // LOG(INFO) << "*** DEBUG-Fusion quaternionToYaw yaw " << yaw;
  return yaw;
}

inline double rotationToYawRadians(const Eigen::Matrix3d& R) {
  double yaw_radians = quaternionToYaw(rotationToQuaternion(R));
  return yaw_radians;
}

/*
 * @brief coordinate transformation from VIO to UTM system
 * NOTE: theta is the angle from vio system to UTM system, counter-clockwise direction
 *       for details, search "Coordinate Transformation of Vector Components"
 */
inline void transformCoord(const double xvio, const double yvio, const double theta, double& x, double& y) {
  x = cos(theta * M_PI / 180.0) * xvio + sin(theta * M_PI / 180.0) * yvio;
  y = -sin(theta * M_PI / 180.0) * xvio + cos(theta * M_PI / 180.0) * yvio;
  LOG(INFO) << "*** DEBUG-Fusion transformCoord xvio " << xvio << " yvio " << yvio << " theta " << theta << " x " << x
            << " y " << y;
}

inline double radians2degree(double val) { return val / 3.14159265358 * 180.0; }

inline double degree2radians(double val) { return val / 180.0 * 3.14159265358; }

inline double eular_angle_diff(const double a, const double b) {
  // a,b \in [-pi, pi]
  double diff;
  if (a * b >= 0) {
    diff = fabs(a - b);
  } else {
    double plus_value, minus_value;
    plus_value = a > 0 ? a : b;
    minus_value = a < 0 ? a : b;
    diff = std::fabs(std::min(plus_value - minus_value, minus_value + 2 * 3.1415926 - plus_value));
  }
  return diff;
}

template <typename T>
inline T NormalizeAngle(const T& angle_degrees) {
  if (angle_degrees > T(180.0))
    return angle_degrees - T(360.0);
  else if (angle_degrees < T(-180.0))
    return angle_degrees + T(360.0);
  else
    return angle_degrees;
};

template <typename T>
inline T NormalizeRadius(const T& angle_radius) {
  if (angle_radius > T(M_PI))
    return angle_radius - T(2 * (M_PI));
  else if (angle_radius < T(-(M_PI)))
    return angle_radius + T(2 * (M_PI));
  else
    return angle_radius;
};

template <typename Type>
Type wrap_pi(Type x) {
  while (x >= Type(M_PI)) {
    x -= Type(2.0 * M_PI);
  }

  while (x < Type(-M_PI)) {
    x += Type(2.0 * M_PI);
  }
  return x;
}

inline double yaw2heading(const double& yaw_degree) {
  return yaw_degree < 0 ? yaw_degree + 360.0 : yaw_degree;  // flip to [0, 360]
}

inline double heading2yaw(const double& heading_degree) {
  return (heading_degree > 180.0) ? (heading_degree - 360.0) : (heading_degree);  // flip to [-180, 180]
}

inline double HeadingGPSbodyToAntenna(const double& heading_degree, const double& degree_gps_car) {
  // convert gpsbody heading to antenna heading
  return fmod(heading_degree + degree_gps_car, 360.0);
}
inline double HeadingAntennaToGPSbody(const double& baseline_heading, const double& degree_gps_car) {
  // convert antenna heading to gpsbody heading
  return fmod(baseline_heading - degree_gps_car + 360.0, 360.0);  // for pod car
}