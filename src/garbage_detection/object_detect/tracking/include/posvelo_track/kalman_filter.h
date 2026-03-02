/************************************************
Copyright(C), 2020, PerceptIn
**************************************************/

#pragma once

#include <posvelo_track/base_filter.h>

// namespace piauto {
// namespace perception {

class KalmanFilter : public BaseFilter {
 public:
  KalmanFilter();
  ~KalmanFilter();
  void Init(const Object& object) override;
  Eigen::VectorXd Predict(const double time_diff) override;
  Eigen::VectorXd UpdateWithObject(Object& new_object, double time_diff) override;
  void GetState(Eigen::Vector3d* anchor_point, Eigen::Vector3d* velocity);
  Eigen::Matrix4d GetCovarianceMatrix() override { return p_matrix_; }
  static void SetQMatrixRatio(double q_matrix_ratio) { q_matrix_ratio_ = q_matrix_ratio; }

 private:
  Eigen::Vector3d belief_anchor_point_;
  Eigen::Vector3d belief_velocity_;
  Eigen::Vector4d priori_state_;
  Eigen::Vector4d posteriori_state_;
  Eigen::Matrix4d p_matrix_;
  // the state-transition matrix
  Eigen::Matrix4d a_matrix_;
  // the observation mode
  //  Eigen::Matrix4d h_matrix_;
  Eigen::MatrixXd h_matrix_;
  // the covariance of the process noise
  Eigen::Matrix4d q_matrix_;
  //  the covariance of the observation noise
  Eigen::Matrix2d r_matrix_;
  // Optimal Kalman gain
  Eigen::MatrixXd k_matrix_;
  static double q_matrix_ratio_;
  static double r_matrix_ratio_;
  static double ax_variance_;
  static double ay_variance_;
};

//}  // namespace perception
//}  // namespace piauto
