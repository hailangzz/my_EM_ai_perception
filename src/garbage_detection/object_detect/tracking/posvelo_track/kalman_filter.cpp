/************************************************
Copyright(C), 2020, PerceptIn
**************************************************/

// #include <glog/logging.h>

#include <frame.h>

#include <posvelo_track/kalman_filter.h>

// namespace piauto {
// namespace perception {

double KalmanFilter::q_matrix_ratio_ = 0.074; // apollo
// R covariance is usually set between 0.01 and 10 in practice
double KalmanFilter::r_matrix_ratio_ = 2.25; // 0.0225; // TODO: how much we trust the measurement?
double KalmanFilter::ax_variance_ = 0.0625;
double KalmanFilter::ay_variance_ = 0.0625;

KalmanFilter::KalmanFilter() { name_ = "KalmanFilter"; }

KalmanFilter::~KalmanFilter() {}

void KalmanFilter::Init(const Object& object) {
  belief_anchor_point_ = object.pos;

  // Notice: vision has no velocity measurement directly
//  if (piauto::perception::OBJECT_TYPE_PEDESTRIAN == object.type) {
//    belief_velocity_ = Eigen::Vector3d(0.83, 0.83, 0);  // 3km/h
//  } else if (piauto::perception::OBJECT_TYPE_CAR == object.type || piauto::perception::OBJECT_TYPE_BUS == object.type ||
//             piauto::perception::OBJECT_TYPE_TRUCK == object.type) {
//    belief_velocity_ = Eigen::Vector3d(5.55, 5.55, 0);  // 20km/h
//  } else {
//    // default
//    belief_velocity_ = Eigen::Vector3d(2.77, 2.77, 0);  // 10km/h
//  }
  belief_velocity_ = Eigen::Vector3d(0, 0, 0);

  a_matrix_.setIdentity();
  a_matrix_(0, 2) = 1.0;
  a_matrix_(1, 3) = 1.0;
//  std::cout << "kalman_debug init a_matrix\n" << a_matrix_ << std::endl;

  // initialize states to the states of the detected obstacle
  posteriori_state_(0) = belief_anchor_point_(0);
  posteriori_state_(1) = belief_anchor_point_(1);
  posteriori_state_(2) = belief_velocity_(0);
  posteriori_state_(3) = belief_velocity_(1);
  priori_state_ = posteriori_state_;
//  std::cout << "kalman_debug init priori_state_\n" << priori_state_ << std::endl;

  q_matrix_.setIdentity();
  q_matrix_ *= q_matrix_ratio_;
//  std::cout << "kalman_debug init q_matrix_\n" << q_matrix_ << std::endl;

  r_matrix_.setIdentity();
  //  r_matrix_.topLeftCorner(2, 2) = object.pos_uncertainty.topLeftCorner(2, 2) /*.cast<double>()*/;
  //  r_matrix_.block<2, 2>(2, 2) = object.velocity_uncertainty.topLeftCorner(2, 2) /*.cast<double>()*/;
  r_matrix_ *= r_matrix_ratio_;
//  std::cout << "kalman_debug init r_matrix_\n" << r_matrix_ << std::endl;

  p_matrix_.setIdentity();
  p_matrix_.topLeftCorner(2, 2) = object.pos_uncertainty.topLeftCorner(2, 2) /*.cast<double>()*/;
  p_matrix_.block<2, 2>(2, 2) = object.velocity_uncertainty.topLeftCorner(2, 2) /*.cast<double>()*/;
//  std::cout << "kalman_debug init p_matrix\n" << p_matrix_ << std::endl;

  //  h_matrix_.setIdentity();
  h_matrix_ = Eigen::MatrixXd::Zero(2, 4);
  h_matrix_(0, 0) = 1.0;
  h_matrix_(1, 1) = 1.0;
//  std::cout << "kalman_debug init h_matrix_\n" << h_matrix_ << std::endl;

  k_matrix_ = Eigen::MatrixXd::Zero(4, 2);
}

Eigen::VectorXd KalmanFilter::Predict(const double time_diff) {
  Eigen::VectorXd state;
  state.resize(4);
  state[0] = belief_anchor_point_[0] + belief_velocity_[0] * time_diff;
  state[1] = belief_anchor_point_[1] + belief_velocity_[1] * time_diff;
  state[2] = belief_velocity_[0];
  state[3] = belief_velocity_[1];
  return state;
}

Eigen::VectorXd KalmanFilter::UpdateWithObject(Object& new_object, double time_diff) {
  double dt = time_diff;
  double dt_2 = dt * dt;
  double dt_3 = dt_2 * dt;
  double dt_4 = dt_3 * dt;

  // predict
  // update matrix A with dt
  a_matrix_.setIdentity();
  a_matrix_(0, 2) = dt;
  a_matrix_(1, 3) = dt;

  // update matrix Q with dt
  q_matrix_(0, 0) = dt_4 / 4 * ax_variance_;
  q_matrix_(0, 2) = dt_3 / 2 * ax_variance_;
  q_matrix_(1, 1) = dt_4 / 4 * ay_variance_;
  q_matrix_(1, 3) = dt_3 / 2 * ay_variance_;
  q_matrix_(2, 0) = dt_3 / 2 * ax_variance_;
  q_matrix_(2, 2) = dt_2 * ax_variance_;
  q_matrix_(3, 1) = dt_3 / 2 * ay_variance_;
  q_matrix_(3, 3) = dt_2 * ay_variance_;

  // predict main
  priori_state_ = a_matrix_ * posteriori_state_;
  p_matrix_ = ((a_matrix_ * p_matrix_) * a_matrix_.transpose()) + q_matrix_;
  belief_anchor_point_ = new_object.pos;
  belief_velocity_ = new_object.velocity;

  Eigen::Vector2d measurement;
  measurement(0) = belief_anchor_point_(0);
  measurement(1) = belief_anchor_point_(1);
  //  measurement(2) = belief_velocity_(0); // the velocity is not a measurement in visual algorithm
  //  measurement(3) = belief_velocity_(1);

  //  r_matrix_.setIdentity();
  //  r_matrix_.topLeftCorner(2, 2) = new_object.pos_uncertainty.topLeftCorner(2, 2).cast<double>();
  //  r_matrix_.block<2, 2>(2, 2) = new_object.velocity_uncertainty.topLeftCorner(2, 2).cast<double>();

  k_matrix_ = p_matrix_ * h_matrix_.transpose() * (h_matrix_ * p_matrix_ * h_matrix_.transpose() + r_matrix_).inverse();

  //  Eigen::Vector4d predict_measurement(priori_state_(0), priori_state_(1), priori_state_(2), priori_state_(3));
  Eigen::Vector2d predict_measurement(priori_state_(0), priori_state_(1));

  posteriori_state_ = priori_state_ + k_matrix_ * (measurement - predict_measurement);
  p_matrix_ = (Eigen::Matrix4d::Identity() - k_matrix_ * h_matrix_) * p_matrix_ *
                  (Eigen::Matrix4d::Identity() - k_matrix_ * h_matrix_).transpose() +
              k_matrix_ * r_matrix_ * k_matrix_.transpose();

  belief_anchor_point_(0) = posteriori_state_(0);
  belief_anchor_point_(1) = posteriori_state_(1);
  belief_velocity_(0) = posteriori_state_(2);
  belief_velocity_(1) = posteriori_state_(3);
  Eigen::VectorXd state;
  state.resize(4);
  state[0] = belief_anchor_point_[0];
  state[1] = belief_anchor_point_[1];
  state[2] = belief_velocity_[0];
  state[3] = belief_velocity_[1];
  return state;
}

void KalmanFilter::GetState(Eigen::Vector3d* anchor_point, Eigen::Vector3d* velocity) {
  if (anchor_point == nullptr) {
    std::cout<< "ERROR:" << "anchor_point is not available" << std::endl;
    return;
  }
  if (velocity == nullptr) {
    std::cout<< "ERROR:" << "velocity is not available" << std::endl;
    return;
  }

  *anchor_point = belief_anchor_point_;
  *velocity = belief_velocity_;
}

//}  // namespace perception
//}  // namespace piauto