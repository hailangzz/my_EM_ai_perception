/************************************************
Copyright(C), 2020, PerceptIn
**************************************************/

#include <posvelo_track/kalman_filter.h>
#include <posvelo_track/posvelo_track.h>

//namespace piauto {
//namespace perception {

bool PosVeloTrack::use_filter_ = true;
std::string PosVeloTrack::chosen_filter_ = "KF";

PosVeloTrack::PosVeloTrack(const Object& obs, const double timestamp) {
  timestamp_ = timestamp;
  tracked_times_ = 1;
  tracking_time_ = 0.0;
  is_dead_ = false;

  // Or use register class instead.
  if (chosen_filter_ == "KF") {
    filter_ = std::shared_ptr<BaseFilter>(new KalmanFilter());
  } else {
    // default
    filter_ = std::shared_ptr<BaseFilter>(new KalmanFilter());
  }

  filter_->Init(obs);
}

void PosVeloTrack::UpdataTrackRoi(Object& obs, const double timestamp) {
  double time_diff = timestamp - timestamp_;
  if (use_filter_) {
    Eigen::VectorXd state;
    state = filter_->UpdateWithObject(obs, time_diff);
    obs.pos(0) = /*static_cast<float>*/(state(0));
    obs.pos(1) = /*static_cast<float>*/(state(1));
    obs.velocity(0) = /*static_cast<float>*/(state(2));
    obs.velocity(1) = /*static_cast<float>*/(state(3));

    Eigen::Matrix4d covariance_matrix = filter_->GetCovarianceMatrix();
    obs.pos_uncertainty(0) = /*static_cast<float>*/(covariance_matrix(0, 0));
    obs.pos_uncertainty(1) = /*static_cast<float>*/(covariance_matrix(1, 1));
    obs.velocity_uncertainty(0) = /*static_cast<float>*/(covariance_matrix(2, 2));
    obs.velocity_uncertainty(1) = /*static_cast<float>*/(covariance_matrix(3, 3));
  }
  tracking_time_ += time_diff;
  timestamp_ = timestamp;
  ++tracked_times_;
}

//}  // namespace perception
//}  // namespace piauto