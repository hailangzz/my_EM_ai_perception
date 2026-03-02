/************************************************
Copyright(C), 2018, PerceptIn
**************************************************/

#include "kcf_tracker/kcf_tracker.h"
#include "kcf_tracker/hungarian_algorithm.h"
#include "gflags/gflags.h"
#include "perf_test.h"

DEFINE_double(max_valid_object_speed_kmh, 50.0, "vehicle speed threshold for static detection, in km/h.");
DEFINE_double(kf_pos_uncertainty, 1.0, "kalman filter measurement position uncertainty.");
DEFINE_double(kf_vel_uncertainty, 10.0, "kalman filter measurement velocity uncertainty.");

TrackerConfig::TrackerConfig() {
  enable_tracking_debug_ = false;
  max_valid_object_speed_kmh_ = FLAGS_max_valid_object_speed_kmh;
  kf_pos_uncertainty_ = FLAGS_kf_pos_uncertainty;
  kf_vel_uncertainty_ = FLAGS_kf_vel_uncertainty;
};

bool KCFTracker::Init() {
  bool init_result = true;
  bbox_metric_ = std::make_shared<BboxMetric>();
  kcf_metric_ = std::make_shared<KcfMetric>();
  init_result &= kcf_metric_->Init();

  return init_result;
}

std::vector<TrackRoi> &KCFTracker::GetTrackRoiVector() { return tracked_rois_; }

void KCFTracker::UpdateTrackRoiPos(DetectedRoi &detection_roi, double update_pos_x, double update_pos_y,
                                   double update_timestamp, VELOCITY_TYPE output_vel_type, double theta) {
  auto tr_iter = std::find_if(tracked_rois_.begin(), tracked_rois_.end(),
                              [&](const TrackRoi &roi) -> bool { return roi.track_id == detection_roi.track_id; });

  if (tr_iter != tracked_rois_.end()) {  // found in tracked_rois_

    if (nullptr == tr_iter->pos_velo_track) {
      // new track_id, init the filter
      tr_iter->track_object.pos = Eigen::Vector3d(update_pos_x, update_pos_y, 0);

      // for kalman filter R matrix
      Eigen::Matrix3d temp_matrix;
      temp_matrix.setIdentity();
      temp_matrix *= config_->kf_pos_uncertainty_;
      tr_iter->track_object.pos_uncertainty = temp_matrix;

      temp_matrix = Eigen::Matrix3d::Zero();
      temp_matrix.setIdentity();
      temp_matrix *= config_->kf_vel_uncertainty_;
      tr_iter->track_object.velocity_uncertainty = temp_matrix;

      tr_iter->timestamp = update_timestamp;

      tr_iter->pos_velo_track = std::make_shared<PosVeloTrack>(tr_iter->track_object, update_timestamp);

      return;
    }

    std::cout << "INFO:" << "kalman_debug: track_ptr has been created" << std::endl;
    bool pos_updated_by_filter = false;

    // TODO: we don't enable TRACK_KEEP right now because the depth variation maybe very large under low FPS
    if (DET_KEEP == detection_roi.generate_type /* || TRACK_KEEP == detection_roi.generate_type*/) {
      double delta_seconds = update_timestamp - tr_iter->timestamp;
      double delta_x = update_pos_x - tr_iter->track_object.pos[0];
      double delta_y = update_pos_y - tr_iter->track_object.pos[1];
      double old_pos_x = tr_iter->track_object.pos[0];
      double old_pos_y = tr_iter->track_object.pos[1];

      if (std::isnan(update_pos_x)) {
        std::cout << "WARNING:" << "kalman_debug num_issue update_pos_x is NAN" << std::endl;
        return;
      }
      if (std::isnan(update_pos_y)) {
        std::cout << "WARNING:" << "kalman_debug num_issue update_pos_y is NAN"<< std::endl;
        return;
      }
      if (std::isnan(tr_iter->track_object.pos[0])) {
        std::cout << "WARNING:" << "kalman_debug num_issue old_pos_x is NAN"<< std::endl;
        return;
      }
      if (std::isnan(tr_iter->track_object.pos[1])) {
        std::cout << "WARNING:" << "kalman_debug num_issue old_pos_y is NAN"<< std::endl;
        return;
      }

      if (delta_seconds > 0) {
        double vel_x = delta_x / delta_seconds;  // m/s
        double vel_y = delta_y / delta_seconds;

        if (VELOCITY_IN_UTM_ENU == output_vel_type) {
          // we only use the kalman filter under UTM coordinate

          // init the track_object
          tr_iter->track_object.pos = Eigen::Vector3d(update_pos_x, update_pos_y, 0);
          tr_iter->track_object.velocity = Eigen::Vector3d(vel_x, vel_y, 0);

          std::cout << "INFO:" << std::fixed << std::setprecision(3) << "kalman_debug before_update pos ["
                    << tr_iter->track_object.pos(0) << "," << tr_iter->track_object.pos(1) << "]" << std::endl;
          std::cout << "INFO:" << std::fixed << std::setprecision(3) << "kalman_debug before_update velocity ["
                    << tr_iter->track_object.velocity(0) << "," << tr_iter->track_object.velocity(1) << "]" << std::endl;

          // correct the pos and velocity by kalman filter
          tr_iter->pos_velo_track->UpdataTrackRoi(tr_iter->track_object, update_timestamp);
          pos_updated_by_filter = true;

          std::cout << "INFO:" << std::fixed << std::setprecision(3) << "kalman_debug after_update pos ["
                    << tr_iter->track_object.pos(0) << "," << tr_iter->track_object.pos(1) << "]" << std::endl;
          std::cout << "INFO:" << std::fixed << std::setprecision(3) << "kalman_debug after_update velocity ["
                    << tr_iter->track_object.velocity(0) << "," << tr_iter->track_object.velocity(1) << "]" << std::endl;

          // TODO: use the velocity from filter output, or calculate from delta pos again?
          vel_x = tr_iter->track_object.velocity(0);
          vel_y = tr_iter->track_object.velocity(1);
          //          vel_x = (tr_iter->track_object.pos(0) - old_pos_x) / delta_seconds;  // m/s
          //          vel_y = (tr_iter->track_object.pos(1) - old_pos_y) / delta_seconds;  // m/s

          detection_roi.vel_drawing.vel_x = vel_x * cos(theta) + vel_y * sin(theta);
          detection_roi.vel_drawing.vel_y = vel_y * cos(theta) - vel_x * sin(theta);
        } else {
          detection_roi.vel_drawing.vel_x = vel_x;
          detection_roi.vel_drawing.vel_y = vel_y;
        }

        // In park or closed region, it's not possible to see such high speed objects
        double max_valid_object_speed = config_->max_valid_object_speed_kmh_ * 1000.0 / 3600.0;  // kmh to ms
        if (std::fabs(vel_x) < max_valid_object_speed && std::fabs(vel_y) < max_valid_object_speed) {
          detection_roi.vel.vel_x = vel_x;
          detection_roi.vel.vel_y = vel_y;

          detection_roi.vel_assigned = true;
          detection_roi.vel_type = output_vel_type;
        }
      }
    }

    // update the position info for all valid tracking rois, which could be further updated by pos_velo_track
    if (!pos_updated_by_filter) {
      tr_iter->track_object.pos[0] = update_pos_x;
      tr_iter->track_object.pos[1] = update_pos_y;
    }
    tr_iter->timestamp = update_timestamp;
  } else {
    std::cout << "ERROR:" << "tracking_debug can NOT find corresponding tracked_roi!" << std::endl;
  }
}

void KCFTracker::Track(std::shared_ptr<Frame> frame) {
  PERF_TEST_FUNCTION("Track");
  // Get correlation matrix (between tracked_rois and detected_rois)
  cv::Mat image = frame->m_imgLrColor;
  UpdateCurrentRois(image, frame->m_detection_rois);

  std::vector<std::vector<float>> correlation_matrix(tracked_rois_.size(),
                                                     std::vector<float>(current_rois_.size(), 1.0f));
  //  bbox_metric
  std::vector<std::vector<float>> bbox_correlation_matrix;
  bbox_metric_->GetCorrelationMatrix(tracked_rois_, current_rois_, image, bbox_correlation_matrix);

  // the result matrix is the same as the source
  MergeCorrelationMatrix(bbox_correlation_matrix, correlation_matrix);
  //  TODO color_metric
  //  kcf_metric
  std::vector<std::vector<float>> kcf_correlation_matrix;
  kcf_metric_->GetCorrelationMatrix(tracked_rois_, current_rois_, correlation_matrix, kcf_correlation_matrix);

  MergeCorrelationMatrix(kcf_correlation_matrix, correlation_matrix);

  // Hungarian algorithm output, means matching indexs of tracked_rois and detected_rois
  std::unordered_map<int, int> local_matching;
  // Matching (Hungarian algorithm)
  Matching(correlation_matrix, &local_matching);
  // Add track id to detections according to local_matching
  ProcessMatchingResult(frame, local_matching, bbox_correlation_matrix);

  // Train all tracked rois
  for (auto &roi : tracked_rois_) {
    kcf_metric_->UpdateTrackRoiAlpha(image, roi);
  }

  // save the image for later tracking usage
  frame->m_imgLrColor.copyTo(prev_color_frame_);

  // show result, can be removed in release
  // UpateDebugImage(frame);
}

void KCFTracker::MergeCorrelationMatrix(const std::vector<std::vector<float>> &tmp_correlation_matrix,
                                        std::vector<std::vector<float>> &correlation_matrix) {
  if (tmp_correlation_matrix.empty() || correlation_matrix.empty()) {
    return;
  } else if (tmp_correlation_matrix.size() != correlation_matrix.size()) {
    return;
  } else if (tmp_correlation_matrix[0].size() != correlation_matrix[0].size()) {
    return;
  }

  // TODO: more efficient matrix multiplication?
  for (size_t i = 0; i < correlation_matrix.size(); ++i) {
    for (size_t j = 0; j < correlation_matrix[0].size(); ++j) {
      correlation_matrix[i][j] *= tmp_correlation_matrix[i][j];
    }
  }
}

void KCFTracker::Matching(const std::vector<std::vector<float>> &correlation_matrix,
                          std::unordered_map<int, int> *local_matching) {
  if (correlation_matrix.empty()) return;
  if (correlation_matrix[0].empty()) return;
  const float kMinThreshold = 0.05f;

  // Matching with one stage affinity matrix (Maximize the affinity)
  std::vector<std::vector<double>> correlation_matrix_double(correlation_matrix.size(),
                                                             std::vector<double>(correlation_matrix[0].size(), 0.0));

  // float to double
  for (size_t i = 0; i < correlation_matrix.size(); ++i) {
    for (size_t j = 0; j < correlation_matrix[0].size(); ++j) {
      correlation_matrix_double[i][j] = static_cast<double>(correlation_matrix[i][j]);
    }
  }

  HungarianOptimizer optimizer = HungarianOptimizer(correlation_matrix_double);
  std::vector<int> agent;
  std::vector<int> task;
  optimizer.maximize(&agent, &task);

  // Cautious about corner cases when the entry in affinity matrix is 0
  // This Hungarian implementation will still give matching for the remaining with 0
  local_matching->clear();

  for (size_t i = 0; i < agent.size(); ++i) {
    // Ignore 0-matching
    if (correlation_matrix[agent[i]][task[i]] > kMinThreshold) {
      (*local_matching)[agent[i]] = task[i];
    }
  }
}

void KCFTracker::ProcessMatchingResult(std::shared_ptr<Frame> cur_frame,
                                       const std::unordered_map<int, int> &local_matching,
                                       const std::vector<std::vector<float>> &bbox_correlation_matrix) {
  for (int i = 0; i < tracked_rois_.size(); ++i) {
    if (local_matching.find(i) != local_matching.end()) {
      // processs matched tracked_rois
      int detect_index = local_matching.at(i);
//      kcf_metric_->UpdateTrackRoiFeature(tracked_rois_[i], current_rois_[detect_index].x_f);
      current_rois_[detect_index].track_id = tracked_rois_[i].track_id;
      current_rois_[detect_index].track_object = tracked_rois_[i].track_object;
      current_rois_[detect_index].timestamp = tracked_rois_[i].timestamp;
      current_rois_[detect_index].generate_type = 1;
      current_rois_[detect_index].not_detected_times = 0;
//      current_rois_[detect_index].alpha_f = std::move(tracked_rois_[i].alpha_f);
//      current_rois_[detect_index].x_f = std::move(tracked_rois_[i].x_f);
    } else {
      // processs unmatched tracked_rois
      if (tracked_rois_[i].not_detected_times >= track_keep_times_) continue;
      bool filted = false;
      if (!bbox_correlation_matrix.empty()) {
        auto &score_with_all_detect = bbox_correlation_matrix[i];
        // TODO: review the hardcoded parameter
        for (auto score : score_with_all_detect) {
          if (score > 0.7) {
            filted = true;
            break;
          }
        }
      }
      if (filted) {
        std::cout << "INFO:" << "tracking_debug high bbox_score but not matched" << std::endl;
        continue;
      }
      ++tracked_rois_[i].not_detected_times;
      auto status = kcf_metric_->UpdateTrackRoiBox(cur_frame->m_imgLrColor, tracked_rois_[i]);
      if (status) {
        tracked_rois_[i].detect_id = -1;
        tracked_rois_[i].generate_type = 2;
        decltype(tracked_rois_[i].x_f) new_feature;
        kcf_metric_->ExtractFeature(cur_frame->m_imgLrColor, tracked_rois_[i], new_feature);
        kcf_metric_->UpdateTrackRoiFeature(tracked_rois_[i],new_feature);
        current_rois_.push_back(tracked_rois_[i]);
      }
    }
  }
  // process unmatched current_rois
  for (auto &roi : current_rois_) {
    if (roi.track_id != -1) continue;
    roi.track_id = next_track_id_++;
    roi.generate_type = 0;
  }

  std::swap(current_rois_, tracked_rois_);
  // update frame
  for (auto &roi : tracked_rois_) {
    int detect_id = roi.detect_id;
    if (detect_id != -1) {
      cur_frame->m_detection_rois[detect_id].track_id = roi.track_id;
      if (roi.generate_type == 0) {
        cur_frame->m_detection_rois[detect_id].generate_type = DET_NEW;
      } else if (roi.generate_type == 1) {
        cur_frame->m_detection_rois[detect_id].generate_type = DET_KEEP;
      }
    } else {
      DetectedRoi extra_roi;
      extra_roi.track_id = roi.track_id;
      extra_roi.roi_detection = roi.track_roi;
      extra_roi.detect_type = roi.detect_type;
      extra_roi.class_label = roi.class_label;
      extra_roi.generate_type = TRACK_KEEP;
      extra_roi.is_valid = true;
      cur_frame->m_detection_rois.push_back(extra_roi);
    }
  }
}

void KCFTracker::UpdateCurrentRois(const cv::Mat &image, const std::vector<DetectedRoi> &detected_rois) {
  current_rois_.clear();
  for (auto &roi : detected_rois) {
    if (roi.is_valid) {
      TrackRoi cur_roi;
      cur_roi.kcf_set = false;
      cur_roi.detect_id = roi.detect_id;
      cur_roi.detect_type = roi.detect_type;
      cur_roi.class_label = roi.class_label;
      cur_roi.track_roi = roi.roi_detection;
      kcf_metric_->ExtractFeature(image, cur_roi, cur_roi.x_f);
      current_rois_.push_back(cur_roi);
    }
  }
}

void KCFTracker::PrintCorrelationMatrix(const std::vector<std::vector<float>> &correlation_matrix,
                                        const std::vector<TrackRoi> &tracked_rois,
                                        const std::vector<DetectedRoi> &detected_rois) {
  if (!correlation_matrix.empty()) {
    std::string to_print = "T/ detect ID:";
    for (size_t j = 0; j < correlation_matrix[0].size(); ++j) {
      to_print += " " + std::to_string(detected_rois[j].detect_id);
    }
    std::cout << "INFO:" << to_print + "\n";

    for (size_t i = 0; i < correlation_matrix.size(); ++i) {
      std::string to_print_correlation = "";
      for (size_t j = 0; j < correlation_matrix[i].size(); ++j) {
        to_print_correlation += std::to_string(correlation_matrix[i][j]) + " ";
      }

      std::cout << "INFO:" << i << "th T, track_id:" << tracked_rois[i].track_id << " predetect_id_:" << tracked_rois[i].detect_id
                 << "\t" << to_print_correlation + "\n";
    }
  } else {
    std::cout << "INFO:" << "Empty correlation_matrix \n";
  }
}
