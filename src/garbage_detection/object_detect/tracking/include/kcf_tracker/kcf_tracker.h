#include <utility>

/************************************************
Copyright(C), 2018, PerceptIn
**************************************************/

#pragma once

#include <memory>
#include <shared_mutex>
#include <unordered_map>
#include <unordered_set>

#include "yaml-cpp/node/node.h"
#include "kcf_tracker/bbox_metric.h"
#include "kcf_tracker/kcf_metric.h"
#include "tracker.h"

class TrackerConfig {
 private:
  template <class item>
  item LoadPara(YAML::Node node) {
    return node.as<item>();
  }

 public:
  explicit TrackerConfig(const std::string &user_config_file){};
  TrackerConfig();

  ~TrackerConfig()= default;;

  // params
  bool enable_tracking_debug_;
  double kf_pos_uncertainty_;
  double kf_vel_uncertainty_;
  double max_valid_object_speed_kmh_;
};

class KCFTracker : public PITracker {
 public:
  explicit KCFTracker(std::shared_ptr<TrackerConfig> config) : config_(std::move(config)){};

  ~KCFTracker() override = default;

  bool Init() override;

  void Track(std::shared_ptr<Frame> frame) override;

  std::vector<TrackRoi> &GetTrackRoiVector();

  void UpdateTrackRoiPos(DetectedRoi &detection_rois, double update_pos_x, double update_pos_y, double update_timestamp,
                         VELOCITY_TYPE output_vel_type, double theta = 0.) override;

 private:
  // tools function
  // @input correlation_matrix
  // @output local_matching: matched table of (track_id, detect_id)
  // @output local_matched_detected: detect_id that are matched
  // @output local_matched_tracked: track_id that are matched
  void Matching(const std::vector<std::vector<float>> &correlation_matrix, std::unordered_map<int, int> *local_matching);

  void ProcessMatchingResult(std::shared_ptr<Frame> cur_frame,
                             const std::unordered_map<int, int> &local_matching,
                             const std::vector<std::vector<float>> &bbox_correlation_matrix);
  void MergeCorrelationMatrix(const std::vector<std::vector<float>> &tmp_correlation_matrix,
                              std::vector<std::vector<float>> &correlation_matrix);
  void PrintCorrelationMatrix(const std::vector<std::vector<float>> &correlation_matrix,
                              const std::vector<TrackRoi> &tracked_rois, const std::vector<DetectedRoi> &detected_rois);
  void UpdateCurrentRois(const cv::Mat& image, const std::vector<DetectedRoi>& detected_rois);

 private:
  std::shared_ptr<TrackerConfig> config_;

  std::vector<TrackRoi> tracked_rois_;
  std::vector<TrackRoi> current_rois_;
  int track_keep_times_ = 3;
  std::shared_ptr<BboxMetric> bbox_metric_;
  std::shared_ptr<KcfMetric> kcf_metric_;
  int next_track_id_ = 0;

  cv::Mat prev_color_frame_;
};
