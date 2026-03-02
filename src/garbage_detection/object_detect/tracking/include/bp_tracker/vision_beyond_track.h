/************************************************
Copyright(C), 2018, PerceptIn
**************************************************/

#ifndef VISION_BEYOND_TRACK_H
#define VISION_BEYOND_TRACK_H

#include <chrono>
#include <iostream>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/tracking.hpp>
// #include <opencv2/tracking/tracking.hpp>
#include <utility>

#include "bp_kcf_components.h"
#include "bp_track_roi.h"
#include "hungarian.h"
#include <unordered_map>

namespace beyondtrack {
class BeyondTracker {

public:
  BeyondTracker(std::string class_label, cv::Mat &k_);

  void process(cv::Mat &cur_img, cv::Mat &prev_img,
               std::vector<BPTrackObject> &in_detections, cv::Mat in_pose,
               cv::Mat in_angle, double in_height);

  std::vector<BPTrackObject> &get_results();

  std::string get_label() { return class_label_; }

  double get_3d2d_score(BPTrackObject &cd, BPTrackObject &pd);

  double get_3d3d_score(BPTrackObject &cd, BPTrackObject &pd);

private:
  std::string class_label_;
  static int global_id_;
  bool initialized_ = false;
  std::vector<BPTrackObject> cur_detections_;
  std::vector<BPTrackObject> prev_detections_;
  cv::Mat cur_pose_;
  cv::Mat prev_pose_;
  double all_wts_[4] = {0.6, 0.4, 1, 0.0};

  cv::Mat camera_k_;
  cv::Mat camera_inv_k_;
  cv::Mat motion_;
  cv::Mat canonical_cuboid_;
  // average car parameters in meters [l, h, w];
  ObjectCuboid obj_cuboid_;

  void initialize(cv::Mat n, double h);

  cv::Mat create_cuboid();

  void propagate_detections(cv::Mat &img, cv::Mat n, double h);

  std::vector<std::vector<double>> generate_score_matrices();

  KCFComponents kcf_component_;

  std::unordered_map<int, cv::Ptr<cv::Tracker>> inner_trackers_;

  void cost_visualize();
};
} // namespace beyondtrack
#endif
