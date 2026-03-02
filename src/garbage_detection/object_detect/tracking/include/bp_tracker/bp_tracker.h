/************************************************
Copyright(C), 2018, PerceptIn
**************************************************/

#ifndef YOLO_RELEASE_BEYOND_TRACK_ADAPTER_H
#define YOLO_RELEASE_BEYOND_TRACK_ADAPTER_H

#include "tracker.h"
#include "vision_beyond_track.h"

namespace beyondtrack {
struct TrackerConfig {
  int image_height;
  int image_width;
  double ground_angle;
  double camera_height;
  cv::Mat K;

  std::vector<std::string> track_classes;
};

class BPTracker : public PITracker {
 public:
  BPTracker(const TrackerConfig &config);

  bool Init() override { return true; };

  void Track(std::shared_ptr<Frame> frame) override;

  void UpdateTrackRoiPos(DetectedRoi &detection_rois, double update_pos_x, double update_pos_y, double update_timestamp,
                         VELOCITY_TYPE output_vel_type, double theta = 0.) override;

 private:
  void parse_detected_object(std::vector<DetectedRoi> &in_vision_detections);

  //  std::vector<detection>
  //  detection_to_objects(const std::vector<beyondtrack::BPTrackObject>
  //  &in_objects);

  void UpdateFrame(Frame &frame);

  std::vector<beyondtrack::BeyondTracker> trackers_;

  double image_ratio_;  // resize ratio used to fit input image to network input
  // size
  uint32_t image_top_bottom_border_;  // black strips added to the input image to
  // maintain aspect ratio while resizing it
  // to fit the network input size
  uint32_t image_left_right_border_;
  std::vector<cv::Scalar> colors_;

  cv::Size image_size_;
  bool camera_info_ok_;

  bool use_motion_ = false;

  cv::Mat prev_image_;

  std::map<std::string, std::vector<beyondtrack::BPTrackObject>> detections_;
  cv::Mat pose_;
  cv::Mat ground_angle_;
  double camera_height_;
};
}  // namespace beyondtrack

#endif  // YOLO_RELEASE_BEYOND_TRACK_ADAPTER_H
