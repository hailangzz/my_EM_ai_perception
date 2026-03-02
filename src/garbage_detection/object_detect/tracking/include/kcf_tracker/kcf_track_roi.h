/************************************************
Copyright(C), 2020, PerceptIn
Created by mikaa-mi on 20-2-27.
**************************************************/

#ifndef DRAGONFLY_PERCEPTION_KCF_TRACK_ROI_H
#define DRAGONFLY_PERCEPTION_KCF_TRACK_ROI_H

#include <piauto_common/object.h>

#include <posvelo_track/posvelo_track.h>

struct TrackRoi {
  void operator=(const TrackRoi &src) {
    track_roi = src.track_roi;
    track_id = src.track_id;
    not_detected_times = src.not_detected_times;
    detect_id = src.detect_id;
    src.mask.copyTo(mask);

    kcf_set = src.kcf_set;
    x_f = src.x_f;
    src.alpha_f.copyTo(alpha_f);

    track_object = src.track_object;

    timestamp = src.timestamp;
    pos_velo_track = std::move(src.pos_velo_track);
  }

  cv::Rect track_roi;
  int track_id = -1;
  int not_detected_times = 0;
  int detect_id = -1; // detection index
  int detect_type = -1; // class label in number
  std::string class_label; // class label in string
  int generate_type = -1;  //0 for new, 1 for det keep, 2 for track keep
  cv::Mat mask;

  // KCF
  bool kcf_set = false;
  std::vector<cv::Mat> x_f;
  cv::Mat alpha_f;

  Object track_object;
  double timestamp;  // in seconds

  PosVeloTrackPtr pos_velo_track = nullptr;
};

#endif  // DRAGONFLY_PERCEPTION_KCF_TRACK_ROI_H
