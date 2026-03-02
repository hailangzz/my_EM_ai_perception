/************************************************
Copyright(C), 2018, PerceptIn
**************************************************/

#ifndef DRAGONFLY_VPSERVER_PC_KCF_METRIC_H
#define DRAGONFLY_VPSERVER_PC_KCF_METRIC_H

#include <unordered_map>
#include "frame.h"
#include "kcf_tracker/kcf_components.h"

class KcfMetric {
 public:
  bool Init();
  bool GetCorrelationMatrix(const std::vector<TrackRoi> &tracked_rois, const std::vector<TrackRoi> &detected_rois,
                            const std::vector<std::vector<float>> &correlation_matrix,
                            std::vector<std::vector<float>> &kcf_correlation_matrix);

  void UpdateTrackRoiFeature(TrackRoi &roi, const std::vector<cv::Mat> &feature);

  void ExtractFeature(const cv::Mat &image, const TrackRoi &roi, std::vector<cv::Mat> &feature);

  bool UpdateTrackRoiAlpha(const cv::Mat &img, TrackRoi &tracked_roi);

  bool UpdateTrackRoiBox(const cv::Mat &img, TrackRoi &roi);

 private:
  KCFComponents kcf_component_;

  const float kKeepThreshold_ = 0.3f;
  const float kScale_ = 2.5f;
};

cv::Rect EnlargeBox(const cv::Size &img_size, const float scale, const cv::Rect &box);

#endif  // DRAGONFLY_VPSERVER_KCF_METRIC_H
