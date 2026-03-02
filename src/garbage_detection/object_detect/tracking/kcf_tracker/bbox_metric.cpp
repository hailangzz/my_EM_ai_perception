/************************************************
Copyright(C), 2018, PerceptIn
**************************************************/

#include "kcf_tracker/bbox_metric.h"

bool BboxMetric::Init() {
  return true;
}

bool BboxMetric::GetCorrelationMatrix(const std::vector<TrackRoi> &tracked_rois,
                                      const std::vector<TrackRoi> &detected_rois,
                                      const cv::Mat &image,
                                      std::vector<std::vector<float>> &bbox_correlation_matrix) {
  bbox_correlation_matrix.clear();
  if (tracked_rois.empty() || detected_rois.empty()) {
    return true;
  }

  bbox_correlation_matrix = std::vector<std::vector<float>>(
      tracked_rois.size(), std::vector<float>(detected_rois.size(), 0.0f));
  /*
  // method1: use IoU
  for (size_t i = 0; i < tracked_rois.size(); ++i) {
    cv::Rect track_bbox = tracked_rois[i].track_roi;

    for (size_t j = 0; j < detected_rois.size(); ++j) {
      cv::Rect detect_bbox = detected_rois[j].roi_detection;

      //(*bbox_correlation_matrix)[i][j] = stereo_bm::utils::computeIoU(track_bbox, detect_bbox);
      auto val = stereo_bm::utils::computeIoU(detect_bbox, track_bbox);
      (*bbox_correlation_matrix)[i][j] = val;
    }
  }
   */

  // method2: use center and size
  for (size_t i = 0; i < tracked_rois.size(); ++i) {
    cv::Rect track_bbox = tracked_rois[i].track_roi;
    float w = static_cast<float>(track_bbox.width);
    float h = static_cast<float>(track_bbox.height);
    float c_x = static_cast<float>(track_bbox.x) + w / 2.0f;
    float c_y = static_cast<float>(track_bbox.y) + h / 2.0f;

    // 2D center position change limits
    float x_min = c_x - pos_range_ * w;
    float x_max = c_x + pos_range_ * w;
    float y_min = c_y - pos_range_ * h;
    float y_max = c_y + pos_range_ * h;

    // 3D center in camera space
    //auto t_c = tracked[i].center_;


    for (size_t j = 0; j < detected_rois.size(); ++j) {
      bool related = true;
      cv::Rect detect_bbox = detected_rois[j].track_roi;
      float w_d = static_cast<float>(detect_bbox.width);
      float h_d = static_cast<float>(detect_bbox.height);
      float c_x_d = static_cast<float>(detect_bbox.x) + w_d / 2.0f;
      float c_y_d = static_cast<float>(detect_bbox.y) + h_d / 2.0f;

      // 2D size change limits
      float ratio_w = w_d / w;
      if (ratio_w > (1.0f + sz_lim_)) related = false;
      if (ratio_w < (1.0f - sz_lim_)) related = false;

      float ratio_h = h_d / h;
      if (ratio_h > (1.0f + sz_lim_)) related = false;
      if (ratio_h < (1.0f - sz_lim_)) related = false;

      // 2D center position change limits
      if (c_x_d > x_max || c_x_d < x_min) related = false;
      if (c_y_d > y_max || c_y_d < y_min) related = false;

      // 3D camera space range limit
      //auto d_c = detected_rois[j].center_;
      //float dist = sqrt(pow(fabs(t_c.x() - d_c.x()), 2.0f)
      //                  + pow(fabs(t_c.y() - d_c.y()), 2.0f)
      //                  + pow(fabs(t_c.z() - d_c.z()), 2.0f));
      //if (dist > center_range_) related = false;

      //if (related) (*bbox_correlation_matrix)[i][j] = 1.0f;
      float x = sqrt(pow(fabs(c_x_d - c_x), 2.0f) + pow(fabs(c_y_d - c_y), 2.0f));
      //4*e^(-x)/(1+e^(-x))^2
      //if (related) (*bbox_correlation_matrix)[i][j] = 4*exp(-x)/(pow(1+exp(-x), 2));
      if (x < 1) x = 1;
      if (related) bbox_correlation_matrix[i][j] = 1 / sqrt(x);
    }
  }

  return true;
}
