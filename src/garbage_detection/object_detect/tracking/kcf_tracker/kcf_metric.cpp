
#include "kcf_tracker/kcf_metric.h"

bool KcfMetric::Init() { return kcf_component_.Init(); }

void KcfMetric::UpdateTrackRoiFeature(TrackRoi &roi, const std::vector<cv::Mat> &feature) {
  // Get features for detected_rois boxes when needed
  kcf_component_.UpdateFeatures(roi.x_f,feature);
}

void KcfMetric::ExtractFeature(const cv::Mat &image, const TrackRoi &roi, std::vector<cv::Mat> &feature) {
  cv::Rect box = roi.track_roi;
  box = EnlargeBox(image.size(), kScale_, box);
  kcf_component_.GetFeatures(image, box, &feature);
}

bool KcfMetric::UpdateTrackRoiAlpha(const cv::Mat &img, TrackRoi &tracked_roi) {
  kcf_component_.Train(img, &tracked_roi);
  tracked_roi.kcf_set = true;
  return true;
}

bool KcfMetric::UpdateTrackRoiBox(const cv::Mat &img, TrackRoi &roi) {
  cv::Rect box = roi.track_roi;
  // Enlarge detected search window
  box = EnlargeBox(img.size(), kScale_, box);
  std::vector<cv::Mat> x_f;
  kcf_component_.GetFeatures(img, box, &x_f);
  float score = 0.0f;
  cv::Point maxLoc;
  kcf_component_.Detect(roi, x_f, &score, &maxLoc);
  if (score < 0.5) return false;

  float x_scale = static_cast<float>(maxLoc.x - x_f[0].cols / 2) / static_cast<float>(x_f[0].cols);
  float y_scale = static_cast<float>(maxLoc.y - x_f[0].rows / 2) / static_cast<float>(x_f[0].rows);
  int x_offset = static_cast<int>(x_scale * box.width);
  int y_offset = static_cast<int>(y_scale * box.height);
//  std::cout << roi.track_id << std::endl;
//  std::cout << maxLoc << std::endl;
//  std::cout << box << std::endl;
//  std::cout << x_offset << "," << y_offset << "," << score << std::endl;
  roi.track_roi.x += x_offset;
  roi.track_roi.y += y_offset;
  return true;
}

bool KcfMetric::GetCorrelationMatrix(const std::vector<TrackRoi> &tracked_rois,
                                     const std::vector<TrackRoi> &detected_rois,
                                     const std::vector<std::vector<float>> &correlation_matrix,
                                     std::vector<std::vector<float>> &kcf_correlation_matrix) {
  kcf_correlation_matrix.clear();

  // Return if empty
  if (tracked_rois.empty() || detected_rois.empty()) return true;

  // Construct output. Default as 0.0 for not selected entries
  kcf_correlation_matrix = std::vector<std::vector<float>>(
      tracked_rois.size(),
      std::vector<float>(detected_rois.size(),
                         0.0f));  // todo 0.0f means ignore previous score(high iou score may be wrong)

  // Update score with KCF response
  for (size_t i = 0; i < tracked_rois.size(); ++i) {
    for (size_t j = 0; j < detected_rois.size(); ++j) {
      // selected entry according correlation_matrix: filter too small(0) and too high(>1.0f)
      if (1.0f >= correlation_matrix[i][j] && correlation_matrix[i][j] > std::numeric_limits<float>::epsilon()) {
        float score = 0.0f;
        kcf_component_.Detect(tracked_rois[i], detected_rois[j].x_f, &score);
        // Keep threshold for KCF max response
        if (score > kKeepThreshold_) kcf_correlation_matrix[i][j] = score;  // todo maybe keep all score
      }
    }
  }
  return true;
}


cv::Rect EnlargeBox(const cv::Size &img_size, const float scale, const cv::Rect &box) {
  // Scale the detected search window
  float w = static_cast<float>(box.width);
  float h = static_cast<float>(box.height);
  float c_x = static_cast<float>(box.x) + w / 2.0f;
  float c_y = static_cast<float>(box.y) + h / 2.0f;

  cv::Rect res;
  res.width = static_cast<int>(w * scale);
  res.height = static_cast<int>(h * scale);
  res.x = static_cast<int>(c_x) - res.width / 2;
  res.y = static_cast<int>(c_y) - res.height / 2;
  //  // Sanity check
//  res.x = std::max(0, res.x);
//  res.y = std::max(0, res.y);
//  res.width = std::max(0, res.width);
//  res.height = std::max(0, res.height);
//  res.width = std::min(img_size.width - res.x, res.width);
//  res.height = std::min(img_size.height - res.y, res.height);
  return res;
}
