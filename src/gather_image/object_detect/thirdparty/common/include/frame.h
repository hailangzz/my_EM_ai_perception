/************************************************
Copyright(C), 2018, PerceptIn
**************************************************/

#pragma once

#include <chrono>
#include <iomanip>

#include <opencv2/opencv.hpp>

#include "detected_roi.h"
#include "df_adaptor/common_types.h"
#include "freespace_common.h"
// #include "localization/localization.h"
// #include "vision_obstacle.pb.h"

#define VALID_CHECK(x, min, max) \
  if ((x) < (min)) (x) = (min);  \
  if ((x) > (max)) (x) = (max);

struct HistoricalRoiInfo {
  HistoricalRoiInfo() {
    recorded_pos.x = 0.;
    recorded_pos.y = 0.;
    timestamp = 0.;
  }

  cv::Point2d recorded_pos;  // in real scale VEHICLE_COORDINATE
  double timestamp;          // in seconds

  void operator=(const HistoricalRoiInfo &src) {
    recorded_pos.x = src.recorded_pos.x;
    recorded_pos.y = src.recorded_pos.y;
    timestamp = src.timestamp;
  }
};

class Frame {
 public:
  Frame() {
    // init the depth related cv::Mat
    m_disp32F_left = cv::Mat::zeros(DEFAULT_IMAGE_FULL_HEIGHT, DEFAULT_IMAGE_FULL_WIDTH, CV_32F);
    m_disp32F_right = cv::Mat::zeros(DEFAULT_IMAGE_FULL_HEIGHT, DEFAULT_IMAGE_FULL_WIDTH, CV_32F);
    m_disp32F_filter = cv::Mat::zeros(DEFAULT_IMAGE_FULL_HEIGHT, DEFAULT_IMAGE_FULL_WIDTH, CV_32F);
    m_disp8U = cv::Mat::zeros(FS_DISPARITY_HEIGHT, FS_DISPARITY_WIDTH, CV_8U);
    m_img_depth = cv::Mat::zeros(DEFAULT_IMAGE_FULL_HEIGHT, DEFAULT_IMAGE_FULL_WIDTH, CV_32F);
  };
  ~Frame(){};

  // color image
  cv::Mat m_imgL, m_imgR;
  // cv::Mat m_imgL_roi, m_imgR_roi;
  cv::Mat m_imgLrColor, m_imgLrColor_roi;

  // grayscale image
  cv::Mat m_imgLgray, m_imgRgray;
  cv::Mat m_imgLr, m_imgRr;

  // disparity and depth image
  cv::Mat m_disp8U;                                           // for freespace detection only
  cv::Mat m_disp32F_left, m_disp32F_right, m_disp32F_filter;  // for depth computation
  cv::Mat m_img_depth;
  cv::Mat m_img_depth_org;  // for depth showing

  // Freespace Obstacle
  cv::Mat m_dispObs;
  // Stixel
  cv::Mat m_stixel;
  // Occupancy grid
  cv::Mat m_occ;
  // final output: Occupancy grid after morphology and contours processing
  cv::Mat m_occ_morph;
  // VDisparity
  cv::Mat m_vdisp;
  // SNV
  cv::Mat m_snv;
  // freespace output convex hull
  std::vector<FsTypeConvexhullPair> m_obs_hull;
  int freespace_hulls_ = 0;

  // Perception fusion
  cv::Mat m_data_asso;
  std::vector<PIAUTO::dragonfly::adaptor::RadarData> m_sync_radar;

  // tracking
  cv::Mat m_tracking_debug;

  // rois
  std::vector<cv::Rect> m_bm_rois;
  std::vector<DetectedRoi> m_detection_rois;
  std::vector<DetectedRoi> m_selected_rois;  // only the detections with valid depth

  //  std::vector<PIVisualPerceptionMsg> m_objects_vec;  // TODO: NOT USED, use protobuf instead

  // Obstacle::PerceptionObs m_p_obstacle;

  // frame id
  int m_index;
  // by DragonFly hardware, Unit: Seconds
  double m_timestamp;
  // by linux chrono
  std::chrono::high_resolution_clock::time_point m_start_timestamp;
  // by linux gettimeofday(), Unit: milliseconds
  uint64_t m_linux_time;
  // by dragonfly image timestamp + epoch_time_diff, means the dragonfly linux time when capture the image
  uint64_t m_capture_epoch_time;

  bool m_get_valid_pos = false;
  // PIAUTO::localization::LocalizationData m_loc_data;  // localization info from VIO process, or directly read gps.txt
  // PIAUTO::gnss::gnss_data_t m_offline_rtk_data;       // raw gps data, only used in offline mode
  double m_enu_xyz[3];                                // ENU position from GPS

 private:
};
