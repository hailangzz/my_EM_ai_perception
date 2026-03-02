/************************************************
Copyright(C), 2020, PerceptIn
Created by mikaa-mi on 20-2-25.
**************************************************/

#ifndef DRAGONFLY_PERCEPTION_DETECTED_ROI_H
#define DRAGONFLY_PERCEPTION_DETECTED_ROI_H

#include <opencv2/core/core.hpp>

#include <piauto_common/object.h>

#include "geometry_cal.h"

enum GEN_TYPE { ERASE, DET_KEEP, DET_NEW, TRACK_KEEP };
enum VELOCITY_TYPE { VELOCITY_IN_VEHICLE_COORDINATE, VELOCITY_IN_UTM_ENU };
enum FREESPACE_OBJECT_TYPE { FREESPACE_UNKNOWN = 0, FREESPACE_PEDESTRIAN = 1, FREESPACE_VEHICLE = 2 };

// detect_roi and frame_roi
struct DetectedRoi {
  // constructor
  DetectedRoi() = default;

  // detection & segmentation
  cv::Rect roi_detection;
  cv::Mat mask;
  bool is_valid = false;

  int detect_id = -1;  // assigned detect_id
  int depth_id = -1;   // for depth sorting
  int detect_type = -1;
  std::string class_label;  // class label

  // tracking
  int track_id = -2;  // different with TrackRoi's default value
  GEN_TYPE generate_type;

  // roi_estimate3d
  cv::Rect roi_estimate3d;
  bool is_roi_estimate3d = false;

  double yawAngle;
  double yawAngle2;

  // depth
  double depth_cam;
  double depth_veh;
  // width
  double width_cam;
  // left bounding
  double hor_offset_cam;
  double hor_offset_veh;
  // right bounding
  double hor_offset2_cam;
  double hor_offset2_veh;

  double depth_norm_radar;

  // global position in UTM
  Point2D utm_left_point, utm_right_point;
  double utm_norm_x, utm_norm_y;
  // local position in ENU
  Point2D enu_left_point, enu_right_point;
  double enu_norm_x, enu_norm_y;

  // velocity
  Velocity2D vel = {0., 0.};                 // send to planning, maybe UTM or VEHICLE COORDINATE
  Velocity2D vel_radar_relative = {0., 0.};  // direct result from radar, relative radial velocity
  Velocity2D vel_drawing = {0., 0.};         // draw the speed on image, MUST be VEHICLE COORDINATE
  bool vel_assigned = false;
  bool roi_fusion_with_radar = false;
  VELOCITY_TYPE vel_type;
};

#endif  // DRAGONFLY_PERCEPTION_DETECTED_ROI_H
