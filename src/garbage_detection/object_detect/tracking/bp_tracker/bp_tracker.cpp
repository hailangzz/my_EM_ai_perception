/************************************************
Copyright(C), 2018, PerceptIn
**************************************************/

#include "bp_tracker/bp_tracker.h"

namespace beyondtrack {

BPTracker::BPTracker(const beyondtrack::TrackerConfig &config) {
  image_size_.height = config.image_height;
  image_size_.width = config.image_width;
  camera_height_ = config.camera_height;
  cv::Mat camera_instrinsics = config.K.clone();

  for (auto &per_class : config.track_classes) {
    trackers_.emplace_back(per_class, camera_instrinsics);
  }

  camera_info_ok_ = true;

  ground_angle_ = cv::Mat::zeros(1, 3, CV_64FC1);
  ground_angle_.at<double>(0, 1) = 1;
  ground_angle_.at<double>(0, 2) = tan(deg2rad(config.ground_angle));
}

void BPTracker::parse_detected_object(std::vector<DetectedRoi> &rois) {
  detections_.clear();
  int index = 0;
  for (auto &roi : rois) {
    roi.generate_type = GEN_TYPE::DET_NEW;
    if (roi.class_label == "truck" || roi.class_label == "bus") {
      detections_["car"].emplace_back(roi.roi_detection.x, roi.roi_detection.y, roi.roi_detection.width,
                                      roi.roi_detection.height, index);
    } else {
      detections_[roi.class_label].emplace_back(roi.roi_detection.x, roi.roi_detection.y, roi.roi_detection.width,
                                                roi.roi_detection.height, index);
    }
    ++index;
  }
}

// std::vector<detection> BPTracker::detection_to_objects(
//    const std::vector<beyondtrack::BPTrackObject> &in_objects) {
//  std::vector<detection> output;
//  for (unsigned int i = 0; i < in_objects.size(); ++i) {
//    detection obj;
//
//    obj.bbox.x = (in_objects[i].bbox_[0] + in_objects[i].bbox_[2]) / 2;
//    obj.bbox.y = (in_objects[i].bbox_[1] + in_objects[i].bbox_[3]) / 2;
//    obj.bbox.w = (in_objects[i].bbox_[2] - in_objects[i].bbox_[0]);
//    obj.bbox.h = (in_objects[i].bbox_[3] - in_objects[i].bbox_[1]);
//    if (obj.bbox.x < 0)
//      obj.bbox.x = 0;
//    if (obj.bbox.y < 0)
//      obj.bbox.y = 0;
//    if (obj.bbox.w < 0)
//      obj.bbox.w = 0;
//    if (obj.bbox.h < 0)
//      obj.bbox.h = 0;
//
//    //    size_t color_index = in_objects[i].object_id_ % colors_.size();
//    //    obj.color.r = colors_[color_index].val[0];
//    //    obj.color.g = colors_[color_index].val[1];
//    //    obj.color.b = colors_[color_index].val[2];
//    //    obj.color.a = 1.0f;
//
//    //    obj.score = 0.0;
//    //    obj.label = in_objects[i].class_type_;
//    //    obj.valid = true;
//
//    obj.id = in_objects[i].object_id_;
//
//    obj.sort_class = -1;
//    //    obj.image_frame = out_message.header.frame_id;
//
//    // set bounding box direction
//    //    tf::Quaternion quat = tf::createQuaternionFromRPY(0.0, 0.0,
//    //    in_objects[i].yaw_); tf::quaternionTFToMsg(quat,
//    //    obj.pose.orientation);
//
//    output.push_back(obj);
//  }
//  return std::move(output);
//}

void BPTracker::UpdateFrame(Frame &frame) {
  for (auto &tracker : trackers_) {
    auto class_label = tracker.get_label();
    auto result = tracker.get_results();
    for (auto &track_roi : result) {
      int index = track_roi.input_index;
      if (track_roi.track_type == 0) {  // DET_NEW
        frame.m_detection_rois[index].track_id = track_roi.object_id_;
        frame.m_detection_rois[index].generate_type = GEN_TYPE::DET_NEW;
      } else if (track_roi.track_type == 1) {
        frame.m_detection_rois[index].track_id = track_roi.object_id_;
        frame.m_detection_rois[index].generate_type = GEN_TYPE::DET_KEEP;
      } else {
        DetectedRoi roi;
        roi.is_valid = true;
        roi.class_label = class_label;
        roi.track_id = track_roi.object_id_;
        roi.generate_type = GEN_TYPE::TRACK_KEEP;
        roi.roi_detection = cv::Rect(cv::Point(track_roi.bbox_[0], track_roi.bbox_[1]),
                                     cv::Point(track_roi.bbox_[2], track_roi.bbox_[3]));
        frame.m_detection_rois.push_back(roi);
      }
    }
  }
}

void BPTracker::Track(std::shared_ptr<Frame> frame) {
  if (camera_info_ok_) {
    if (!use_motion_) {
      pose_ = cv::Mat::zeros(1, 4, CV_64FC1);
    } else {
      // TODO
    }

    parse_detected_object(frame->m_detection_rois);

    for (auto &tracker : trackers_) {
      std::string class_label = tracker.get_label();
      tracker.process(frame->m_imgLrColor, prev_image_, detections_[class_label], pose_, ground_angle_, camera_height_);
    }
    UpdateFrame(*frame);

    UpateDebugImage(frame);

    prev_image_ = frame->m_imgLrColor;
  }
}

void BPTracker::UpdateTrackRoiPos(DetectedRoi &detection_rois, double update_pos_x, double update_pos_y,
                                  double update_timestamp, VELOCITY_TYPE output_vel_type, double theta) {
  // place holder
}
}