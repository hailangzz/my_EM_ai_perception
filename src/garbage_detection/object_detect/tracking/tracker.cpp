/************************************************
Copyright(C), 2020, PerceptIn
Created by mikaa-mi on 20-2-27.
**************************************************/

#include "tracker.h"

void PITracker::UpateDebugImage(std::shared_ptr<Frame> frame) {
  cv::Mat image_tracker_result = frame->m_imgLrColor.clone();

  for (int i = 0; i < frame->m_detection_rois.size(); i++) {
    if (!frame->m_detection_rois[i].is_valid) {
      continue;
    }

    cv::Scalar color;
    int thickness = 2;
    int lineType = 8;

    if (frame->m_detection_rois[i].generate_type == GEN_TYPE::DET_NEW) {
      color = cv::Scalar(0, 255, 0); // green
    } else if (frame->m_detection_rois[i].generate_type == GEN_TYPE::DET_KEEP) {
      color = cv::Scalar(255, 0, 0); // blue
    } else if (frame->m_detection_rois[i].generate_type ==
               GEN_TYPE::TRACK_KEEP) {
      color = cv::Scalar(0, 0, 255); // red
      thickness = 4;
      lineType = 4;
    } else if (frame->m_detection_rois[i].generate_type == GEN_TYPE::ERASE) {
      color = cv::Scalar(0, 0, 0);
    }

    cv::rectangle(image_tracker_result,
                  frame->m_detection_rois[i].roi_detection, color, thickness,
                  lineType);
    cv::putText(
        image_tracker_result,
        " tid:" + std::to_string(frame->m_detection_rois[i].track_id),
        frame->m_detection_rois[i].roi_detection.tl(), cv::FONT_HERSHEY_SIMPLEX,
        1.0, cv::Scalar(0, 255, 0), thickness);
    // cv::putText(
    //   image_tracker_result,
    //   /*" tid:" + */ frame->m_detection_rois[i].class_label,
    //   frame->m_detection_rois[i].roi_detection.tl(), cv::FONT_HERSHEY_SIMPLEX,
    //   1.0, cv::Scalar(0, 255, 0), thickness);
    

    // cv::putText(image_tracker_result, " did:" +
    // std::to_string(frame->m_detection_rois[i].detect_id),
    //             cv::Point(frame->m_detection_rois[i].roi_detection.br().x
    //             - 60,
    //                       frame->m_detection_rois[i].roi_detection.br().y),
    //             cv::FONT_HERSHEY_SIMPLEX, 0.75, cv::Scalar(0, 0, 255),
    //             thickness);
  }

  cv::putText(image_tracker_result, std::to_string(frame->m_index),
              cv::Point(100, 80), cv::FONT_HERSHEY_SIMPLEX, 0.75,
              cv::Scalar(0, 0, 255), 2);

  image_tracker_result.copyTo(frame->m_tracking_debug);
}