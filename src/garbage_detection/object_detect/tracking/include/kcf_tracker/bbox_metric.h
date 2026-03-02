/************************************************
Copyright(C), 2018, PerceptIn
**************************************************/

#ifndef DRAGONFLY_VPSERVER_PC_BBOX_METRIC_H
#define DRAGONFLY_VPSERVER_PC_BBOX_METRIC_H

#include "frame.h"
#include "kcf_track_roi.h"

class BboxMetric {
 public:
  bool Init();
  bool GetCorrelationMatrix(const std::vector<TrackRoi> &tracked_rois,
                            const std::vector<TrackRoi> &detected_rois,
                            const cv::Mat &image,
                            std::vector<std::vector<float>> &bbox_correlation_matrix);

 private:
  float sz_lim_ = 0.5f;         // max 2d box scale change
  float pos_range_ = 1.3f;      // max 2D center change, based on 2d box size
  //float center_range_ = 10.0f;  // max diff in meter between unfiltered 3d pos

};

#endif //DRAGONFLY_VPSERVER_BBOX_METRIC_H
