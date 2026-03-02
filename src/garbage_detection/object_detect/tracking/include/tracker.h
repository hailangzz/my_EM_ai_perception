/************************************************
Copyright(C), 2020, PerceptIn
Created by mikaa-mi on 20-2-27.
**************************************************/

#pragma once

#include "frame.h"

/**
 * @class PITracker
 */
class PITracker {
 public:
  PITracker() = default;
  virtual ~PITracker() = default;
  virtual bool Init() = 0;
  virtual void Track(std::shared_ptr<Frame> frame) = 0;
  virtual void UpdateTrackRoiPos(DetectedRoi &detection_roi, double update_pos_x, double update_pos_y,
                                 double update_timestamp, VELOCITY_TYPE output_vel_type, double theta = 0.) = 0;

 protected:
  void UpateDebugImage(std::shared_ptr<Frame> frame);
};
