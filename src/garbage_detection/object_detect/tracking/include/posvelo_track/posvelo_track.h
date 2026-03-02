/************************************************
Copyright(C), 2020, PerceptIn
**************************************************/

#pragma once

#include <piauto_common/object.h>
#include <posvelo_track/base_filter.h>

// A general Tracker for position-velocity problem
class PosVeloTrack {
 public:
  PosVeloTrack(const Object &obs, const double timestamp);
  ~PosVeloTrack() {}
  // update the object after association with current obervation
  void UpdataTrackRoi(Object &obs_radar, const double timestamp);

 private:
  double timestamp_ = 0.0;
  int tracked_times_ = 0;
  double tracking_time_ = 0.0;
  bool is_dead_ = false;
  std::shared_ptr<BaseFilter> filter_ = nullptr;

  // global settings
  static bool use_filter_;
  static std::string chosen_filter_;
};

typedef std::shared_ptr<PosVeloTrack> PosVeloTrackPtr;
