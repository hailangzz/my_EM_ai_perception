//============================================================================
// Copyright   : PerceptIn
// Author: leimeng.xu@perceptin.io
// Date: 2018-9-6
//============================================================================

#ifndef DRAGONFLY_VPSERVER_BASE_SENDER_H
#define DRAGONFLY_VPSERVER_BASE_SENDER_H

#include <df_adaptor/common_types.h>
#include <chrono>

namespace dfadp = PIAUTO::dragonfly::adaptor;

class BaseSender {
 public:
  // BaseSender() {}
  // virtual ~BaseSender() {}

  virtual bool SendImage(const dfadp::CameraData& left,
                         const dfadp::CameraData& right) = 0;
  virtual bool SendIMU(const std::vector<dfadp::IMUData>& imu) = 0;
  virtual bool SendGPS(const dfadp::GPSData& gps) = 0;
  virtual bool SendRadar(const dfadp::RadarData& radar) = 0;

  // bool is_exit = false;
  std::chrono::high_resolution_clock::time_point m_prev_time;
};

#endif  // DRAGONFLY_VPSERVER_BASIC_DATA_RECEIVER_H
