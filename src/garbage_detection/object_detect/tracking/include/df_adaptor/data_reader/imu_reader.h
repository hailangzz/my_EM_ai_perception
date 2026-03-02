//============================================================================
// Copyright   : PerceptIn
//============================================================================

#pragma once

#include "df_adaptor/common_types.h"

#include <functional>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <algorithm>

namespace PIAUTO {
namespace dragonfly {
namespace adaptor {


class ImuReaderOffline {
 public:
  ~ImuReaderOffline();

  ImuReaderOffline(){};

  ImuReaderOffline(const std::string path, const long img_first_stamp);

  //long GetFirstTimeStamp();

  void SetTimeDiff(long timediff);

  bool ReadImu(IMUData& imu_data);

 private:

  CustomIMURecord parse_one_imurecord(const std::string &imu_str);

  std::string path_;
  std::string dataset_type_;
  long timediff_;  // milliseconds

  std::fstream f1;
  const int line_size = 200;
  const int imu_ign = 40;
  int preload_count_left = 250; // 750/250 = 3 seonds
  bool preload_end = false;


  //std::vector<std::string> allimages_l;
  //int last_select_idx_ = -1;
  long last_real_time = -1;
};
}
}
}
