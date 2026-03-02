//============================================================================
// Copyright   : PerceptIn
//============================================================================

#pragma once

#include "df_adaptor/common_types.h"

#include <algorithm>
#include <fstream>
#include <functional>
#include <iostream>
#include <sstream>
#include <string>

namespace PIAUTO {
namespace dragonfly {
namespace adaptor {

class GpsReaderOffline {
 public:
  ~GpsReaderOffline();

  GpsReaderOffline(){};

  GpsReaderOffline(const std::string path, const long img_first_stamp);

  // long GetFirstTimeStamp();

  void SetTimeDiff(long timediff);

  bool ReadGps(GPSData& gps_data);

 private:
  GPSData parse_one_gpsrecord(const std::string &gps_str);

  std::string path_;
  std::string dataset_type_;
  long timediff_;  // milliseconds

  std::fstream gps_file_stream;
  double last_gps_time = -1;

};
}
}
}
