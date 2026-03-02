//============================================================================
// Copyright   : PerceptIn
//============================================================================

#pragma once

#include <fstream>  // std::fstream
#include "df_adaptor/common_types.h"

namespace PIAUTO {
namespace dragonfly {
namespace adaptor {

class RadarReaderOffline {
 public:
  ~RadarReaderOffline();

  RadarReaderOffline(){};

  RadarReaderOffline(const std::string path, const long img_first_stamp_ms);  // timestamp in ms

  void SetTimeDiff(long time_diff){
      // do nothing
  };

  bool ReadRadar(RadarData& radar_data);

  void ParseOneRadarRecord(const std::string& radar_str, RadarData& radar_data);

 private:
  bool first_record_ = true;
  uint64_t epoch_time_diff_ms_ = 0;

  long time_diff_;  // milliseconds, used to control the read speed
  std::fstream radar_file_stream_;
};

}  // namespace adaptor
}  // namespace dragonfly
}  // namespace PIAUTO
