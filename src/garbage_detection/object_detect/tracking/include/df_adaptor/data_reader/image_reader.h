//============================================================================
// Copyright   : PerceptIn
//============================================================================

#pragma once

#include "df_adaptor/common_types.h"

namespace PIAUTO {
namespace dragonfly {
namespace adaptor {

#define IMAGE_FILENAME_TIMESTAMP_BEGIN 13

class ImageReaderOffline {
 public:
  ~ImageReaderOffline(){};

  ImageReaderOffline(){};

  ImageReaderOffline(const std::string path, const std::string dataset_type);

  long GetFirstTimeStamp();

  void SetTimeDiff(long timediff);

  bool ReadImage(CameraData& left, CameraData& right);

 private:
  std::string path_;
  std::string dataset_type_;
  long first_data_time_;
  long timediff_;  // milliseconds
  std::vector<std::string> allimages_l;
  int last_select_idx_ = -1;
  long last_real_time = -1;
};
}
}
}
