//============================================================================
// Copyright   : PerceptIn
//============================================================================
#ifndef DRAGONFLY_DATASET_PARSER_H
#define DRAGONFLY_DATASET_PARSER_H

#include <condition_variable>  // std::condition_variable
#include <mutex>               // std::mutex, std::unique_lock
#include <string>
#include <thread>  // std::thread

#include <fstream>
#include <iostream>

#include <Eigen/Geometry>
#include <boost/signals2/signal.hpp>
#include <opencv2/core/core.hpp>

#include <df_adaptor/dragonfly_datasource.h>

#include <df_adaptor/data_reader/gps_reader.h>
#include <df_adaptor/data_reader/image_reader.h>
#include <df_adaptor/data_reader/imu_reader.h>
#include <df_adaptor/data_reader/radar_reader.h>

namespace PIAUTO {
namespace dragonfly {
namespace adaptor {

#define IMAGE_FILENAME_FULL_LENGTH 26
#define IMAGE_FILENAME_TIMESTAMP_BEGIN 13

class DragonflyDatasetParser : public DragonflyDataSource {
 public:
  DragonflyDatasetParser(std::string path, bool use_gps = false, std::string dataset_type = "yuv", bool use_imu = true,
                         bool use_radar = false);
  ~DragonflyDatasetParser();

  bool start() override;

  bool isEnded() override { return (is_ended_imu_ & is_ended_img_ & is_ended_gps_ & is_ended_radar_); }

  bool setDownsampleRate(int rate) {
    if (rate < 1 || rate > 5) {
      LOG(ERROR) << "DownSample Setting not supported";
      return false;
    }

    downsampling_rate = rate;

    // set imu preload window size.
    imu_advance_window = 4 * (1.0 / default_img_FPS * downsampling_rate);

    return true;
  }

 public:
  // bool gps_init() override ;
  // PIAUTO::gnss::gnss_data_t get_gps_data(double timestamp) override;

 private:
  void readImuLoop() override;

  void readImgLoop() override;

  void readGpsLoop() override;

  void readRadarLoop() override;

 private:
  std::string path_;
  std::string dataset_type_;

  bool is_ended_imu_ = true;
  bool is_ended_img_ = true;
  bool is_ended_gps_ = true;
  bool is_ended_radar_ = true;

  stringvec_t allimages_l;
  // stringvec_t allimages_r;

  stringvec_t getAllImages();

  int gps_record_index = 0;
  std::fstream gps_file_stream;
  PIAUTO::gnss::gnss_data_t last_record;

  const int default_img_FPS = 30;
  int downsampling_rate = 1;

  // default: 33ms which equals one image frame interval
  double imu_advance_window = 0.033;  // unit: s
  double img_gap_window = 0.4;        // unit: s

  double imu_stamp = 0.0;
  double img_stamp = 0.0;

  double img_first_stamp = 0.0;

  std::shared_ptr<ImageReaderOffline> image_reader_offline_;
  std::shared_ptr<ImuReaderOffline> imu_reader_offline_;
  std::shared_ptr<GpsReaderOffline> gps_reader_offline_;
  std::shared_ptr<RadarReaderOffline> radar_reader_offline_;
  bool use_gps_;
  bool use_imu_;
  bool use_radar_;
};
}
}
}
#endif
