//============================================================================
// Copyright   : PerceptIn
//============================================================================
#ifndef DRAGONFLY_RTDATA_H
#define DRAGONFLY_RTDATA_H


#include <string>
#include <thread>
#include <memory>

#include <boost/signals2/signal.hpp>
#include <opencv2/core/core.hpp>
#include <Eigen/Geometry>

#include <df_adaptor/dragonfly_datasource.h>
#include <PI_Dragonfly.h>

namespace PIAUTO {  namespace dragonfly { namespace adaptor {

class DragonflyRTData: public DragonflyDataSource
{
public:
  DragonflyRTData(bool use_gps = false, const std::string gps_device = "/dev/ttyS0", const double fps_th = -1.0);

  ~DragonflyRTData();

  bool start() override;


  /**
   * @brief      Adds a image listener, which donot block main pub-sub stream.
   *
   * @param[in]  addr  The address
   */
  //void addCousinImageListener(const std::string addr);

private:
  void readImuLoop() override;
  void readAndDumpImuLoop(std::string& path);
  void readImgLoop() override;
  void readAndDumpImgLoop(std::string& path);
  void readGpsLoop() override;
  void readRadarLoop() override;

private:
  cv::Mat readImageFromFrame(PI::ImageData& frame);
  cv::Mat readGrayFromFrame(PI::ImageData& frame);

  std::shared_ptr<PIAUTO::gnss::GnssReader> rtk_reader_ = nullptr;
  PI::ImageReader imageReader;
  PI::IMUReader imuReader;
  double fps_th = -1.0;

  bool m_use_gps;

  unsigned long long diff_gpslocaltime_imutime;
  bool set_diff_gpslocaltime_imutime = false;

  std::vector<PIAUTO::gnss::gnss_data_t> gps_buffer;
  PIAUTO::gnss::gnss_data_t g_latest_pushback_gps;
  PIAUTO::gnss::gnss_data_t g_latest_gps;
  double g_latest_timestamp;

  std::string gps_device_;

  bool b_read_image_blocking_on_ = true;
  bool b_publish_image_running_ = false;

  std::shared_ptr<std::thread> p_publish_image_thread_;

  uint64_t time_epoch_diff_ms_ = 0;
  bool apply_epoch_time_ = true;
};

}}}

#endif
