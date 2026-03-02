//============================================================================
// Copyright   : PerceptIn
//============================================================================
#ifndef DRAGONFLY_NETWORK_ADAPTOR_H
#define DRAGONFLY_NETWORK_ADAPTOR_H

#include <memory>
#include <string>
#include <thread>

#include <Eigen/Geometry>
#include <boost/signals2/signal.hpp>
#include <opencv2/core/core.hpp>

#include <df_adaptor/dragonfly_datasource.h>
//#include <df_adaptor/dispatcher_com.h>
#include <PI_Dragonfly.h>

namespace PIAUTO {
namespace dragonfly {
namespace adaptor {

class DragonflyRTThroughNetwork : public DragonflyDataSource {
 public:
  DragonflyRTThroughNetwork(const std::string& server_addr, const bool& use_gps, const std::string& config,
                            const bool& use_dfsensor = false, const bool& apply_epoch_time = true);

  ~DragonflyRTThroughNetwork();

  bool start() override;

  // bool gps_init() override ;
  // PIAUTO::gnss::gnss_data_t get_gps_data(double timestamp) override;

 private:
  void readImuLoop() override{
      // do nothing
  };
  void readImgLoop() override{
      // do nothing
  };
  void readGpsLoop() override;

  void readRadarLoop() override{
      // do nothing
  };

  void dfsensor_callback(const DFDispatcherPackage& msg);
  void imu_callback(const IMURawData& msg);
  void image_callback(const ImageRawData& msg);

  std::thread mp_thread_checkstatus;
  void checkStatus();

  std::thread mp_thread_pubimus;
  std::thread mp_thread_pubimg;

  std::string m_server_addr_;

  std::shared_ptr<PIAUTO::gnss::GnssReader> rtk_reader_;
  bool m_use_gps;
  std::string gps_device_;

  double latest_image_stamp = -1.0;
  double latest_imu_stamp = -1.0;
  uint64_t time_epoch_diff_ms_ = 0;
  bool apply_epoch_time_ = true;
  bool use_dfsensor_ = false;
  std::shared_ptr<PIAUTO::msg::Subscriber<DFDispatcherPackage>> sub_ptr;
  std::shared_ptr<PIAUTO::msg::Subscriber<ImageRawData>> image_sub_ptr;
  std::shared_ptr<PIAUTO::msg::Subscriber<IMURawData>> imu_sub_ptr;

  std::shared_ptr<PIAUTO::dragonfly::adaptor::DragonFlySensor> dfsensor;
};
}
}
}

#endif  // DRAGONFLY_NETWORK_ADAPTOR_H
