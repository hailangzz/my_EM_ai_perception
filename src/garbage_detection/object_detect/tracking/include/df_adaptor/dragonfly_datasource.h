//============================================================================
// Copyright   : PerceptIn
//============================================================================
#ifndef DRAGONFLY_DATASOURCE_H
#define DRAGONFLY_DATASOURCE_H

#include <string>
#include <thread>

#include <Eigen/Geometry>
#include <boost/signals2/signal.hpp>
#include <opencv2/core/core.hpp>

#include <nanomsg/nn.h>
#include <nanomsg/pubsub.h>
#include <nanomsg/reqrep.h>

#include <gnss/gnss_reader.h>
#include <msg_utils/pi_msg_adaptor.h>

#include <df_adaptor/common_types.h>
#include <df_adaptor/data_sender/base_sender.h>
#include <df_adaptor/data_sender/local_callback_sender.h>
#include <df_adaptor/data_sender/transport_protocol_sender.h>
#include <df_adaptor/df_sensors.h>

namespace PIAUTO {
namespace dragonfly {
namespace adaptor {

class DragonflyDataSource {
 public:
  // DragonflyDataSource();
  //~DragonflyDataSource(){}

  enum DataStatus { DATA_ERROR = 0, DATA_RUNING = 1 };

  enum ErrorCode {
    IMU_ERROR = -1,
    IMAGE_ERROR = -2,
    CONNECTION_ERROR = -3,
    UNRESPONSE_ERROR = -4,
    ERROR_HAPPED = -5,
    UNKNOW = -6,
    NO_ERROR = -7
  };

  DataStatus status = DATA_RUNING;
  ErrorCode error_code;

  int encodeStatus() {
    int stat;
    if (status == DataStatus::DATA_RUNING) {
      stat = DataStatus::DATA_RUNING;
    } else {
      stat = error_code;
    }
    return stat;
  }

  void decodeStatus(DataStatus& _status, ErrorCode _error_code) {}

  typedef std::vector<std::string> stringvec_t;

  /*
  typedef boost::signals2::signal<void(std::vector<IMUData> imus)> imu_msg_signal_t;
  typedef boost::signals2::signal<void(GPSData gps)> gps_msg_signal_t;
  typedef boost::signals2::signal<void(const CameraData& left, const CameraData& right)> img_msg_signal_t;

  boost::signals2::connection subscribeToImu(
      const imu_msg_signal_t::slot_type& subscriber);
  boost::signals2::connection subscribeToGps(
      const gps_msg_signal_t::slot_type& subscriber);
  boost::signals2::connection subscribeToImg(
      const img_msg_signal_t::slot_type& subscriber);
  imu_msg_signal_t m_sig_imu;
  gps_msg_signal_t m_sig_gps;
  img_msg_signal_t m_sig_img;

  */

  void SetSender(std::shared_ptr<BaseSender> _sender) { sender_ = _sender; }

  virtual bool start() = 0;

  void StopSending() { enable_sending = false; }

  void StartSending() { enable_sending = true; }

  void stop() {
    is_exit = true;

    LOG(INFO) << "DragonflyDataSource stop(), is_exit set to true";

    LOG(INFO) << "before read imu thread is joined";
    if (mp_thread_readimu.joinable()) {
      mp_thread_readimu.join();
      LOG(INFO) << "read imu thread is joined";
    }

    LOG(INFO) << "before read img thread is joined";
    if (mp_thread_readimg.joinable()) {
      mp_thread_readimg.join();
      LOG(INFO) << "read img thread is joined";
    }

    LOG(INFO) << "before read gps thread is joined";
    if (mp_thread_readgps.joinable()) {
      mp_thread_readgps.join();
      LOG(INFO) << "read gps thread is joined";
    }

    LOG(INFO) << "before read radar thread is joined";
    if (mp_thread_readradar.joinable()) {
      mp_thread_readradar.join();
      LOG(INFO) << "read radar thread is joined";
    }

    LOG(INFO) << "DragonflyDataSource stop(), finish!";
  }

  virtual bool isEnded() { return false; };
  bool is_exit = false;
  bool enable_sending = true;

  std::thread mp_thread_readimu;
  virtual void readImuLoop() = 0;

  std::thread mp_thread_readgps;
  virtual void readGpsLoop() = 0;

  std::thread mp_thread_readimg;
  virtual void readImgLoop() = 0;

  std::thread mp_thread_readradar;
  virtual void readRadarLoop() = 0;

  std::shared_ptr<BaseSender> sender_;

  void ConvertImuFromV1ToV2(IMUData& imu_data) {
    double accel_x = imu_data.linear_acceleration[0];
    double accel_y = imu_data.linear_acceleration[1];
    double accel_z = imu_data.linear_acceleration[2];
    double gyro_x = imu_data.angular_velocity[0];
    double gyro_y = imu_data.angular_velocity[1];
    double gyro_z = imu_data.angular_velocity[2];

    // revert to imuraw
    float acc_x_raw, acc_y_raw, acc_z_raw, gyro_x_raw, gyro_y_raw, gyro_z_raw;
    acc_x_raw = -accel_y;
    acc_y_raw = -accel_x;
    acc_z_raw = -accel_z;
    gyro_x_raw = -gyro_y;
    gyro_y_raw = -gyro_x;
    gyro_z_raw = -gyro_z;

    // imuraw to same_as_cam
    // float acc_x, acc_y, acc_z, gyro_x, gyro_y, gyro_z;
    accel_x = -acc_x_raw;
    accel_y = acc_z_raw;
    accel_z = acc_y_raw;
    gyro_x = -gyro_x_raw;
    gyro_y = gyro_z_raw;
    gyro_z = gyro_y_raw;

    // finish
    imu_data.linear_acceleration[0] = accel_x;
    imu_data.linear_acceleration[1] = accel_y;
    imu_data.linear_acceleration[2] = accel_z;
    imu_data.angular_velocity[0] = gyro_x;
    imu_data.angular_velocity[1] = gyro_y;
    imu_data.angular_velocity[2] = gyro_z;

    // LOG(INFO) << "convert imu";
  }
};
}
}
}
#endif
