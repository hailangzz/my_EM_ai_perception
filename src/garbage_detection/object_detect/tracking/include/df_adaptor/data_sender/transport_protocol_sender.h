//
// Created by andy on 18-9-6.
//

#ifndef DRAGONFLY_VPSERVER_TRANSPORT_PROTOCOL_SENDER_H
#define DRAGONFLY_VPSERVER_TRANSPORT_PROTOCOL_SENDER_H

#include "df_adaptor/data_sender/base_sender.h"
#include "df_adaptor/util.h"

class TransportProtocolSender : public BaseSender {
 public:
  TransportProtocolSender() {
    // image_pub_ptr = std::make_shared<PIAUTO::msg::Publisher<ImageRawData>>("image", "tcp://0.0.0.0:2444") ;
    // imu_pub_ptr = std::make_shared<PIAUTO::msg::Publisher<IMURawData>>("imu", "tcp://0.0.0.0:2555") ;
  }

  void subscribeToImg(const std::shared_ptr<PIAUTO::msg::Publisher<ImageRawData>> &_image_pub_ptr) {
    image_pub_ptr = _image_pub_ptr;
  }

  void subscribeToImu(const std::shared_ptr<PIAUTO::msg::Publisher<IMURawData>> &_imu_pub_ptr) {
    imu_pub_ptr = _imu_pub_ptr;
  }

  virtual ~TransportProtocolSender() {}

  bool SendImage(const dfadp::CameraData &left, const dfadp::CameraData &right) override {
    ImageRawData msg;
    msg.stamp = left.stamp;
    memcpy(msg.left_data, left.image.data, ImageRawData_left_size);
    memcpy(msg.right_data, right.image.data, ImageRawData_right_size);
    image_pub_ptr->publish(msg);
    return true;
  }

  bool SendIMU(const std::vector<dfadp::IMUData> &imu) override {
    for (unsigned int i = 0; i < imu.size(); ++i) {
      IMURawData msg;
      msg.stamp = imu[i].stamp;
      msg.gyro_x = imu[i].angular_velocity[0];
      msg.gyro_y = imu[i].angular_velocity[1];
      msg.gyro_z = imu[i].angular_velocity[2];
      msg.acc_x = imu[i].linear_acceleration[0];
      msg.acc_y = imu[i].linear_acceleration[1];
      msg.acc_z = imu[i].linear_acceleration[2];
      imu_pub_ptr->publish(msg);
    }
    return true;
  }

  bool SendGPS(const dfadp::GPSData &gps) override { return true; }

  bool SendRadar(const dfadp::RadarData &radar) override { return true; }

 private:
  std::shared_ptr<PIAUTO::msg::Publisher<ImageRawData>> image_pub_ptr;
  std::shared_ptr<PIAUTO::msg::Publisher<IMURawData>> imu_pub_ptr;
  // std::shared_ptr<PIAUTO::msg::Publisher<IMURawData>> gps_pub_ptr;
};

#endif  // DRAGONFLY_VPSERVER_TRANSPORT_PROTOCOL_DATA_RECEIVER_H
