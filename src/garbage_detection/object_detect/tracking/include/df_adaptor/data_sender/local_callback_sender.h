//============================================================================
// Copyright   : PerceptIn
// Author: leimeng.xu@perceptin.io
// Date: 2018-9-6
//============================================================================

#ifndef DRAGONFLY_VPSERVER_LOCAL_CALLBACK_SENDER_H
#define DRAGONFLY_VPSERVER_LOCAL_CALLBACK_SENDER_H

#include <df_adaptor/data_sender/base_sender.h>

class LocalCallbackSender : public BaseSender {
 public:
  // LocalCallbackSender();
  // virtual ~LocalCallbackSender() {}

  typedef boost::signals2::signal<void(std::vector<dfadp::IMUData> imus)> imu_msg_signal_t;
  typedef boost::signals2::signal<void(dfadp::GPSData gps)> gps_msg_signal_t;
  typedef boost::signals2::signal<void(dfadp::RadarData radar)> radar_msg_signal_t;
  typedef boost::signals2::signal<void(const dfadp::CameraData& left,
                                       const dfadp::CameraData& right)>
      img_msg_signal_t;

  bool SendImage(const dfadp::CameraData& left,
                 const dfadp::CameraData& right) override {
    m_sig_img(left, right);
    return true;
  }

  bool SendIMU(const std::vector<dfadp::IMUData>& imu) override {
    m_sig_imu(imu);
    return true;
  }

  bool SendGPS(const dfadp::GPSData& gps) override {
    m_sig_gps(gps);
    return true;
  }

  bool SendRadar(const dfadp::RadarData& radar) override {
    m_sig_radar(radar);
    return true;
  }

  /*boost::signals2::connection*/ void subscribeToImu(const imu_msg_signal_t::slot_type& subscriber) {
    m_sig_imu.connect(subscriber);
  }
  /*boost::signals2::connection*/ void subscribeToGps(const gps_msg_signal_t::slot_type& subscriber) {
    m_sig_gps.connect(subscriber);
  }
  /*boost::signals2::connection*/ void subscribeToImg(const img_msg_signal_t::slot_type& subscriber) {
    m_sig_img.connect(subscriber);
  }
  /*boost::signals2::connection*/ void subscribeToRadar(const radar_msg_signal_t::slot_type& subscriber) {
    m_sig_radar.connect(subscriber);
  }

 private:
  imu_msg_signal_t m_sig_imu;
  gps_msg_signal_t m_sig_gps;
  img_msg_signal_t m_sig_img;
  radar_msg_signal_t m_sig_radar;
};

#endif  // DRAGONFLY_VPSERVER_LOCAL_CALLBACK_DATA_RECEIVER_H
