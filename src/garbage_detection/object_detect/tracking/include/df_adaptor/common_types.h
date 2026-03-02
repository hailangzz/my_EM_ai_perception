/************************************************
Copyright(C), 2018, PerceptIn
**************************************************/

#ifndef DRAGONFLY_COMMON_TYPES_H
#define DRAGONFLY_COMMON_TYPES_H

#include <Eigen/Geometry>
#include <boost/signals2/signal.hpp>
#include <opencv2/core/core.hpp>
#include "common.h"


// #include <gnss/gnss_reader.h>

namespace PIAUTO {
namespace dragonfly {
namespace adaptor {

struct Pose3D {
  double x;        // unit: meter
  double y;        // unit: meter
  double z;        // unit: meter
  double heading;  // in vehicle coordinate, unit: radian

  Pose3D &operator=(const Pose3D &rhs) {
    if (this != &rhs) {
      x = rhs.x;
      y = rhs.y;
      z = rhs.z;
      heading = rhs.heading;
    }
    return *this;
  }
};

struct Velocity3D {
  double vel_x;  // unit: meter/s
  double vel_y;  // unit: meter/s
  double vel_z;  // unit: meter/s

  Velocity3D &operator=(const Velocity3D &rhs) {
    if (this != &rhs) {
      vel_x = rhs.vel_x;
      vel_y = rhs.vel_y;
      vel_z = rhs.vel_z;
    }
    return *this;
  }
};

struct RadarProjection {
  int reproj_img_x;
  int reproj_img_y;
  double depth_cam_coord;
  double depth_veh_coord;
  Velocity3D velocity;

  RadarProjection &operator=(const RadarProjection &rhs) {
    if (this != &rhs) {
      reproj_img_x = rhs.reproj_img_x;
      reproj_img_y = rhs.reproj_img_y;
      depth_cam_coord = rhs.depth_cam_coord;
      depth_veh_coord = rhs.depth_veh_coord;
      velocity = rhs.velocity;
    }
    return *this;
  }
};

struct IMUData {
  double stamp;

  Eigen::Vector4d orientation;
  Eigen::Vector3d angular_velocity;
  Eigen::Vector3d linear_acceleration;

  ////magnetometer imu fusion
  // bool is_fusion = false;
  // Eigen::Vector3d angle_fusion;
  // Eigen::Vector3d angular_velocity_fusion;

  // Eigen::Vector3d angular_velocity_correct;
};

struct CustomIMURecord {
  long timestamp;
  float accel_x, accel_y, accel_z;
  float gyro_x, gyro_y, gyro_z;
  // float mag_x, mag_y, mag_z;
  // bool has_mag = false;
};

// typedef PIAUTO::gnss::gnss_data_t GPSData;

struct CameraData {
  double stamp;

  std::string name;

  cv::Mat image;

  CameraData() {}

  CameraData(double st, std::string nm, cv::Mat img) : stamp(st), name(nm) { image = img.clone(); }

  CameraData(const CameraData &rhs) {
    stamp = rhs.stamp;
    name = rhs.name;
    image = rhs.image.clone();
  }

  CameraData &operator=(const CameraData &rhs) {
    if (this != &rhs) {
      stamp = rhs.stamp;
      name = rhs.name;
      image = rhs.image.clone();
    }
    return *this;
  }
};

struct RadarData {
  int sensor_id;
  int obj_id;
  double timestamp;     // unit: millisecond
  uint64_t linux_time;  // unit: millisecond
  Pose3D pose;
  Velocity3D velocity;  // obstacle velocity
  double power;
  double confidence;

  RadarData &operator=(const RadarData &rhs) {
    if (this != &rhs) {
      sensor_id = rhs.sensor_id;
      obj_id = rhs.obj_id;
      timestamp = rhs.timestamp;
      linux_time = rhs.linux_time;
      pose = rhs.pose;
      velocity = rhs.velocity;
      power = rhs.power;
      confidence = rhs.confidence;
    }
    return *this;
  }
};

struct PIPerceptionImageDataMsg {
  double stamp;
  unsigned char left_data[DEFAULT_IMAGE_FULL_WIDTH * DEFAULT_IMAGE_FULL_HEIGHT * 3 / 2];  // color
  unsigned char right_data[DEFAULT_IMAGE_FULL_WIDTH * DEFAULT_IMAGE_FULL_HEIGHT];         // grayscale
};

struct PIPerceptionImgDebugMsg {
  double stamp;
  unsigned char data[DEFAULT_IMAGE_FULL_WIDTH * DEFAULT_IMAGE_FULL_HEIGHT * 3];  // RGB image
};
}
}
}

#endif  // DRAGONFLY_COMMON_TYPES_H
