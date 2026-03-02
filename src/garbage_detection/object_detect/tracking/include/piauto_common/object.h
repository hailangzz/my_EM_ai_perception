/************************************************
Copyright(C), 2020, PerceptIn
**************************************************/

#pragma once

#include <Eigen/Dense>
#include <memory>
#include <vector>

struct alignas(16) Object {
  void operator=(const Object &src) {
    pos = src.pos;
    velocity = src.velocity;
    pos_uncertainty = src.pos_uncertainty;
    velocity_uncertainty = src.velocity_uncertainty;
    class_label = src.class_label;
  }

  Eigen::Vector3d pos = Eigen::Vector3d(0, 0, 0);
  Eigen::Vector3d velocity = Eigen::Vector3d(0, 0, 0);
  Eigen::Matrix3d pos_uncertainty;  // minor uncertainty
  Eigen::Matrix3d velocity_uncertainty;
  std::string class_label;
};

// struct ObjectsPack {
//  std::vector<Object> multi_objects;
//  double timestamp; // linux epoch time, in sec
//};
