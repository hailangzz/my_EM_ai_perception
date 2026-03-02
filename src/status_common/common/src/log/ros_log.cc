#include "common/log/ros_log.h"
#include "common/time.h"
#include <ros/ros.h>
namespace yjh_common_module {
void ROSLog::Debug(const std::string& node_name, const std::string& func_name, const std::string& msg) {
  ROS_DEBUG("[%s][%s][%s] %s", Time::DataTime().c_str(), node_name.c_str(), func_name.c_str(), msg.c_str());
}

void ROSLog::Info(const std::string& node_name, const std::string& func_name, const std::string& msg) {
  ROS_INFO("[%s][%s][%s] %s", Time::DataTime().c_str(), node_name.c_str(), func_name.c_str(), msg.c_str());
}

void ROSLog::Warn(const std::string& node_name, const std::string& func_name, const std::string& msg) {
  ROS_WARN("[%s][%s][%s] %s", Time::DataTime().c_str(), node_name.c_str(), func_name.c_str(), msg.c_str());
}

void ROSLog::Error(const std::string& node_name, const std::string& func_name, const std::string& msg) {
  ROS_ERROR("[%s][%s][%s] %s", Time::DataTime().c_str(), node_name.c_str(), func_name.c_str(), msg.c_str());
}

void ROSLog::Fatal(const std::string& node_name, const std::string& func_name, const std::string& msg) {
  ROS_FATAL("[%s][%s][%s] %s", Time::DataTime().c_str(), node_name.c_str(), func_name.c_str(), msg.c_str());
}
}