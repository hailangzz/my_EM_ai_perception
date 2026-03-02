// ros_log.h
// author: chenrb
// create: 2022-11-22

#ifndef COMMON_LOG_ROS_LOG_H_
#define COMMON_LOG_ROS_LOG_H_
#include "log_interface.h"
namespace yjh_common_module {
class ROSLog: public LogInterface {
 public:
  using Ptr = std::shared_ptr<ROSLog>;
  virtual void Debug(const std::string& node_name, const std::string& func_name, const std::string& msg) override;
  virtual void Info(const std::string& node_name, const std::string& func_name, const std::string& msg) override;
  virtual void Warn(const std::string& node_name, const std::string& func_name, const std::string& msg) override;
  virtual void Error(const std::string& node_name, const std::string& func_name, const std::string& msg) override;
  virtual void Fatal(const std::string& node_name, const std::string& func_name, const std::string& msg) override;
};
} // namespace yjh_common_module
#endif // COMMON_LOG_ROS_LOG_H_ 