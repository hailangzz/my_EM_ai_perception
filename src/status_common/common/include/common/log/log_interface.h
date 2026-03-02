// log_interface.h
// author: chenrb
// create: 2022-11-22

#ifndef COMMON_LOG_LOG_INTERFACE_H_
#define COMMON_LOG_LOG_INTERFACE_H_
#include "common/common.h"
namespace yjh_common_module {
class LogInterface {
 public:
  using Ptr = std::shared_ptr<LogInterface>;
  virtual void Debug(const std::string& node_name, const std::string& func_name, const std::string& msg)=0;
  virtual void Info(const std::string& node_name, const std::string& func_name, const std::string& msg)=0;
  virtual void Warn(const std::string& node_name, const std::string& func_name, const std::string& msg)=0;
  virtual void Error(const std::string& node_name, const std::string& func_name, const std::string& msg)=0;
  virtual void Fatal(const std::string& node_name, const std::string& func_name, const std::string& msg)=0;
};
} // namespace yjh_common_module
#endif // COMMON_LOG_LOG_INTERFACE_H_ 