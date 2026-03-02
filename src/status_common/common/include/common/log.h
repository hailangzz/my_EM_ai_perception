// log.h
// author: chenrb
// create: 2022-11-14

#ifndef COMMON_LOG_H
#define COMMON_LOG_H
#include "common/log/log_interface.h"
namespace yjh_common_module {
class Log {
 public:
  static void Debug(const std::string& node_name, const std::string& func_name, const std::string& msg);
  static void Info(const std::string& node_name, const std::string& func_name, const std::string& msg);
  static void Warn(const std::string& node_name, const std::string& func_name, const std::string& msg);
  static void Error(const std::string& node_name, const std::string& func_name, const std::string& msg);
  static void Fatal(const std::string& node_name, const std::string& func_name, const std::string& msg);
 private:
  static LogInterface::Ptr log_interface_;
};
} // namespace yjh_common_module
#endif // COMMON_LOG_H 