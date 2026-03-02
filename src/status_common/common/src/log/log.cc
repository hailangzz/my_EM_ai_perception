#include "common/log.h"
#include "common/log/ros_log.h"
namespace yjh_common_module{
LogInterface::Ptr Log::log_interface_ = std::make_shared<ROSLog>();
void Log::Debug(const std::string& node_name, const std::string& func_name, const std::string& msg) {
  log_interface_->Debug(node_name, func_name, msg);
}

void Log::Info(const std::string& node_name, const std::string& func_name, const std::string& msg) {
  log_interface_->Info(node_name, func_name, msg);
}

void Log::Warn(const std::string& node_name, const std::string& func_name, const std::string& msg) {
  log_interface_->Warn(node_name, func_name, msg);
}

void Log::Error(const std::string& node_name, const std::string& func_name, const std::string& msg) {
  log_interface_->Error(node_name, func_name, msg);
}

void Log::Fatal(const std::string& node_name, const std::string& func_name, const std::string& msg) {
  log_interface_->Fatal(node_name, func_name, msg);
}
}