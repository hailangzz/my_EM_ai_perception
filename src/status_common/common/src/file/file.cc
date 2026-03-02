#include "common/file.h"
#include "common/file/ros_file.h"
namespace yjh_common_module {
FileInterface::Ptr File::file_interface_ = std::make_shared<ROSFile>();
std::string File::GetPackagePath(const std::string& package_name) {
  return file_interface_->GetPackagePath(package_name);
}
}