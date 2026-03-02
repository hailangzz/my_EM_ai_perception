// file_interface.h
// author: chenrb
// create: 2022-11-22
#ifndef COMMON_FILE_FILE_INTERFACE_H_
#define COMMON_FILE_FILE_INTERFACE_H_
#include "common/common.h"
namespace yjh_common_module{
class FileInterface {
 public:
  using Ptr = std::shared_ptr<FileInterface>;
  //根据包名获取包的路径
  virtual std::string GetPackagePath(const std::string& package_name) = 0; 
};

} // namespace yjh_common_module
#endif // COMMON_FILE_FILE_INTERFACE_H_
