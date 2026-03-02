// file.h
// author: chenrb
// create: 2022-11-14

#ifndef COMMON_FILE_H_
#define COMMON_FILE_H_
#include "file/file_interface.h"
namespace yjh_common_module{
class File {
 public:
  //根据包名获取包的路径
  static std::string GetPackagePath(const std::string& package_name);
 private:
  static FileInterface::Ptr file_interface_;
};

} // namespace yjh_common_module
#endif // COMMON_FILE_H_
