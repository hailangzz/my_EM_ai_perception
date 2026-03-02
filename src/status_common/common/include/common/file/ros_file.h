// ros_file.h
// author: chenrb
// create: 2022-11-22
#ifndef COMMON_FILE_ROS_FILE_H_
#define COMMON_FILE_ROS_FILE_H_
#include "file_interface.h"
namespace yjh_common_module{
class ROSFile: public FileInterface {
 public:
  using Ptr = std::shared_ptr<ROSFile>;
  //根据包名获取包的路径
  ROSFile();
  virtual std::string GetPackagePath(const std::string& package_name) override; 
};

} // namespace yjh_common_module
#endif // COMMON_FILE_ROS_FILE_H_