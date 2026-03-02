#include "common/file/ros_file.h"
#include <ros/package.h>
namespace yjh_common_module {
ROSFile::ROSFile() {

}
std::string ROSFile::GetPackagePath(const std::string& package_name) {
  std::string path = ros::package::getPath(package_name);
  if(path.empty())   {
    return path; 
  }
  if(path.back()=='/')
  {
    path.pop_back();
  }
  return path;  
}
}