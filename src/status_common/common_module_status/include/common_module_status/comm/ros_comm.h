// ros_comm.h
// author: chenrb
// create: 2022-11-14

#ifndef MODULE_STATUS_ROS_COMM_H
#define MODULE_STATUS_ROS_COMM_H
#include "comm.h"
#include <ros/ros.h>
#include "common_msgs/ModuleStatus.h"
namespace yjh_common_module{
class ROSComm: public Comm
{
public:
    using Ptr = std::shared_ptr<ROSComm>;
    ROSComm();
    virtual bool Init(const std::string& moduleName) override;
    virtual bool SendModuleStatus(const ModuleStatus& status, const Descriptions& descrs) override;

private:
    ros::NodeHandle nh;
    ros::Publisher statusPub;

};

} // namespace yjh_common_module
#endif // MODULE_STATUS_ROS_COMM_H 