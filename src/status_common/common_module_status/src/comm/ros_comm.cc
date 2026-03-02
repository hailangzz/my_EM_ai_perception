#include "common_module_status/comm/ros_comm.h"

namespace yjh_common_module{
ROSComm::ROSComm()
{

}

bool ROSComm::Init(const std::string& moduleName)
{
    std::string statusPubTopic = "/"+moduleName+"/module_status";
    nh = ros::NodeHandle("common_module_status");
    statusPub = nh.advertise<common_msgs::ModuleStatus>(statusPubTopic, 1);
    return true;
}

bool ROSComm::SendModuleStatus(const ModuleStatus& status, const Descriptions& descrs)
{
    common_msgs::ModuleStatus moduleStatus;
    moduleStatus.time = ros::Time::now();
    moduleStatus.status_code = status;
    for(auto desc : descrs)
    {
        if(desc.empty())
        {
            continue;
        }
        moduleStatus.desc.push_back(desc);
    }
    statusPub.publish(moduleStatus);
    return true;
}

}