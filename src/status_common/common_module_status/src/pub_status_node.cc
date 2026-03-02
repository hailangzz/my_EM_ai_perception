#include "common_module_status/comm/ros_comm.h"
#include "common_module_status/pub_status_node.h"
#include <thread>
#include <chrono>
namespace yjh_common_module
{
PubStatusNode::PubStatusNode()
{

}

bool PubStatusNode::Init(const AlgorithmStatus::Ptr& algorithm, const std::string& moduleName)
{
    if(algorithm == nullptr)
    {
        return false;
    }
    algorithmStatus = algorithm;
    statusPublisher = std::make_shared<ROSComm>();
    statusPublisher->Init(moduleName);
    algorithmModuleName = moduleName;
    return true;
}

void PubStatusNode::SetPublishRate(const int& hz)
{
    statusPublishRate = hz;
    statusPublishIntervalMS = 1000/hz;
}

bool PubStatusNode::StartPublish()
{
    std::shared_ptr<std::thread> thread = std::make_shared<std::thread>(std::bind(&PubStatusNode::StatusPublishLoop, this));
    thread->detach();
    return true;
}

void PubStatusNode::StatusPublishLoop()
{
    while(true)
    {
        StatusPublish();
        std::this_thread::sleep_for(std::chrono::milliseconds(statusPublishIntervalMS));
    }
}

void PubStatusNode::StatusPublish()
{
    SharedLock lockStatus(algorithmStatus->statusMutex);
    SharedLock lockDescr(algorithmStatus->descrMutex);
    //计算总体状态
    algorithmStatus->SetGlobalStatus(AlgorithmStatus::Status::Info);
    for(uint32_t i=1; i<algorithmStatus->moduleStatus.size(); i++)
    {
        if(algorithmStatus->moduleStatus[i]>0)
        {
            if(i<=algorithmStatus->fatalStatusEndByteIdx)
            {
                algorithmStatus->SetGlobalStatus(AlgorithmStatus::Status::Fatal);
                break;
            }
            if(i<=algorithmStatus->errorStatusEndByteIdx)
            {
                algorithmStatus->SetGlobalStatus(AlgorithmStatus::Status::Error);
                break;
            }
            if(i<=algorithmStatus->warnStatusEndByteIdx)
            {
                algorithmStatus->SetGlobalStatus(AlgorithmStatus::Status::Warn);
                break;
            }
        }
    }
    statusPublisher->SendModuleStatus(algorithmStatus->moduleStatus, algorithmStatus->descriptions);
}

}