// pub_status_node.h
// author: chenrb
// create: 2022-11-14

#ifndef MODULE_STATUS_PUB_STATUS_NODE_H
#define MODULE_STATUS_PUB_STATUS_NODE_H
#include "common/common.h"
#include "algorithm_status.h"
#include "comm/comm.h"
namespace yjh_common_module{
class Comm;
class PubStatusNode
{
public:
    using Ptr = std::shared_ptr<PubStatusNode>;
    PubStatusNode();
    virtual bool Init(const AlgorithmStatus::Ptr& algorithm, const std::string& moduleName);
    virtual void SetPublishRate(const int& hz);
    virtual bool StartPublish();
    virtual void StatusPublishLoop();
    virtual void StatusPublish(); 

private:
    AlgorithmStatus::Ptr algorithmStatus = nullptr;
    Comm::Ptr statusPublisher;
    std::string algorithmModuleName;
    int statusPublishRate = 0;
    int statusPublishIntervalMS = 0;

};

} // namespace yjh_common_module
#endif // MODULE_STATUS_PUB_STATUS_NODE_H 