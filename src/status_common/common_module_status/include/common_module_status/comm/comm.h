// comm.h
// author: chenrb
// create: 2022-11-14

#ifndef MODULE_STATUS_COMM_H
#define MODULE_STATUS_COMM_H
#include "common/common.h"
#include <vector>
namespace yjh_common_module{
class Comm
{
public:
    using Ptr = std::shared_ptr<Comm>;
    using ModuleStatus = std::vector<uint8_t>;
    using Descriptions = std::vector<std::string>;
    virtual bool Init(const std::string& moduleName)=0;
    virtual bool SendModuleStatus(const ModuleStatus& status, const Descriptions& descr)=0;

private:

};

} // namespace yjh_common_module
#endif // MODULE_STATUS_COMM_H 