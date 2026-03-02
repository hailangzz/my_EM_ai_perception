#include "common_module_status/algorithm_status.h"
#include "common_module_status/node_info.h"
#include "common/log.h"
#include <cstring>
namespace yjh_common_module{
AlgorithmStatus::AlgorithmStatus()
{

}

bool AlgorithmStatus::Init(const uint32_t& sizeStatus, const uint32_t& sizeDescr)
{
    std::string funcName = "AlgorithmStatus::Init";
    try
    {
        moduleStatus.resize(sizeStatus);
        descriptions.resize(sizeDescr);
    }
    catch(std::exception e)
    {
        Log::Error(nodeNameString, funcName, "resize moduleStatus or description failed");
        return false;
    }
    return true;
}

bool AlgorithmStatus::ResetAll()
{
    UniqueLock lockStatus(statusMutex);
    if(moduleStatus.empty())
    {
        return true;
    }
    memset(moduleStatus.data(), 0, moduleStatus.size());
    UniqueLock lockDescr(descrMutex);
    descriptions.clear();
    return true;
}

bool AlgorithmStatus::SetGlobalStatus(const AlgorithmStatus::Status& status)
{
    if(moduleStatus.size()<1)
    {
        return false;
    }
    moduleStatus[0] = uint8_t(status);    
    return true;
}

bool AlgorithmStatus::GetGlobalStatus(AlgorithmStatus::Status& status)
{
    SharedLock lock(statusMutex);
    if(moduleStatus.empty())
    {
        return false;
    }
    status = AlgorithmStatus::Status(moduleStatus[0]&0x03);
    return true;
}

bool AlgorithmStatus::SetBitStatus(const uint32_t& index, const bool& status)
{
    std::string funcName = "AlgorithmStatus::SetBitStatus";
    int iByte = index/8 + 1;
    int iBit  = index%8;
    UniqueLock lock(statusMutex);
    if(moduleStatus.size()-1 < iByte)
    {
        Log::Error(nodeNameString, funcName, "moduleStatus size too short");
        return false;
    }

    if(status)
    {
        moduleStatus[iByte] |= 0x01<<iBit; 
    }
    else
    {
        moduleStatus[iByte] &= ~(0x01<<iBit); 
    }
    SetDescription(index, status);
    return true;
}

bool AlgorithmStatus::GetBitStatus(const uint32_t& index, bool& status)
{
    std::string funcName = "AlgorithmStatus::GetBitStatus";
    int iByte = index/8 + 1;
    int iBit  = index%8;
    SharedLock lock(statusMutex);
    if(moduleStatus.size()-1 < iByte)
    {
        Log::Error(nodeNameString, funcName, "moduleStatus size too short");
        return false;
    }
    
    status = moduleStatus[iByte] & (0x01<<iBit);
    return true;
}

bool AlgorithmStatus::GetAllDescriptions(AlgorithmStatus::Descriptions& desc)
{
    SharedLock lock(descrMutex);
    desc = descriptions;
    return true;
}

bool AlgorithmStatus::SetAllStatus(const AlgorithmStatus::ModuleStatus& status)
{
    moduleStatus.clear();
    moduleStatus.assign(status.begin(), status.end());
    return true;
}

bool AlgorithmStatus::GetAllStatus(AlgorithmStatus::ModuleStatus& status)
{
    SharedLock lock(statusMutex);
    status = moduleStatus;
    return true;
}

bool AlgorithmStatus::SetDescription(const uint32_t& index, const bool& value)
{
    std::string status_descr;
    if(!value)
    {
        SetDescription(index, std::string());
        return true;
    } 
    else
    {
        if(!status_config_->GetStatusDescription(index, status_descr))
        {
            return false;
        }
        SetDescription(index, status_descr);
    }
    return true;
}

bool AlgorithmStatus::SetDescription(const uint32_t& index, const std::string& desc)
{
    std::string funcName = "AlgorithmStatus::SetDescription";
    UniqueLock lock(descrMutex);
    if(descriptions.size()-1 < index)
    {
        Log::Error(nodeNameString, funcName, "description size too short");
        return false;
    }
    descriptions[index] = desc;
    return true;
}

bool AlgorithmStatus::SetFatalStatusRange(const uint32_t& start, const uint32_t& end)
{
    std::string funcName = "AlgorithmStatus::SetFatalStatusRange";
    if(end<start)
    {
        Log::Error(nodeNameString, funcName, "set range failed, end little than start");
        return false;
    }
    fatalStatusStartByteIdx = start;
    fatalStatusEndByteIdx = end;
    return true;
}

bool AlgorithmStatus::SetErrorStatusRange(const uint32_t& start, const uint32_t& end)
{
    std::string funcName = "AlgorithmStatus::SetErrorStatusRange";
    if(end<start)
    {
        Log::Error(nodeNameString, funcName, "set range failed, end little than start");
        return false;
    }
    errorStatusStartByteIdx = start;
    errorStatusEndByteIdx = end;
    return true;
}

bool AlgorithmStatus::SetWarnStatusRange(const uint32_t& start, const uint32_t& end)
{
    std::string funcName = "AlgorithmStatus::SetWarnStatusRange";
    if(end<start)
    {
        Log::Error(nodeNameString, funcName, "set range failed, end little than start");
        return false;
    }
    warnStatusStartByteIdx = start;
    warnStatusEndByteIdx = end;
    return true;
}

bool AlgorithmStatus::SetInfoStatusRange(const uint32_t& start, const uint32_t& end)
{
    std::string funcName = "AlgorithmStatus::SetInfoStatusRange";
    if(end<start)
    {
        Log::Error(nodeNameString, funcName, "set range failed, end little than start");
        return false;
    }
    infoStatusStartByteIdx = start;
    infoStatusEndByteIdx = end;
    return true;

}

bool AlgorithmStatus::ReadStatusMap(const std::string& filePath)
{
    if(!status_config_->ReadConfigFile(filePath))
    {
        return false;
    }
    status_config_->GetFatalRange(fatalStatusStartByteIdx, fatalStatusEndByteIdx);
    status_config_->GetErrorRange(errorStatusStartByteIdx, errorStatusEndByteIdx);
    status_config_->GetWarnRange(warnStatusStartByteIdx, warnStatusEndByteIdx);
    status_config_->GetInfoRange(infoStatusStartByteIdx, infoStatusEndByteIdx);
    // if(!status_config_->GetFatalRange(fatalStatusStartByteIdx, fatalStatusEndByteIdx))
    // {
    //     return false;
    // }
    // if(!status_config_->GetErrorRange(errorStatusStartByteIdx, errorStatusEndByteIdx))
    // {
    //     return false;
    // }
    // if(!status_config_->GetWarnRange(warnStatusStartByteIdx, warnStatusEndByteIdx))
    // {
    //     return false;
    // }
    // if(!status_config_->GetInfoRange(infoStatusStartByteIdx, infoStatusEndByteIdx))
    // {
    //     return false;
    // }
    uint32_t bytes_need = 0;
    if(!status_config_->GetStatusBytesNeed(bytes_need))
    {
        return false;
    }
    return Init(bytes_need, (bytes_need-1)*8);
}

bool AlgorithmStatus::GetModuleName(std::string& module_name) 
{
    return status_config_->GetModuleName(module_name);
}

bool AlgorithmStatus::GetPubRate(uint32_t& pub_rate)
{
    return status_config_->GetPubRate(pub_rate);
}
}