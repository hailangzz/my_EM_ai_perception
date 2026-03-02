// algorithm_status.h
// author: chenrb
// create: 2022-11-14

#ifndef ALGORITHM_STATUS_H
#define ALGORITHM_STATUS_H
#include "common/common.h"
#include "common/thread.h"
#include <vector>
#include <shared_mutex>
#include "status_config.h"

namespace yjh_common_module{
class PubStatusNode;
class AlgorithmStatus
{
public:
    enum class Status: uint8_t
    {
        Info=0,
        Warn,
        Error,
        Fatal
    };
    using Ptr = std::shared_ptr<AlgorithmStatus>;
    using ModuleStatus = std::vector<uint8_t>;
    using Descriptions = std::vector<std::string>;
    friend PubStatusNode;
    AlgorithmStatus();
    //初始化状态数组moduleStatus的长度和descriptions长度
    //sizeStatus moduleStatus长度，由于moduleStatus是按位存储的，需要根据状态数量提前计算所需的字节数
    //sizeDescr descriptions的长度，sizeDescr不应小于状态的总数量
    virtual bool Init(const uint32_t& sizeStatus, const uint32_t& sizeDescr);
    //设置算法模块的全局状态，即第1个字节的前两个bit
    virtual bool SetGlobalStatus(const Status& status);
    //获取全局状态，，即第1个字节的前两个bit
    virtual bool GetGlobalStatus(Status& status);
    //按bit设置状态，index=0时，操作第二个字节的第一个bit，index=8时，操作第三个字节的第一个bit，依次类推
    virtual bool SetBitStatus(const uint32_t& index, const bool& status);
    //设置状态描述信息
    virtual bool SetDescription(const uint32_t& index, const std::string& desc);
    //设置状态描述
    virtual bool SetDescription(const uint32_t& index, const bool& value);

    //获取bit状态，index=0时，获取第二个字节的第一个bit，index=8时，获取第三个字节的第一个bit，依次类推
    virtual bool GetBitStatus(const uint32_t& index, bool& status);
    //设置全部状态，将status赋值给moduleStatus
    virtual bool SetAllStatus(const ModuleStatus& status);
    //获取所有状态变量，返回moduleStatus
    virtual bool GetAllStatus(ModuleStatus& status);
    //获取所有描述字符串
    virtual bool GetAllDescriptions(Descriptions& desc);
    //重置全部状态变量和描述字符串
    virtual bool ResetAll();
    //设置Fatal状态存储字节范围
    virtual bool SetFatalStatusRange(const uint32_t& start, const uint32_t& end);
    //设置Error状态存储字节范围
    virtual bool SetErrorStatusRange(const uint32_t& start, const uint32_t& end);
    //设置Warn状态存储字节范围
    virtual bool SetWarnStatusRange(const uint32_t& start, const uint32_t& end);
    //设置Info状态存储字节范围
    virtual bool SetInfoStatusRange(const uint32_t& start, const uint32_t& end);
    virtual bool ReadStatusMap(const std::string& filePath);
    virtual bool GetModuleName(std::string& module_name);
    virtual bool GetPubRate(uint32_t& pub_rate);
protected:
    //moduleStatus 用于存储状态变量的数组
    //moduleStatus[0] 存储全局状态
    //从moduleStatus[1] 开始存储各个状态，从前向后依次分为Fatal、Error、Warn、Info四个区段
    ModuleStatus moduleStatus;
    Descriptions descriptions;
    //状态数组读写锁
    SharedMutex statusMutex;
    //状态描述数组读写锁
    SharedMutex descrMutex;
    //Fatal、Error、Warn、Info四个状态区段的开始与结范围索引
    uint32_t fatalStatusStartByteIdx = 0;
    uint32_t fatalStatusEndByteIdx = 0;
    uint32_t errorStatusStartByteIdx = 0;
    uint32_t errorStatusEndByteIdx = 0;
    uint32_t warnStatusStartByteIdx = 0;
    uint32_t warnStatusEndByteIdx = 0;
    uint32_t infoStatusStartByteIdx = 0;
    uint32_t infoStatusEndByteIdx = 0;
    //状态配置
    StatusConfig::Ptr status_config_ = std::make_shared<StatusConfig>();
private:

};

} // namespace yjh_common_module
#endif // ALGORITHM_STATUS_H 