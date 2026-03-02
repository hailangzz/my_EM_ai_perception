// module_status.h
// author: chenrb
// create: 2022-11-14
#ifndef MODULE_STATUS_MODULE_STATUS_
#define MODULE_STATUS_MODULE_STATUS_
#include "algorithm_status.h"
#include "pub_status_node.h"
namespace yjh_common_module{
class ModuleStatus
{
 public:
  using Ptr = std::shared_ptr<ModuleStatus>;
  static Ptr GetInstance();
  //用户方法注册函数，用户可以通过继承重写AlgorithmStatus、PubStatusNode类，通过此方法进行注册，如果不调用此方法，则采用默认实现
  //需要在调用Initialize之前调用此方法
  static bool Register(const AlgorithmStatus::Ptr& algor_module, const PubStatusNode::Ptr& pub_node);
  //初始化ModuleStatus类
  //byte_count 存储状态的字节数
  //module_name 用户模块名称，发布状态消息的topic为 /module_name/module_status
  //pub_hz 消息发布频率
  static bool Initialize(const uint32_t& byte_count, const std::string& module_name, const uint32_t& pub_hz);
  static bool Initialize(const std::string& file_name);
  
  //设置Fatal状态的存放位置，以Byte计算
  static bool SetFatalRange(const uint32_t& start, const uint32_t& end);
  //设置Error状态的存放位置，以Byte计算
  static bool SetErrorRange(const uint32_t& start, const uint32_t& end);
  //设置Warn状态的存放位置，以Byte计算
  static bool SetWarnRange(const uint32_t& start, const uint32_t& end);
  //设置Info状态的存放位置，以Byte计算
  static bool SetInfoRange(const uint32_t& start, const uint32_t& end);
  bool Init(const uint32_t& byte_count, const std::string& module_name, const uint32_t& pub_hz);
  bool Init();
  //设置状态
  bool SetBitStatus(const uint32_t& idx, const bool& state);
  static bool ReadModuleStatusConfigFile(const std::string& file_name);
 private:
  ModuleStatus();
  AlgorithmStatus::Ptr algorithm_status_ = nullptr;
  PubStatusNode::Ptr pub_status_node_ = nullptr;
  static Ptr pThis;
};
}
#define MODULE_STATUS_SET(x,y) yjh_common_module::ModuleStatus::GetInstance()->SetBitStatus(x, y)
#endif // MODULE_STATUS_MODULE_STATUS_