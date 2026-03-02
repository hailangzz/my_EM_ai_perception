#include "common_module_status/module_status.h"
#include "common/log.h"
#include "common_module_status/node_info.h"
namespace yjh_common_module
{
  ModuleStatus::Ptr ModuleStatus::pThis = nullptr;
  ModuleStatus::ModuleStatus()
  {
  }

  ModuleStatus::Ptr ModuleStatus::GetInstance()
  {
    static std::mutex lock;
    std::lock_guard<std::mutex> lock_guard(lock);
    if (pThis == nullptr)
    {
      pThis = std::shared_ptr<ModuleStatus>(new ModuleStatus);
    }
    return pThis;
  }

  bool ModuleStatus::Initialize(const std::string &file_name)
  {
    ModuleStatus::GetInstance()->Init();
    return ReadModuleStatusConfigFile(file_name);
  }

  bool ModuleStatus::Init()
  {
    algorithm_status_ = std::make_shared<AlgorithmStatus>();
    pub_status_node_ = std::make_shared<PubStatusNode>();
    return true;
  }

  bool ModuleStatus::Init(const uint32_t &byte_count, const std::string &module_name, const uint32_t &pub_hz)
  {
    algorithm_status_ = std::make_shared<AlgorithmStatus>();
    pub_status_node_ = std::make_shared<PubStatusNode>();
    if (!algorithm_status_->Init(byte_count, 8 * (byte_count - 1)))
      return false;
    if (!pub_status_node_->Init(algorithm_status_, module_name))
      return false;
    pub_status_node_->SetPublishRate(pub_hz);
    return pub_status_node_->StartPublish();
  }

  bool ModuleStatus::SetBitStatus(const uint32_t &idx, const bool &state)
  {
    if (algorithm_status_ == nullptr)
    {
      Log::Error(nodeNameString, "ModuleStatus::SetBitStatus", "algorithm_status_ is nullptr");
      return false;
    }
    return algorithm_status_->SetBitStatus(idx, state);
  }

  bool ModuleStatus::Initialize(const uint32_t &byte_count, const std::string &module_name, const uint32_t &pub_hz)
  {
    return ModuleStatus::GetInstance()->Init(byte_count, module_name, pub_hz);
  }

  bool ModuleStatus::SetFatalRange(const uint32_t &start, const uint32_t &end)
  {
    if (GetInstance()->algorithm_status_ == nullptr)
    {
      return false;
    }
    return GetInstance()->algorithm_status_->SetFatalStatusRange(start, end);
  }

  bool ModuleStatus::SetErrorRange(const uint32_t &start, const uint32_t &end)
  {
    if (GetInstance()->algorithm_status_ == nullptr)
    {
      return false;
    }
    return GetInstance()->algorithm_status_->SetErrorStatusRange(start, end);
  }

  bool ModuleStatus::SetWarnRange(const uint32_t &start, const uint32_t &end)
  {
    if (GetInstance()->algorithm_status_ == nullptr)
    {
      return false;
    }
    return GetInstance()->algorithm_status_->SetWarnStatusRange(start, end);
  }

  bool ModuleStatus::SetInfoRange(const uint32_t &start, const uint32_t &end)
  {
    if (GetInstance()->algorithm_status_ == nullptr)
    {
      return false;
    }
    return GetInstance()->algorithm_status_->SetInfoStatusRange(start, end);
  }

  bool ModuleStatus::Register(const AlgorithmStatus::Ptr &algor_module, const PubStatusNode::Ptr &pub_node)
  {
    if (algor_module != nullptr)
    {
      GetInstance()->algorithm_status_.reset();
      GetInstance()->algorithm_status_ = algor_module;
    }
    if (pub_node != nullptr)
    {
      GetInstance()->pub_status_node_.reset();
      GetInstance()->pub_status_node_ = pub_node;
    }
    return true;
  }

  bool ModuleStatus::ReadModuleStatusConfigFile(const std::string &file_name)
  {
    std::string func_name = "ModuleStatus::ReadModuleStatusConfigFile";
    if (GetInstance()->algorithm_status_ == nullptr)
    {
      Log::Error(nodeNameString, func_name, "algorithm_status_ is null");
      return false;
    }
    if (!GetInstance()->algorithm_status_->ReadStatusMap(file_name))
    {
      Log::Error(nodeNameString, func_name, "read status config file failed");
      return false;
    }
    std::string module_name;
    if (!GetInstance()->algorithm_status_->GetModuleName(module_name))
    {
      return false;
    }
    uint32_t pub_rate = 0;
    if (!GetInstance()->algorithm_status_->GetPubRate(pub_rate))
    {
      return false;
    }
    GetInstance()->pub_status_node_->Init(GetInstance()->algorithm_status_, module_name);
    GetInstance()->pub_status_node_->SetPublishRate(pub_rate);
    GetInstance()->pub_status_node_->StartPublish();
    return true;
  }
}
