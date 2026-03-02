#include "common_module_status/status_config.h"
#include <fstream>
#include "common/string.h"
#include "common/log.h"
#include "common_module_status/node_info.h"
namespace yjh_common_module {
StatusConfig:: StatusConfig() {

}

bool StatusConfig::GetModuleName(std::string& module_name) {
  if (module_name_.empty()) return false;
  module_name = module_name_;
  return true;
}

bool StatusConfig::GetPubRate(uint32_t& pub_rate) {
  if(pub_rate_==0)
  {
    return false;
  }
  pub_rate = pub_rate_;
  return true;
}

bool StatusConfig::ReadModuleName(std::ifstream& fp, uint32_t& line_count) {
  while (!fp.eof()) {
    line_count++;
    std::string str;
    getline(fp, str);
    StringList string_list;
    String::Split(str, " ", string_list);
    if (string_list.size()<3) {
      continue;
    }
    if (string_list[0]=="module_name") {
      module_name_ = string_list[1];
      try{
        pub_rate_ = std::stoi(string_list[2]);
      } catch(...) {
        return false;
      }
      return true;
    }
  }
  return false;
}

bool StatusConfig::ReadConfigFile(const std::string& file_name) {
  std::string func_name = "StatusConfig::ReadConfigFile";
  std::ifstream fp;
  fp.open(file_name, std::ios::in);
  if (!fp.is_open()) {
    Log::Error(nodeNameString, func_name, "file "+file_name+" not found");
    return false;
  }
  uint32_t line_count = 1;
  if (!ReadModuleName(fp, line_count)) {
    fp.close();
    return false;
  }
  while (!fp.eof()) {
    std::string str;
    getline(fp, str);
    bool is_last_line = false;
    if (fp.eof()) {
      is_last_line = true;
    }
    ParseStatusDescriptionLine(str, line_count++, is_last_line);
  }
  fp.close();
  PrintAllStatus();
  return true;
}

bool StatusConfig::ParseStatusDescriptionLine(const std::string& str, const uint32_t& line_count, const bool& is_last_line) {
  std::string func_name = "StatusConfig::ParseStatusDescriptionLine";
  if(str.empty())
  {
    Log::Warn(nodeNameString, func_name, "line: "+std::to_string(line_count)+" is empty");
    return false;
  }
  StringList string_list;
  String::Split(str, " ", string_list);
  if (string_list.size()<3) {
    Log::Warn(nodeNameString, func_name, "line: "+std::to_string(line_count)+" parameters error");
    return false;
  }
  int32_t idx = 0;
  try {
    idx = std::stoi(string_list[0]);
  } catch (std::invalid_argument e)
  {
    Log::Warn(nodeNameString, func_name, "line: "+std::to_string(line_count)+" status index is not a number");
    return false;
  } catch (std::out_of_range e)
  {
    Log::Warn(nodeNameString, func_name, "line: "+std::to_string(line_count)+" status index out of range");
    return false;
  }
  std::string status_level = string_list[1];
  std::string status_descr = string_list[2];
  if (status_level.compare("fatal")==0) {
    AddFatal(idx, status_descr, is_last_line);
    last_read_status_level_ = StatusLevel::fatal;
  } else if (status_level.compare("error")==0) {
    AddError(idx, status_descr, is_last_line);
    last_read_status_level_ = StatusLevel::error;
  } else if (status_level.compare("warn")==0) {
    AddWarn(idx, status_descr, is_last_line);
    last_read_status_level_ = StatusLevel::warn;
  } else if (status_level.compare("info")==0) {
    AddInfo(idx, status_descr, is_last_line);
    last_read_status_level_ = StatusLevel::info;    
  } else {
    Log::Warn(nodeNameString, func_name, "line: "+std::to_string(line_count)+" unknown status level string "+status_level);
    return false;
  }
  return true;
}

void StatusConfig::SetStatusRangeEndByte(const uint32_t& idx) {
  if (last_read_status_level_ == StatusLevel::fatal) {
    status_config_list_->fatal_byte_range_end_ = idx/8;
  } else if (last_read_status_level_ == StatusLevel::error) {
    status_config_list_->error_byte_range_end_ = idx/8;
  } else if (last_read_status_level_ == StatusLevel::warn) {
    status_config_list_->warn_byte_range_end_ = idx/8;
  } else if (last_read_status_level_ == StatusLevel::info) {
    status_config_list_->info_byte_range_end_ = idx/8;
  }
}

void StatusConfig::AddFatal(const uint32_t& idx, const std::string& descr, const bool& is_last_line) {
  std::string func_name = "StatusConfig::AddFatal";
  if (last_read_status_level_ != StatusLevel::fatal) {
    //首个fatal状态
    //设置上个状态类型的end位置
    StatusConfig::SetStatusRangeEndByte(idx);
    //计算当前状态类型的start位置
    status_config_list_->fatal_byte_range_start_ = idx/8 + 1;
  }
  // if (is_last_line) {
  //   status_config_list_->fatal_byte_range_end_ = idx/8+1;
  // }
  status_config_list_->fatal_byte_range_end_ = idx/8+1;
  StatusDescription::Ptr status_descr = std::make_shared<StatusDescription>(descr, StatusLevel::fatal);
  auto ret = status_config_list_->status_map_.insert(std::pair<uint32_t, StatusDescription::Ptr>(idx, status_descr));
  if (!ret.second) {
    Log::Warn(nodeNameString, func_name, "status index: "+std::to_string(idx) + "inset failed, index has exist before");
  }
}

void StatusConfig::AddError(const uint32_t& idx, const std::string& descr, const bool& is_last_line) {
  std::string func_name = "StatusConfig::AddError";
  if (last_read_status_level_ != StatusLevel::error) {
    //设置上个状态类型的end位置
    StatusConfig::SetStatusRangeEndByte(idx);
    //计算当前状态类型的start位置
    status_config_list_->error_byte_range_start_ = idx/8 + 1;
  }
  // if (is_last_line) {
  //   status_config_list_->error_byte_range_end_ = idx/8+1;
  // }
  status_config_list_->error_byte_range_end_ = idx/8+1;
  StatusDescription::Ptr status_descr = std::make_shared<StatusDescription>(descr, StatusLevel::error);
  auto ret = status_config_list_->status_map_.insert(std::pair<uint32_t, StatusDescription::Ptr>(idx, status_descr));
  if (!ret.second) {
    Log::Warn(nodeNameString, func_name, "status index: "+std::to_string(idx) + "inset failed, index has exist before");
  }
}

void StatusConfig::AddWarn(const uint32_t& idx, const std::string& descr, const bool& is_last_line) {
  std::string func_name = "StatusConfig::AddWarn";
  if (last_read_status_level_ != StatusLevel::warn) {
    //设置上个状态类型的end位置
    StatusConfig::SetStatusRangeEndByte(idx);
    //计算当前状态类型的start位置
    status_config_list_->warn_byte_range_start_ = idx/8 + 1;
  }
  // if (is_last_line) {
  //   status_config_list_->warn_byte_range_end_ = idx/8+1;
  // }
  status_config_list_->warn_byte_range_end_ = idx/8+1;
  StatusDescription::Ptr status_descr = std::make_shared<StatusDescription>(descr, StatusLevel::warn);
  auto ret = status_config_list_->status_map_.insert(std::pair<uint32_t, StatusDescription::Ptr>(idx, status_descr));
  if (!ret.second) {
    Log::Warn(nodeNameString, func_name, "status index: "+std::to_string(idx) + "inset failed, index has exist before");
  }
}
void StatusConfig::AddInfo(const uint32_t& idx, const std::string& descr, const bool& is_last_line) {
  std::string func_name = "StatusConfig::AddInfo";
  if (last_read_status_level_ != StatusLevel::info) {
    //设置上个状态类型的end位置
    StatusConfig::SetStatusRangeEndByte(idx);
    //计算当前状态类型的start位置
    status_config_list_->info_byte_range_start_ = idx/8 + 1;
  }
  // if (is_last_line) {
  //   status_config_list_->info_byte_range_end_ = idx/8+1;
  // }
  status_config_list_->info_byte_range_end_ = idx/8+1;
  StatusDescription::Ptr status_descr = std::make_shared<StatusDescription>(descr, StatusLevel::info);
  auto ret = status_config_list_->status_map_.insert(std::pair<uint32_t, StatusDescription::Ptr>(idx, status_descr));
  if (!ret.second) {
    Log::Warn(nodeNameString, func_name, "status index: "+std::to_string(idx) + "inset failed, index has exist before");
  }
}

void StatusConfig::PrintAllStatus() {    
  printf("fatal range: %u, %u\n", status_config_list_->fatal_byte_range_start_, status_config_list_->fatal_byte_range_end_);
  printf("error range: %u, %u\n", status_config_list_->error_byte_range_start_, status_config_list_->error_byte_range_end_);
  printf("warn range: %u, %u\n", status_config_list_->warn_byte_range_start_, status_config_list_->warn_byte_range_end_);
  printf("info range: %u, %u\n", status_config_list_->info_byte_range_start_, status_config_list_->info_byte_range_end_);
  printf("module_name: %s\n", module_name_.c_str());
  printf("pub_rate: %u\n", pub_rate_);
  
  for (auto status : status_config_list_->status_map_) {
    printf("%u\t%d\t%s\n", status.first, (int)status.second->GetLevel(), status.second->GetDescription().c_str());
  }
}

bool StatusConfig::GetStatusDescription(const uint32_t& idx, std::string& descr) {
  auto config = status_config_list_->status_map_.find(idx);
  if (config == status_config_list_->status_map_.end())
  {
    Log::Warn(nodeNameString, "StatusConfig::GetStatusDescription", std::to_string(idx)+": status description not found");
    return false;
  }
  descr = config->second->GetDescription();
  return true;
}

bool StatusConfig::GetStatusBytesNeed(uint32_t& bytes)
{
  bytes = std::max(status_config_list_->fatal_byte_range_end_,
    std::max(status_config_list_->error_byte_range_end_,
    std::max(status_config_list_->warn_byte_range_end_,
    status_config_list_->info_byte_range_end_
    ))) +1;
  if (bytes<=0) {
        return false;
  }
  return true;
}

bool StatusConfig::GetFatalRange(uint32_t& start, uint32_t& end) {
  if (status_config_list_->fatal_byte_range_start_==0 || status_config_list_->fatal_byte_range_end_==0) {
    return false;
  }
  start = status_config_list_->fatal_byte_range_start_;
  end = status_config_list_->fatal_byte_range_end_;
  return true;
}

bool StatusConfig::GetErrorRange(uint32_t& start, uint32_t& end) {
  if (status_config_list_->error_byte_range_start_==0 || status_config_list_->error_byte_range_end_==0) {
    return false;
  }
  start = status_config_list_->error_byte_range_start_;
  end = status_config_list_->error_byte_range_end_;
  return true;
}

bool StatusConfig::GetWarnRange(uint32_t& start, uint32_t& end) {
  if (status_config_list_->warn_byte_range_start_==0 || status_config_list_->warn_byte_range_end_==0) {
    return false;
  }
  start = status_config_list_->warn_byte_range_start_;
  end = status_config_list_->warn_byte_range_end_;
  return true;
}

bool StatusConfig::GetInfoRange(uint32_t& start, uint32_t& end) {
  if (status_config_list_->info_byte_range_start_==0 || status_config_list_->info_byte_range_end_==0) {
    return false;
  }
  start = status_config_list_->info_byte_range_start_;
  end = status_config_list_->info_byte_range_end_;
  return true;
}

}