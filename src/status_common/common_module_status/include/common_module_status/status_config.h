// status_config.h
// author: chenrb
// create: 2022-11-18

#ifndef MODULE_STATUS_CONFIG_STATUS_CONFIG_H_
#define MODULE_STATUS_CONFIG_STATUS_CONFIG_H_
#include "common/common.h"
#include "status_description.h"
#include <unordered_map>
namespace yjh_common_module {
class StatusConfig;
class StatusConfigList {
 public:
  using Ptr = std::shared_ptr<StatusConfigList>;  
  using StatusMap = std::unordered_map<uint32_t, StatusDescription::Ptr>;
  friend StatusConfig;
 private:
  uint32_t fatal_byte_range_start_;
  uint32_t fatal_byte_range_end_;
  uint32_t error_byte_range_start_;
  uint32_t error_byte_range_end_;
  uint32_t warn_byte_range_start_;
  uint32_t warn_byte_range_end_;
  uint32_t info_byte_range_start_;
  uint32_t info_byte_range_end_;
  StatusMap status_map_;    
};
class StatusConfig {
 public:
  using Ptr = std::shared_ptr<StatusConfig>;
  StatusConfig();
  bool ReadConfigFile(const std::string& file_name);
  bool GetStatusBytesNeed(uint32_t& bytes);
  bool GetFatalRange(uint32_t& start, uint32_t& end);
  bool GetErrorRange(uint32_t& start, uint32_t& end);
  bool GetWarnRange(uint32_t& start, uint32_t& end);
  bool GetInfoRange(uint32_t& start, uint32_t& end);
  bool GetModuleName(std::string& module_name);
  bool GetPubRate(uint32_t& pub_rate);
  bool GetStatusDescription(const uint32_t& idx, std::string& descr);

 private:
  std::string module_name_;
  uint32_t pub_rate_;
  StatusConfigList::Ptr status_config_list_ = std::make_shared<StatusConfigList>(); 
  StatusLevel last_read_status_level_ = StatusLevel::unknown;
  bool ParseStatusDescriptionLine(const std::string& str, const uint32_t& line_count, const bool& is_last_line);
  void AddFatal(const uint32_t& idx, const std::string& descr, const bool& is_last_line);
  void AddError(const uint32_t& idx, const std::string& descr, const bool& is_last_line);
  void AddWarn(const uint32_t& idx,  const std::string& descr, const bool& is_last_line);
  void AddInfo(const uint32_t& idx,  const std::string& descr, const bool& is_last_line);
  void SetStatusRangeEndByte(const uint32_t& idx);
  void PrintAllStatus();
  bool ReadModuleName(std::ifstream& fp, uint32_t& line_count);
};

} // namespace yjh_common_module
#endif // MODULE_STATUS_CONFIG_STATUS_CONFIG_H_ 