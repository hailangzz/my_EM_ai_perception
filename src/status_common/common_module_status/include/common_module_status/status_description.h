// status_description.h
// author: chenrb
// create: 2022-11-18

#ifndef MODULE_STATUS_STATUS_DESCRIPTION_H_
#define MODULE_STATUS_STATUS_DESCRIPTION_H_
#include "common/common.h"
namespace yjh_common_module {
enum class StatusLevel {
    unknown = -1,
    info = 0,
    warn,
    error,
    fatal 
};

class StatusDescription {
 public: 
  using Ptr = std::shared_ptr<StatusDescription>;
  StatusDescription(const std::string& descr, const StatusLevel& level) {
    description_ = descr;
    level_ = level;
  }
  inline std::string GetDescription() { return description_; }
  inline StatusLevel GetLevel() { return level_; }
 private:
  StatusDescription(){}
  std::string description_;
  StatusLevel level_;
};

} // namespace yjh_common_module
#endif // MODULE_STATUS_STATUS_DESCRIPTION_H_ 