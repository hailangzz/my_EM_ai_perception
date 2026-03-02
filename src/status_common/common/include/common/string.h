// string.h
// author: chenrb
// create: 2022-11-18

#ifndef COMMON_STRING_H_
#define COMMON_STRING_H_
#include <string>
#include <vector>
#include <memory>
namespace yjh_common_module {
using StringList = std::vector<std::string>;
class String {
 public:
  static void Split(const std::string& str, const std::string& split_str, StringList& string_list);
};
} // namespace yjh_common_module
#endif // COMMON_STRING_H_
