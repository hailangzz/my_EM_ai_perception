#include "common/string.h"
namespace yjh_common_module {
void String::Split(const std::string& str, const std::string& split_str, StringList& string_list) {
  std::string::size_type pos1, pos2;
  pos2 = str.find(split_str);
  pos1 = 0;
  std::string sub_str;
  while(std::string::npos != pos2)
  {
    sub_str = str.substr(pos1, pos2-pos1);
    if (!sub_str.empty()) string_list.push_back(sub_str);
    pos1 = pos2 + split_str.size();
    pos2 = str.find(split_str, pos1);
  }
  if (pos1 != str.length()) {
    sub_str = str.substr(pos1);
    if (!sub_str.empty()) string_list.push_back(sub_str);    
  }
}
}