// time.h
// author: chenrb
// create: 2022-11-14

#ifndef COMMON_TIME_H
#define COMMON_TIME_H
#include "common.h"
#include <chrono>
namespace yjh_common_module {
class Time {
public:
  static std::string DataTime();
  static uint64_t NanoSec();
  static uint64_t MillSec();
  static uint64_t MicroSec();
};
} // namespace yjh_common_module
#endif // COMMON_TIME_H
