#include "common/time.h"
#include <chrono>
namespace yjh_common_module {
std::string Time::DataTime() {
  auto to_string = [](const std::chrono::system_clock::time_point& t)->std::string {
	auto as_time_t = std::chrono::system_clock::to_time_t(t);
	struct tm tm;
	localtime_r(&as_time_t, &tm);
	std::chrono::milliseconds ms = std::chrono::duration_cast<std::chrono::milliseconds>(t.time_since_epoch());
	char buf[128];
	snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d %03ld ",
      tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec, ms.count() % 1000);
	return buf;
  };
  std::chrono::system_clock::time_point t = std::chrono::system_clock::now();
  return to_string(t);
}

uint64_t Time::NanoSec() {
  return std::chrono::nanoseconds::period::num;
}

uint64_t Time::MicroSec() {
  return std::chrono::microseconds::period::num;
}

uint64_t Time::MillSec() {
  return std::chrono::milliseconds::period::num;
}
}