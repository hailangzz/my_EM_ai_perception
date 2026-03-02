#include "utils/logging.h"

using namespace loc_utils;

GLogHelper::GLogHelper(const char* program, const std::string& log_path) {
  boost::filesystem::path folder = log_path;
  boost::filesystem::create_directories(folder);
  google::InitGoogleLogging(program);
  FLAGS_log_dir = log_path.c_str();
  FLAGS_alsologtostderr = true;
  FLAGS_colorlogtostderr = true;
  google::InstallFailureSignalHandler();
  //默认捕捉 SIGSEGV 信号信息输出会输出到 stderr，可以通过下面的方法自定义输出方式：
  google::InstallFailureWriter(GLogHelper::SignalHandle);
}

GLogHelper::~GLogHelper() { google::ShutdownGoogleLogging(); }
