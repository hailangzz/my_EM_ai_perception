/*
 * @Author: mikaa
 * @Date: 2022-09-14 07:36:36
 * @LastEditors: mikaa
 * @LastEditTime: 2022-09-19 09:50:25
 */
#include "utils/perf_test.h"

using namespace loc_utils;

Timer::Timer() {}

PerfTestWrapper::PerfTestWrapper(const std::string &msg) : msg_(msg) { timer_.Start(); }

PerfTestWrapper::~PerfTestWrapper() { timer_.End(msg_); }
