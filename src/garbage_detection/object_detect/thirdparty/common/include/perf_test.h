/************************************************
Copyright(C), 2020, PerceptIn
Created by mikaa-mi on 20-4-3.
**************************************************/

#ifndef DRAGONFLY_PERCEPTION_PERF_TEST_H
#define DRAGONFLY_PERCEPTION_PERF_TEST_H

namespace piauto {
namespace perception {

using TimePoint = std::chrono::time_point<std::chrono::high_resolution_clock>;

class Timer {
public:
  Timer() = default;

  // no-thread safe.
  void Start() { start_time_ = std::chrono::high_resolution_clock::now(); };

  double End(const std::string &msg) {
    end_time_ = std::chrono::high_resolution_clock::now();
    auto dur_time = std::chrono::duration<double>(end_time_ - start_time_).count();
    std::cout << std::fixed << std::setprecision(6) << msg << " elapsed_time: " << dur_time << " s";
    start_time_ = end_time_;
    // return elapsed_time;
    return dur_time;
  };

private:
  TimePoint start_time_;
  TimePoint end_time_;

  // DISALLOW_COPY_AND_ASSIGN(Timer);
};

class PerfTestWrapper {
public:
  explicit PerfTestWrapper(const std::string &msg) : msg_(msg) {
    timer_.Start();
  }

  ~PerfTestWrapper() { timer_.End(msg_); }

private:
  Timer timer_;
  std::string msg_;
};
#ifndef NDEBUG
#define PERF_TEST_FUNCTION(function_name)                                      \
  piauto::perception:: PerfTestWrapper _timer_wrapper_(function_name)

#define PERF_TEST_START()                                                      \
  piauto::perception::Timer _timer_;                                                 \
  _timer_.Start()

#define PERF_TEST_MARK(msg) _timer_.End(msg)
#else
#define PERF_TEST_FUNCTION(function_name)
#define PERF_TEST_START()
#define PERF_TEST_MARK(msg)
#endif
} // namespace common
} // namespace piauto

#endif // DRAGONFLY_PERCEPTION_PERF_TEST_H
