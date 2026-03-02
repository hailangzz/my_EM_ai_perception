// thread.h
// author: chenrb
// create: 2022-12-1
#ifndef COMMON_THREAD_H_
#define COMMON_THREAD_H_
#include <boost/thread/shared_mutex.hpp>
#include <boost/thread/locks.hpp>
namespace yjh_common_module {
using SharedMutex = boost::shared_mutex;
using UniqueLock = boost::unique_lock<SharedMutex>;
using SharedLock = boost::shared_lock<SharedMutex>;

};
#endif // COMMON_THREAD_H_