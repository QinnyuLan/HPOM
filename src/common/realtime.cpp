#include "hpom/realtime.hpp"

#include <chrono>
#include <thread>

#if defined(__APPLE__)
#include <pthread.h>
#include <sys/resource.h>
#elif defined(__linux__)
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <sys/resource.h>
#endif

#include <cerrno>
#include <cstring>
#include <sstream>

namespace hpom {

uint64_t monotonic_time_ns() {
  const auto now = std::chrono::steady_clock::now().time_since_epoch();
  return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(now).count());
}

void sleep_until_ns(uint64_t deadline_ns) {
  const auto deadline = std::chrono::steady_clock::time_point(std::chrono::nanoseconds(deadline_ns));
  std::this_thread::sleep_until(deadline);
}

void sleep_for_ns(uint64_t duration_ns) {
  std::this_thread::sleep_for(std::chrono::nanoseconds(duration_ns));
}

bool configure_process_realtime(std::string* message) {
  bool ok = true;
  std::ostringstream out;

#if defined(__linux__)
  if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
    ok = false;
    out << "mlockall failed: " << std::strerror(errno) << "; ";
  }
#endif

  errno = 0;
  if (setpriority(PRIO_PROCESS, 0, -20) != 0) {
    ok = false;
    out << "setpriority(-20) failed: " << std::strerror(errno) << "; ";
  }

  if (message != nullptr) {
    *message = out.str();
  }
  return ok;
}

bool configure_current_thread_realtime(const char* name, int priority, std::string* message) {
  set_current_thread_name(name);
  bool ok = true;
  std::ostringstream out;

#if defined(__APPLE__)
  (void)priority;
  const int qos_rc = pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
  if (qos_rc != 0) {
    ok = false;
    out << "pthread_set_qos_class_self_np failed: " << std::strerror(qos_rc) << "; ";
  }
#elif defined(__linux__)
  sched_param param{};
  param.sched_priority = priority;
  const int sched_rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);
  if (sched_rc != 0) {
    ok = false;
    out << "pthread_setschedparam(SCHED_FIFO," << priority << ") failed: " << std::strerror(sched_rc) << "; ";
  }
#else
  (void)priority;
#endif

  if (message != nullptr) {
    *message = out.str();
  }
  return ok;
}

void set_current_thread_name(const char* name) {
  if (name == nullptr) {
    return;
  }
#if defined(__APPLE__)
  pthread_setname_np(name);
#elif defined(__linux__)
  pthread_setname_np(pthread_self(), name);
#endif
}

}  // namespace hpom
