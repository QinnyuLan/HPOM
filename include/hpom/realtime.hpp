#pragma once

#include <cstdint>
#include <string>

namespace hpom {

uint64_t monotonic_time_ns();
void sleep_until_ns(uint64_t deadline_ns);
void sleep_for_ns(uint64_t duration_ns);

bool configure_process_realtime(std::string* message = nullptr);
bool configure_current_thread_realtime(const char* name, int priority, std::string* message = nullptr);
void set_current_thread_name(const char* name);

}  // namespace hpom
