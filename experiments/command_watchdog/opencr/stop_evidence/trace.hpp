// Only force-included in temporary BENCH translation units.
#pragma once
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <mutex>

namespace c80 {
inline long long now() {
  using namespace std::chrono;
  return duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
}

// A separate regular file per PTY process. Flush before a possible SIGKILL.
// Never read an unsuccessful transaction's output buffer.
inline void record(const char * op, long long start, int addr = 0, int len = 0,
                   int rc = 0, int error = 0, const uint8_t * data = nullptr) {
  const auto end = now();
  static std::mutex lock;
  const std::lock_guard<std::mutex> guard(lock);
  static const char * path = std::getenv("C80_PRIVATE_TRACE");
  static auto * file = path ? std::fopen(path, "wx") : nullptr;
  if (!file) std::abort();
  char hex[49] = "-";
  if (data && addr == 10 && len == 172 && rc == 0 && error == 0) {
    for (int i = 0; i < 24; ++i)
      std::snprintf(hex + i*2, 3, "%02x", unsigned(data[150 - addr + i]));
  }
  if (std::fprintf(file, "%s %lld %lld %d %d %d %d %s\n",
                   op, start, end, addr, len, rc, error, hex) < 0 ||
      std::fflush(file)) std::abort();
}
}  // namespace c80
