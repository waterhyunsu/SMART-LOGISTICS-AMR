// Airport SIM processes share the launcher's private directory. The BT owns one
// locked file per acknowledged goal. Process death releases the ownership lock.
#pragma once
#include <sys/file.h>
#include <fcntl.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <string>
#include <utility>

namespace airport_backup {
using UUID = std::array<uint8_t, 16>;
constexpr auto heartbeat_limit = std::chrono::milliseconds(650);

inline int64_t monotonic_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

inline std::string filename(const UUID& id) {
  static constexpr char hex[] = "0123456789abcdef";
  std::string name;
  for (uint8_t byte : id) {
    name += hex[byte >> 4];
    name += hex[byte & 15];
  }
  return name;
}

struct File {
  explicit File(int value = -1) : fd(value) {}
  ~File() { if (fd >= 0) close(fd); }
  File(const File&) = delete;
  File& operator=(const File&) = delete;
  int fd;
};

// Serialize the last check + native velocity publication against revocation.
// A fresh directory descriptor gives each participant its own flock ownership.
class CycleLock {
public:
  explicit CycleLock(bool nonblocking = false) : directory_(open_directory()) {
    if (directory_.fd >= 0) {
      int result;
      const int operation = nonblocking ? LOCK_EX | LOCK_NB : LOCK_EX;
      do { result = flock(directory_.fd, operation); } while (result < 0 && errno == EINTR);
      locked_ = result == 0;
      busy_ = result < 0 && errno == EWOULDBLOCK;
    }
  }
  bool busy() const { return busy_; }
  int directory() const { return locked_ ? directory_.fd : -1; }
private:
  static int open_directory() {
    const char* path = std::getenv("MOVEIT_AIRPORT_BACKUP_PERMITS");
    return path ? open(path, O_RDONLY | O_CLOEXEC | O_DIRECTORY | O_NOFOLLOW) : -1;
  }
  File directory_;
  bool locked_ = false;
  bool busy_ = false;
};

class Permit {
public:
  ~Permit() { revoke(); }

  bool renew(const UUID& id) {
    const auto key = filename(id);
    if (owner_.fd < 0) {
      CycleLock lock;
      if (lock.directory() < 0) return false;
      owner_.fd = openat(lock.directory(), key.c_str(),
        O_CREAT | O_EXCL | O_RDWR | O_NOFOLLOW | O_CLOEXEC, 0600);
      if (owner_.fd < 0) return false;
      key_ = key;
      last_stamp_ = 0;
      if (flock(owner_.fd, LOCK_EX | LOCK_NB) < 0) return false;
    }
    if (key_ != key) return false;
    const int64_t stamp = monotonic_ns();
    // The server may miss the expiry between two cycles. Never revive a lapsed grant.
    if (last_stamp_ && std::chrono::nanoseconds(stamp - last_stamp_) > heartbeat_limit) return false;
    if (pwrite(owner_.fd, &stamp, sizeof(stamp), 0) != sizeof(stamp)) return false;
    last_stamp_ = stamp;
    return true;
  }

  void revoke() {
    if (owner_.fd < 0) return;
    // Withdraw ownership immediately. Then wait for any already admitted native
    // publication to finish before allowing the parent to leave halt().
    close(std::exchange(owner_.fd, -1));
    CycleLock lock;
    if (lock.directory() >= 0) unlinkat(lock.directory(), key_.c_str(), 0);
  }

private:
  File owner_;
  std::string key_;
  int64_t last_stamp_ = 0;
};

inline bool authorized(const CycleLock& lock, const UUID& id) {
  if (lock.directory() < 0) return false;
  File probe(openat(lock.directory(), filename(id).c_str(), O_RDONLY | O_NOFOLLOW | O_CLOEXEC));
  if (probe.fd < 0) return false;
  // A file left behind by a dead BT is not a permit.
  if (flock(probe.fd, LOCK_SH | LOCK_NB) == 0 || errno != EWOULDBLOCK) return false;
  int64_t stamp = 0;
  if (pread(probe.fd, &stamp, sizeof(stamp), 0) != sizeof(stamp)) return false;
  const std::chrono::nanoseconds age(monotonic_ns() - stamp);
  return age >= std::chrono::nanoseconds::zero() && age <= heartbeat_limit;
}
}  // namespace airport_backup
