// Read-only companion for LocalWatchdog. No LegWorker, write or bind path.
#include "local_link.hpp"
#include "turtlebot3_node/dynamixel_sdk_wrapper.hpp"
#include <unistd.h>

using namespace moveit_guard::continuous;

int main() {
#ifdef MOVEIT_SDK_PTY
  const char * path = ttyname(STDIN_FILENO);
  if (!path || std::string(path).rfind("/dev/pts/", 0) != 0) return 2;
  const std::string mode = "BENCH";
#elif defined(MOVEIT_STATIONARY_READ_ONLY)
  const char * path = "/dev/ttyACM0";
  const std::string mode = "REAL";
#else
#error Select an explicit stationary test target
#endif
  robotis::turtlebot3::DynamixelSDKWrapper sdk({path, 200, 1000000, 2.0f});
  sdk.init_read_memory(10, 164);
  int64_t last = 0;
  uint32_t board = 0;
  for (int i = 1; i <= 120; ++i) {
    pollfd p{1, POLLIN, 0};
    if (poll(&p, 1, i == 1 ? 2000 : 180) != 1 || p.revents != POLLIN) return 3;
    char packet[64];
    auto n = recv(1, packet, sizeof(packet), MSG_TRUNC|MSG_DONTWAIT);
    if (n <= 0 || n > ssize_t(sizeof(packet)) ||
        std::string(packet, n) != "inspect " + mode + " " + std::to_string(i)) return 4;
    const auto start = local_time().mono;
    sdk.read_data_set();
    if (sdk.guard_fault) return 5;
    auto byte = [&](int a) {return sdk.get_data_from_device<uint8_t>(a, 1);};
    auto word = [&](int a) {return sdk.get_data_from_device<uint32_t>(a, 4);};
    const auto ms = word(10);
    if (moveit_guard::classify_feedback(board, ms, last, start).reason || byte(18) || byte(26) ||
        byte(27) || byte(59) || byte(149) != 1 || word(128) || word(132) ||
        word(42) < 1120 || word(42) > 1300) return 6;
    for (int a = 150; a < 174; ++a) if (byte(a)) return 7;
    last = start;
    board = ms;
    std::ostringstream out;
    out << "idle " << mode << ' ' << i << ' ' << start << ' ' << ms << ' ' << word(42);
    const auto data = out.str();
    if (send(1, data.data(), data.size(), MSG_NOSIGNAL|MSG_DONTWAIT) != ssize_t(data.size()))
      return 8;
  }
}
