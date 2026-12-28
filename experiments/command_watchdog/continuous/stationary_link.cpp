// Read-only companion for LocalWatchdog. No LegWorker, write or bind path.
#include "local_link.hpp"
#include "ros_input.hpp"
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
  std::array<int32_t, 2> low{}, high{};
  for (int i = 1; i <= 120; ++i) {
    pollfd p{1, POLLIN, 0};
    if (poll(&p, 1, i == 1 ? 2000 : 180) != 1 || p.revents != POLLIN) return 3;
    char packet[64];
    auto n = recv(1, packet, sizeof(packet), MSG_TRUNC|MSG_DONTWAIT);
    if (n <= 0 || n > ssize_t(sizeof(packet)) ||
        std::string(packet, n) != "inspect " + mode + " " + std::to_string(i)) return 4;
    const auto t = local_time();
    const auto start = t.mono;
    sdk.read_data_set();
    if (sdk.guard_fault) return 5;
    auto byte = [&](int a) {return sdk.get_data_from_device<uint8_t>(a, 1);};
    auto word = [&](int a) {return sdk.get_data_from_device<uint32_t>(a, 4);};
    try {
      const ros_input::OpenCRFrame frame(sdk, start, t.wall);
      const auto & sample = frame.board();
      if (moveit_guard::classify_feedback(board, sample.board_ms, last, start).reason ||
          sample.velocity[0] || sample.velocity[1]) return 6;
      if (!last) low = high = sample.ticks;
      for (size_t j = 0; j < low.size(); ++j) {
        low[j] = std::min(low[j], sample.ticks[j]);
        high[j] = std::max(high[j], sample.ticks[j]);
        if (int64_t{high[j]} - low[j] > 2) return 6;
      }
      board = sample.board_ms;
    } catch (const std::invalid_argument &) {return 6;}
    for (int a = 150; a < 174; ++a) if (byte(a)) return 7;
    last = start;
    std::ostringstream out;
    out << "idle " << mode << ' ' << i << ' ' << start << ' ' << board << ' ' << word(42);
    const auto data = out.str();
    if (send(1, data.data(), data.size(), MSG_NOSIGNAL|MSG_DONTWAIT) != ssize_t(data.size()))
      return 8;
  }
}
