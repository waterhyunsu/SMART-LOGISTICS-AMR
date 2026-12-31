// Offline only. Feed trusted Jazzy LaserScan CDRs, each preceded by a
// little-endian uint32 length. Neither DDS discovery nor motion is enabled.
#include "self_scan.hpp"
#include <fstream>
#include <iostream>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>

int main(int argc, char ** argv) try {
  using namespace moveit_guard::continuous;
  SelfGeometry profile;
  if (argc==3 && std::string(argv[1])=="--split") {
    std::ifstream input(argv[2]);
    profile=read_geometry(input);
  } else if (argc!=1) return 2;
  using Laser = sensor_msgs::msg::LaserScan;
  rclcpp::Serialization<Laser> decode;
  int64_t last = 0, max_gap = 0;
  size_t candidates = 0, post_only = 0;
  size_t frames = 0, close = 0, points = 0, run = 0, longest = 0;
  while (std::cin.peek() != EOF) {
    unsigned char h[4];
    if (!std::cin.read(reinterpret_cast<char *>(h), sizeof h)) return 2;
    const auto n = h[0] | (h[1]<<8) | (h[2]<<16) | (uint32_t{h[3]}<<24);
    if (!n || n > 1024*1024) return 2;
    rclcpp::SerializedMessage packet(n);
    auto & data = packet.get_rcl_serialized_message();
    if (!std::cin.read(reinterpret_cast<char *>(data.buffer), n)) return 2;
    data.buffer_length = n;
    Laser msg;
    decode.deserialize_message(&packet, &msg);
    const auto s = moveit_guard::continuous::ros_input::scan(msg, false);
    if (s.stamp <= last) return 2;
    if (last) max_gap = std::max(max_gap, s.stamp-last);
    last = s.stamp;
    ++frames;
    if (profile.enabled) {
      const auto views=split_scan(msg, profile, true);
      auto indices = [&](const Laser & out) {
        const char * sep="";
        for (size_t i=0; i<out.ranges.size(); ++i) {
          if (std::isnan(msg.ranges[i]) || !std::isnan(out.ranges[i])) continue;
          std::cout << sep << i;
          sep=",";
        }
      };
      std::cout << R"({"motion_authorized":false,"stamp_ns":)" << last << R"(,"self":[)";
      indices(views.obstacles);
      std::cout << R"(],"masked":[)";
      indices(views.visibility);
      std::cout << "]}\n";
      continue;
    }
    points += s.raw_near_hits;
    candidates += s.post_candidates;
    if (s.raw_near_hits && s.post_candidates == s.raw_near_hits) ++post_only;
    if (s.raw_near_hits) {++close; run = 0;}
    else longest = std::max(longest, ++run);
  }
  if (!frames || std::cin.bad()) return 2;
  if (profile.enabled) return 0;
  std::cout << R"({"motion_authorized":false,"frames":)" << frames
            << R"(,"near_frames":)" << close << R"(,"points":)" << points
            << R"(,"post_candidates":)" << candidates << R"(,"post_only":)" << post_only
            << R"(,"longest_without_hit":)" << longest
            << R"(,"max_gap_ns":)" << max_gap << "}\n";
  return 0;  // Parsed successfully. No coverage decision.
} catch (const std::exception & e) {
  std::cerr << e.what() << '\n';
  return 2;
}
