#include "self_scan.hpp"
#include <cassert>
#include <sstream>

using namespace moveit_guard::continuous;
int main() {
  // Synthetic post at 45 degrees, front at 0.160706 m.
  const std::string profile =
    "base_scan_mm_v1 -190 190 -190 190 "
    "120 120 9 1 120 -120 9 3 -120 120 9 1 -120 -120 9 1";
  std::istringstream src(profile);
  const auto model = read_geometry(src);
  for (const auto & text : {profile+" 1", profile.substr(0, 40), std::string(""),
                           profile+"x", profile.substr(0,profile.size()-1)+"6"}) {
    std::istringstream bad(text);
    try { read_geometry(bad); assert(false); } catch (const std::invalid_argument &) {}
  }
  sensor_msgs::msg::LaserScan raw;
  raw.header.stamp.sec=1; raw.header.frame_id="base_scan";
  raw.range_min=.16; raw.range_max=8;
  raw.angle_increment=std::acos(-1.)/180;
  raw.angle_max=359*raw.angle_increment;
  raw.ranges.assign(360,2.f);
  raw.ranges[45]=.161f;
  raw.ranges[315]=.163f;
  raw.ranges[135]=.159f;
  raw.ranges[225]=.163f;
  raw.ranges[46]=.75f;
  raw.ranges[44]=.25f;
  auto split = split_scan(raw,model);
  auto & out = split.obstacles;
  assert(std::isnan(split.visibility.ranges[46]) && std::isnan(split.visibility.ranges[44]));
  assert(split.visibility.ranges[65]==2.f);
  assert(out.header == raw.header && raw.ranges[45]==.161f);
  assert(std::isnan(out.ranges[45]) && std::isnan(out.ranges[315]));
  assert(out.ranges[135]==.159f && out.ranges[225]==.163f);
  assert(out.ranges[46]==.75f && out.ranges[44]==.25f);
  assert(ros_input::scan(out,true).raw_near_hits==3);
  raw.ranges[45]=.1604f; // closer than the calculated surface
  assert(split_scan(raw,model).obstacles.ranges[45]==.1604f);
  raw.ranges.assign(360,0.f);
  raw.ranges[45]=.161f;
  raw.ranges[46]=.75f; // only a ray through the post remains
  try {split_scan(raw,model); assert(false);} catch(const std::invalid_argument &) {}
}
