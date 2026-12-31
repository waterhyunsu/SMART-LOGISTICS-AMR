#pragma once
#include "ros_input.hpp"
#include "self_geometry.hpp"
#include <istream>

namespace moveit_guard::continuous {

// Private measured profile, not a list of recurrent angle bands. Quadrants
// are front-left, front-right, back-left, back-right in base_scan.
inline SelfGeometry read_geometry(std::istream & src) {
  std::string tag;
  if (!(src >> tag) || (tag != "base_scan_mm_v1" && tag != "base_scan_mm_v2"))
    throw std::invalid_argument("unsupported post profile");
  auto metres = [&src]() {
    double mm;
    if (!(src >> mm) || !std::isfinite(mm) || std::abs(mm)>300.)
      throw std::invalid_argument("invalid dimension in mm");
    return mm / 1000.;
  };
  SelfGeometry g{};
  g.enabled = true;
  g.classroom_bands = tag == "base_scan_mm_v2";
  g.min_x_m=metres(); g.max_x_m=metres();
  g.min_y_m=metres(); g.max_y_m=metres();
  for (size_t i=0; i<g.posts.size(); ++i) {
    auto & p=g.posts[i];
    p={metres(),metres(),metres(),metres()};
    if ((i<2 ? p.x_m : -p.x_m)<=p.radius_m ||
        (i%2==0 ? p.y_m : -p.y_m)<=p.radius_m)
      throw std::invalid_argument("post quadrant mismatch");
  }
  if (!g.valid() || (src >> tag) || !src.eof() || src.bad())
    throw std::invalid_argument("ambiguous post profile");
  return g;
}

using PostLaser = sensor_msgs::msg::LaserScan;
struct PostViews {
  PostLaser obstacles;  // retain all external hits, even in a nominal shadow
  PostLaser visibility; // may only narrow free-space evidence
};

// Inspection has no measured body envelope. A band match is only a
// diagnostic candidate: retain the original scan and mask its visibility.
inline bool front_post_candidate(double degrees, float range) {
  const bool left = degrees>=55. && degrees<=59. && range>=.155f;
  const bool right = degrees>=-57.5 && degrees<=-51.5 && range>=.150f;
  return (left || right) && range<=.165f;
}

inline PostViews inspection_views(const PostLaser &raw) {
  ros_input::scan(raw,false);
  PostViews out{raw,raw};
  constexpr double turn=6.283185307179586;
  const auto missing=std::numeric_limits<float>::quiet_NaN();
  for (size_t i=0; i<raw.ranges.size(); ++i) {
    const double angle=raw.angle_min+i*double(raw.angle_increment);
    const double degrees=std::remainder(angle,turn)*360./turn;
    if (front_post_candidate(degrees,raw.ranges[i])) {
      out.obstacles.ranges[i]=missing;
      out.visibility.ranges[i]=missing;
    }
  }
  ros_input::scan(out.obstacles,false);
  return out;
}

inline PostViews split_scan(const PostLaser & raw, const SelfGeometry & model,
                            bool exclude_posts=false) {
  ros_input::scan(raw,false); // validate frame, stamp and metadata, never grant coverage
  const double step=raw.angle_increment;
  constexpr double turn=6.283185307179586;
  if (!model.valid() || raw.range_min>.30f || step>turn/180.+2e-6 ||
      raw.ranges.size()*step<355./360.*turn)
    throw std::invalid_argument("invalid scan or geometry");
  PostViews out{raw,raw};
  // LDS-02 may advertise 0..100 m. Do not let either an under-range
  // return or a no-return sentinel establish free space.
  const auto measured=[&](float r) {
    return r>=.16f && r>=raw.range_min && r<8.f && r<raw.range_max;
  };
  const auto flank=[&](size_t i) {
    const auto r=raw.ranges[i];
    return measured(r) && r>.30f;
  };
  const auto n=raw.ranges.size();
  const bool wraps=std::abs(n*step-turn)<=2e-6;
  const auto isolated=[&](size_t i) {
    return (wraps || (i && i+1<n)) && flank((i+n-1)%n) && flank((i+1)%n);
  };
  // Bound the whole endpoint inside a surveyed *interior*. Allow 10 mm
  // LDS range error and a full angular bin (older drivers truncate).
  const auto interior=[&](double angle, double r) {
    const double error=.010+r*step;
    const double x=r*std::cos(angle), y=r*std::sin(angle);
    return x-error>model.min_x_m && x+error<model.max_x_m &&
           y-error>model.min_y_m && y+error<model.max_y_m;
  };
  // A band is only a candidate. The measured post envelope and the
  // surveyed interior must both contain the possible return. Keep the
  // original range for all other hits, including adjacent obstacles.
  const auto classroom_hit=[&](double angle, float r) {
    if (!model.classroom_bands || r<.150f || r>.196f) return false;
    const double deg=std::remainder(angle,turn)*360./turn;
    const int mm=static_cast<int>(std::lround(double(r)*1000.));
    const bool front=deg>=-57.5 && deg<=-51.5 && r>=.150f && r<=.165f;
    const bool rear=(deg>=119.5 && deg<121.5 && mm==164) ||
                    (deg>=121.5 && deg<=124.5 && mm>=192 && mm<=196);
    if ((!front && !rear) || !interior(angle,r)) return false;
    const auto &post=model.posts[front ? 1 : 2];
    const double dx=r*std::cos(angle)-post.x_m;
    const double dy=r*std::sin(angle)-post.y_m;
    return std::hypot(dx,dy)<=post.radius_m;
  };
  bool direct=false;
  const float missing=std::numeric_limits<float>::quiet_NaN();
  for (size_t i=0; i<raw.ranges.size(); ++i) {
    const float r=raw.ranges[i];
    const double angle=raw.angle_min+i*step;
    const bool valid=measured(r);
    if (!valid) out.visibility.ranges[i]=missing;
    if (model.occluded(angle)) {
      out.visibility.ranges[i]=missing;
      if (!exclude_posts) continue;
      const bool self = model.classroom_bands
          ? classroom_hit(angle,r)
          : valid && r>.16f && r<=.30f && isolated(i) && interior(angle,r) && model.is_self(angle,r);
      if (self)
        out.obstacles.ranges[i]=missing;
    } else if (valid) {
      direct=true;
    }
  }
  if (!direct) throw std::invalid_argument("no remaining direct measurement");
  return out;
}
}  // namespace moveit_guard::continuous
