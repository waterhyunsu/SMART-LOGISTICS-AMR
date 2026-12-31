#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <limits>

namespace moveit_guard::continuous {

// base_scan coordinates. Radius includes wiring in the scan plane.
struct Post {
  double x_m{}, y_m{}, radius_m{}, tolerance_m{};
};

// The rectangle must be measured wholly inside the body, not a bounding box
// around it. No dimensions or authorization are inferred from recurring hits.
struct SelfGeometry {
  bool enabled = false;
  std::array<Post, 4> posts{};
  double min_x_m{}, max_x_m{}, min_y_m{}, max_y_m{};
  // Keep the original profile's isolated, in-range surface rule by default.
  bool classroom_bands = false;

  bool valid() const {
    if (!enabled || !std::isfinite(min_x_m) || !std::isfinite(max_x_m) ||
        !std::isfinite(min_y_m) || !std::isfinite(max_y_m) ||
        !(min_x_m < 0 && max_x_m > 0 && min_y_m < 0 && max_y_m > 0)) return false;

    for (std::size_t i = 0; i < posts.size(); ++i) {
      const auto & p = posts[i];
      const double d = std::hypot(p.x_m, p.y_m);
      if (!(std::isfinite(d) && d > p.radius_m && p.radius_m > p.tolerance_m &&
            p.tolerance_m > 0 && p.tolerance_m <= .005 &&
            min_x_m < p.x_m - p.radius_m && p.x_m + p.radius_m < max_x_m &&
            min_y_m < p.y_m - p.radius_m && p.y_m + p.radius_m < max_y_m))
        return false;
      for (std::size_t j = 0; j < i; ++j) {
        const auto & q = posts[j];
        if (std::hypot(p.x_m - q.x_m, p.y_m - q.y_m) <= p.radius_m + q.radius_m)
          return false;
      }
    }
    return true;
  }

  // Caller checks the sensor's valid range first. Even a match supplies no
  // evidence of free space behind the post. Never discard a closer return.
  bool is_self(double angle_rad, double range_m) const {
    if (!(range_m > 0 && std::isfinite(range_m))) return false;
    const auto ray = intersect(angle_rad);
    return ray.count == 1 && ray.half_chord > ray.tolerance &&
           range_m >= ray.entry && range_m <= ray.entry + ray.tolerance;
  }

  // Includes tangencies and ambiguous crossings regardless of the reading.
  // A false result alone does not establish coverage.
  bool occluded(double angle_rad) const {
    return intersect(angle_rad).count != 0;
  }

 private:
  struct Intersection {
    unsigned count{};
    double entry{}, half_chord{}, tolerance{};
  };

  Intersection intersect(double angle_rad) const {
    Intersection result{};
    if (!valid() || !std::isfinite(angle_rad)) return result;
    const double x = std::cos(angle_rad), y = std::sin(angle_rad);
    for (const auto & p : posts) {
      const double along = x*p.x_m + y*p.y_m;
      const double across = std::abs(x*p.y_m - y*p.x_m);
      const double slack = 8*std::numeric_limits<double>::epsilon() *
                           std::hypot(p.x_m, p.y_m);
      if (along <= 0 || across > p.radius_m + slack) continue;
      ++result.count;
      if (across >= p.radius_m - slack) continue;
      const double half = std::sqrt((p.radius_m - across)*(p.radius_m + across));
      if (std::isfinite(half) && along > half) {
        result.half_chord = half;
        result.entry = along - half;
        result.tolerance = p.tolerance_m;
      }
    }
    return result;
  }
};

}  // namespace moveit_guard::continuous
