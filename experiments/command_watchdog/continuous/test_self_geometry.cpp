#include "self_geometry.hpp"

#include <cassert>
#include <limits>

using moveit_guard::continuous::SelfGeometry;

// Synthetic dimensions only. Binary fractions keep boundary checks exact.
int main() {
  const double pi = std::acos(-1.);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  constexpr double d = .125, r = 1./64, t = 1./512;
  SelfGeometry g{};
  g.posts = {{{d, 0, r}, {0, d, r}, {-d, 0, r}, {0, -d, r}}};
  g.min_x_m = g.min_y_m = -.25;
  g.max_x_m = g.max_y_m = .25;
  for (auto & post : g.posts) post.tolerance_m = t;
  auto rejected = [](const SelfGeometry & profile) {
    assert(!profile.valid());
    assert(!profile.is_self(0, d-r));
  };
  rejected(g);
  g.enabled = true;
  assert(g.valid());
  for (int i = -2; i <= 4; ++i) {
    const double a = i*pi/2;
    assert(g.occluded(a));
    assert(g.is_self(a, d-r));
    assert(g.is_self(a, d-r+t));
  }
  for (double v : {nan, inf, -inf, -1., 0., std::nextafter(d-r, 0.),
                   std::nextafter(d-r+t, inf), d, d+r, .29})
    assert(!g.is_self(0, v));
  assert(!g.is_self(nan, d-r));
  assert(!g.is_self(inf, d-r));
  assert(!g.occluded(pi/4));
  assert(!g.is_self(pi/4, d-r));

  const double tangent = std::asin(r/d);
  assert(g.occluded(tangent));
  assert(!g.is_self(tangent, d*std::cos(tangent)));
  assert(!g.occluded(tangent + .0001));
  const double grazing = std::asin(std::sqrt(r*r-t*t/4)/d);
  assert(!g.is_self(grazing, d*std::cos(grazing)-t/2));
  // Off-axis chord with perpendicular distance 0.8 r, half-length 0.6 r.
  const double a = std::asin(.8*r/d);
  assert(g.is_self(a, d*std::cos(a)-.6*r+t/2));
  assert(!g.is_self(a, d-r+t/2));

  auto other = g;
  other.posts[1] = {d+4*r, 0, r, t};
  assert(other.valid() && other.occluded(0));
  assert(!other.is_self(0, d-r));
  assert(!other.is_self(0, d+3*r));
  other.posts[1] = {d+2*r, 0, r, t};
  rejected(other);
  other.posts[1] = {0, r, r, t};
  rejected(other);
  other.posts[1] = {0, d, nan, t};
  rejected(other);
  other = g;
  other.max_x_m = d+r;
  rejected(other);
  other.max_x_m = inf;
  rejected(other);
  other = g;
  other.min_y_m = 0;
  rejected(other);
  for (double v : {nan, inf, -1., 0., r}) {
    other = g;
    other.posts[0].tolerance_m = v;
    rejected(other);
  }
}
