// Offline sizing experiment. No Session, ROS, actuator output or real approval.
#include "session.hpp"
#include <array>
#include <charconv>
#include <iostream>
#include <iomanip>
#include <limits>
#include <stdexcept>
#include <string_view>

namespace {
using moveit_guard::continuous::Goal;
using moveit_guard::continuous::detail::Travel;
#define CHECK(x) do { if (!(x)) throw std::runtime_error(#x); } while (false)

constexpr double speed = .03, tick = .05, reserve = .10;
using moveit_guard::continuous::LegBudget;

LegBudget estimate(double planned_m) {
  const auto budget = moveit_guard::continuous::estimate_leg(
      {Goal{1}, Goal{2}, "synthetic", planned_m});
  if (!budget) throw std::invalid_argument("outside study range");
  return *budget;
}

bool parse(std::string_view raw, double & meters) {
  const auto end = raw.data()+raw.size();
  const auto parsed = std::from_chars(raw.data(), end, meters);
  return parsed.ec == std::errc{} && parsed.ptr == end;
}

struct Replay {
  const Goal goal;
  const LegBudget limit;
  Travel travel{};
  bool ended = false;
  unsigned samples = 0;

  bool advance(Goal observed_goal, double dx, double dy, bool active = true) {
    if (ended || !active || goal == Goal{} || observed_goal != goal ||
        !std::isfinite(dx) || !std::isfinite(dy)) {
      ended = true;
      return false;
    }
    travel.integrate(speed, tick);
    travel.odometry(dx, dy);
    ended = ++samples * tick >= limit.duration_s - reserve ||
            travel.exhausted(limit.distance_m, speed * reserve);
    return !ended;
  }
};

void study(const std::array<double, 5> & lengths) {
  double total = 0;
  unsigned outside_field = 0;
  for (size_t i = 0; i < lengths.size(); ++i) {
    const double length = lengths[i];
    const Goal id{static_cast<uint8_t>(i+1)};
    const auto limit = estimate(length);
    Replay leg{id, limit};
    // A separate synthetic goal for each full path, never split to evade a cap.
    while (leg.travel.observed < length)
      CHECK(leg.advance(id, 0., speed*tick));
    total += length;
    outside_field += leg.travel.exhausted(.90);
    // Out and back detour beyond the planned path: net displacement is irrelevant.
    for (int step=0; step<300 && !leg.ended; ++step)
      leg.advance(id, step%2 ? .003 : -.003, 0.);
    CHECK(leg.ended && leg.travel.observed + speed*reserve >= limit.distance_m);
    CHECK(!leg.advance(id, 0., 0.));
    std::cout << "Memory leg " << i+1 << " estimate " << limit.distance_m
              << " m, " << limit.duration_s << " s\n";
  }
  std::cout << "Planned " << total << " m, legs reaching field distance cap "
            << outside_field << "/5\n";
}

void failures() {
  for (double v : {0., -.2, .16, 5.01, std::numeric_limits<double>::infinity(),
                   std::numeric_limits<double>::quiet_NaN()}) {
    try { estimate(v); CHECK(false); } catch (const std::invalid_argument &) {}
  }
  const Goal id{1};
  Replay interrupted{id, estimate(2.)};
  CHECK(interrupted.advance(id, .0015, 0.));
  CHECK(!interrupted.advance(id, 0., 0., false));
  CHECK(!interrupted.advance(id, .0015, 0.));
  Replay replaced{id, estimate(2.)};
  CHECK(!replaced.advance(Goal{2}, 0., 0.));
  Replay frozen{id, estimate(2.)};
  for (int i=0; i<1500 && !frozen.ended; ++i) frozen.advance(id, 0., 0.);
  CHECK(frozen.ended && frozen.travel.issued + speed*reserve >= frozen.limit.distance_m);
}

}  // namespace

int main(int argc, char **argv) {
  std::array<double, 5> paths{2.4, 1.4, 3.7, 2.1, 2.0};
  if (argc == 3 && std::string_view(argv[1]) == "--estimate") {
    double meters;
    if (!parse(argv[2], meters)) return 2;
    try {
      const auto limit = estimate(meters);
      std::cout << std::setprecision(17) << "{\"distance_m\":" << limit.distance_m
                << ",\"duration_s\":" << limit.duration_s << "}\n";
    } catch (const std::invalid_argument &) { return 2; }
    return 0;
  }
  if (argc != 1 && argc != 6) return 2;
  if (argc == 6) {
    for (size_t i = 0; i < paths.size(); ++i)
      if (!parse(argv[i+1], paths[i])) return 2;
  }
  failures();
  try { study(paths); } catch (const std::invalid_argument &) { return 2; }
}
