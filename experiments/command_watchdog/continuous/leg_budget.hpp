// Offline trial only. The caller supplies a pinned plan, never a chosen limit.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>

namespace moveit_guard::continuous {
using Goal = std::array<uint8_t, 16>;

struct LegPlan {
  Goal goal_id{}, plan_id{};
  std::string revision;
  double planned_m = 0;
};

struct LegBudget {
  double distance_m;
  int duration_s;
};

inline std::optional<LegBudget> estimate_leg(const LegPlan & plan) {
  const auto valid = [](unsigned char c) {
    return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
           (c >= '0' && c <= '9') || c == '_' || c == '-';
  };
  if (plan.goal_id == Goal{} || plan.plan_id == Goal{} ||
      plan.revision.empty() || plan.revision.size() > 128 ||
      !std::all_of(plan.revision.begin(), plan.revision.end(), valid) ||
      !(plan.planned_m > .16 && plan.planned_m <= 5.)) return std::nullopt;
  const double meters = std::max(.90, plan.planned_m * 1.10);
  return LegBudget{meters, 105 + static_cast<int>(std::ceil((meters - .90) / .03))};
}

// Verified remaining path from the upstream observer, not a new allowance.
// stamp is local monotonic ns (not a PC timestamp or ROS header).
struct PlanSample {
  Goal goal_id{}, plan_id{};
  std::string revision;
  int64_t stamp = 0;
  double remaining_m = 0;
};
}  // namespace moveit_guard::continuous
