#pragma once
#include <algorithm>
#include <cmath>
#include <vector>

enum class View { unknown, clear, blocked };

// Angles are in the airport Waffle's forward-facing base_scan frame.
// A 0.60 m rear semicircle conservatively covers its footprint and 0.15 m retreat.
inline View sector(const std::vector<float>& ranges, double first, double step,
                   double minimum, double maximum, bool rear) {
  const int half = rear ? 90 : 35;
  // LaserScan uses float32. Comparing .95f to a double .95 treats equality as blocked.
  const float distance = rear ? .60f : .95f;
  if (!std::isfinite(maximum) || !(step > 0 && step <= .035 && minimum >= 0 &&
                                    minimum < distance && maximum > distance))
    return View::unknown;
  std::vector<bool> seen(half + 1);
  bool invalid = false;
  for (size_t i = 0; i < ranges.size(); ++i) {
    const double angle = std::remainder(first + i * step - (rear ? M_PI : 0), 2*M_PI) * 180/M_PI;
    if (!std::isfinite(angle) || std::abs(angle) > half + .51) continue;
    const float r = ranges[i];
    if (std::isfinite(r) && r >= minimum && r < distance) return View::blocked;
    if (!(r >= minimum && (r <= maximum || r == INFINITY))) invalid = true;
    seen[std::clamp<int>(std::lround((angle + half)/2), 0, half)] = true;
  }
  return !invalid && std::all_of(seen.begin(), seen.end(), [](bool b){return b;})
    ? View::clear : View::unknown;
}
