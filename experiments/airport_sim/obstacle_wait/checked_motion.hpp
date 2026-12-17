#pragma once
#include <nav2_behaviors/timed_behavior.hpp>

namespace airport_backup {
// Some native failures (such as missing TF after motion began) return an error
// without publishing zero. Do not leave a previous reverse command active.
template<class NativeCycle, class Stop>
nav2_behaviors::ResultStatus checked_motion(NativeCycle&& move, Stop&& stop) {
  nav2_behaviors::ResultStatus result;
  try {
    result = move();
  } catch (...) {
    stop();
    throw;
  }
  if (result.status == nav2_behaviors::Status::FAILED) stop();
  return result;
}
}  // namespace airport_backup
