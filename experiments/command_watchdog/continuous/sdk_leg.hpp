// One already exclusively owned, staged OpenCR SDK per reservation.
// No port opening, approval, synthetic messages or heartbeat generation.
#pragma once
#include "local_link.hpp"
#include "nav_frame.hpp"
#include "approval.hpp"

namespace moveit_guard::continuous {
// 'collect' must deliver messages from this read to the serialized receiver
// and return the current independently verified graph and interlocks.
template<class SDK, class Collect>
bool serve_sdk_leg(int fd, const std::string & mode, SDK & sdk,
                   const Binding & binding, const LegPlan & plan, Collect collect) {
  try {
    ros_input::NavFrame receiver(binding);
    LegApproval approval(plan);
    return serve_leg(fd, mode, sdk, binding, plan, [&](uint64_t seq, bool stopping) {
      if (sdk.guard_fault.load()) throw std::runtime_error("SDK fault");
      const auto started = local_time();
      sdk.read_data_set();
      const ros_input::OpenCRFrame frame(sdk, started.mono, started.wall);
      receiver.feedback().capture(frame);
      auto metadata = collect(receiver, frame.board(), seq, stopping);
      auto input = receiver.observe(local_time().mono, std::move(metadata), stopping);
      if (!input.sample || input.sample->read_at != started.mono ||
          input.sample->board_ms != frame.board().board_ms)
        throw std::invalid_argument("unexpected feedback transaction");
      approval.check(input,local_time().mono,stopping);
      return input;
    });
  } catch (...) {
    shutdown(fd, SHUT_RDWR);
    return false;
  }
}
}  // namespace moveit_guard::continuous
