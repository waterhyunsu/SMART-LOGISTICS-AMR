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
    std::optional<uint8_t> sent;
    uint8_t next=0;
    return serve_leg(fd, mode, sdk, binding, plan, [&](uint64_t seq, bool stopping) {
      if (sdk.guard_fault.load()) throw std::runtime_error("SDK fault");
      const auto started = local_time();
      sdk.read_data_set();
      const ros_input::OpenCRFrame frame(sdk, started.mono, started.wall);
      const auto byte=[&](int address){ return sdk.template get_data_from_device<uint8_t>(address,1); };
      if (byte(14) || byte(148)!=1 ||
          (!sent && byte(15)) || (sent && (byte(15)!=1 || byte(19)!=*sent)))
        throw std::invalid_argument("unexpected board heartbeat or motor state");
      if (!sent) {
        for (int address=150; address<174; ++address)
          if (byte(address)) throw std::invalid_argument("residual board command");
      }
      next=static_cast<uint8_t>(byte(19)+1);
      receiver.feedback().capture(frame);
      auto metadata = collect(receiver, frame.board(), seq, stopping);
      auto input = receiver.observe(local_time().mono, std::move(metadata), stopping);
      if (!input.sample || input.sample->read_at != started.mono ||
          input.sample->board_ms != frame.board().board_ms)
        throw std::invalid_argument("unexpected feedback transaction");
      approval.check(input,local_time().mono,stopping);
      if (!sent && (input.manual || input.sample->velocity[0] || input.sample->velocity[1] ||
                    (input.command && (input.command->linear || input.command->angular))))
        throw std::invalid_argument("board must start stationary");
      return input;
    }, [&](const auto & worker, int64_t started) {
      bool refreshed=false;
      sdk.heartbeat_if([&]{
        pollfd pending{fd,POLLIN,0};
        refreshed=worker.healthy() && poll(&pending,1,0)==0 &&
                  local_time().mono-started<65000000;
        return refreshed;
      },next);
      if (!refreshed || sdk.guard_fault.load()) return false;
      sent=next;
      return true;
    });
  } catch (...) {
    shutdown(fd, SHUT_RDWR);
    return false;
  }
}
}  // namespace moveit_guard::continuous
