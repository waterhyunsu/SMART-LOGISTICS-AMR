// One already exclusively owned, staged OpenCR SDK per reservation.
// No port opening, approval, synthetic messages or heartbeat generation.
#pragma once
#include "local_link.hpp"
#include "nav_frame.hpp"
#include "approval.hpp"

namespace moveit_guard::continuous {
// Do not renew the heartbeat during the supervisor's two-second handoff.
// A link can expire only *after* a confirmed zero receipt. Keep checking
// the last heartbeat counter and every command byte through release.
class BoardLease {
  bool expired_ = false;
public:
  bool expired() const { return expired_; }

  template<class Byte>
  void check(Byte byte, std::optional<uint8_t> sent, bool confirmed_stop,
             const std::array<int32_t,2> & velocity) {
    const auto linked = byte(15);
    if (byte(14) || byte(148)!=1 || linked>1 ||
        (!sent && linked) || (sent && byte(19)!=*sent) ||
        (expired_ && (linked || !confirmed_stop)) || (sent && !linked && !confirmed_stop))
      throw std::invalid_argument("unexpected board heartbeat or motor state");
    if (!sent || confirmed_stop) {
      if (velocity[0] || velocity[1]) throw std::invalid_argument("wheel motion while stopped");
      for (int address=150; address<174; ++address)
        if (byte(address)) throw std::invalid_argument("residual board command");
    }
    if (sent && !linked) expired_ = true;
  }
};

// 'collect' must deliver messages from this read to the serialized receiver
// and return the current independently verified graph and interlocks.
template<class SDK, class Collect>
bool serve_sdk_leg(int fd, const std::string & mode, SDK & sdk,
                   const Binding & binding, const LegPlan & plan, Collect collect, FieldCheck verify = {}) {
  try {
    ros_input::NavFrame receiver(binding);
    LegApproval approval(plan);
    std::optional<uint8_t> sent;
    uint8_t next=0;
    BoardLease lease;
    const bool field = mode=="REAL";
    return serve_leg(fd, mode, sdk, binding, plan, [&](uint64_t seq, bool stopping, bool confirmed) {
      if (sdk.guard_fault.load()) throw std::runtime_error("SDK fault");
      const auto started = local_time();
      sdk.read_data_set();
      const ros_input::OpenCRFrame frame(sdk, started.mono, started.wall);
      const auto byte=[&](int address){ return sdk.template get_data_from_device<uint8_t>(address,1); };
      lease.check(byte, sent, field && stopping && confirmed, frame.board().velocity);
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
    }, std::move(verify), [&lease] {return lease.expired();});
  } catch (...) {
    shutdown(fd, SHUT_RDWR);
    return false;
  }
}
}  // namespace moveit_guard::continuous
