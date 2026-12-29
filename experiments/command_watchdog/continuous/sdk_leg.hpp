// One already exclusively owned, staged OpenCR SDK per reservation.
// No port opening, approval, synthetic messages or heartbeat generation.
#pragma once
#include "local_link.hpp"
#include "nav_frame.hpp"
#include "approval.hpp"
#include "board_grant.hpp"

namespace moveit_guard::continuous {
// Do not renew the heartbeat during the supervisor's two-second handoff.
// A link can expire only *after* a confirmed zero receipt. Keep checking
// the last heartbeat counter and every command byte through release.
class BoardLease {
  bool expired_ = false;
  std::optional<uint8_t> idle_counter_;
public:
  bool expired() const { return expired_; }

  template<class Byte>
  void check(Byte byte, std::optional<uint8_t> sent, bool confirmed_stop,
             const std::array<int32_t,2> & velocity) {
    const auto linked = byte(15);
    if (!sent) {
      if (idle_counter_ && *idle_counter_ != byte(19))
        throw std::invalid_argument("foreign heartbeat before approval");
      idle_counter_=byte(19);
    }
    if (byte(14) || byte(148)!=1 || linked>1 ||
        (!sent && linked) || (sent && byte(19)!=*sent) ||
        (expired_ && (linked || !confirmed_stop)) || (sent && !linked && !confirmed_stop))
      throw std::invalid_argument("unexpected board heartbeat or motor state");
    if (!sent || confirmed_stop) {
      for (int address=150; address<174; ++address)
        if (byte(address)) throw std::invalid_argument("residual board command");
      if (velocity[0] || velocity[1]) throw std::invalid_argument("wheel motion while stopped");
    }
    if (sent && !linked) expired_ = true;
  }
};

// 'collect' must deliver messages from this read to the serialized receiver
// and return the current independently verified graph and interlocks.
template<class SDK, class Collect>
bool serve_sdk_leg(int fd, const std::string & mode, SDK & sdk,
                   const Binding & binding, const LegPlan & plan, Collect collect, FieldCheck verify = {},
                   std::function<void(const Goal &)> on_ready = {}) {
  try {
    ros_input::NavFrame receiver(binding);
    LegApproval approval(plan);
    std::optional<uint8_t> sent;
    uint8_t next=0;
    BoardLease lease;
    BoardGrant grant;
    (void)on_ready;  // Non-timer builds never emit a readiness notification.
    const bool field = mode=="REAL";
    bool locked=false;
    return serve_leg(fd, mode, sdk, binding, plan, [&](uint64_t seq, bool stopping, bool wheels_still) {
      if (sdk.guard_fault.load()) throw std::runtime_error("SDK fault");
      const auto started = local_time();
      sdk.read_data_set();
      const ros_input::OpenCRFrame frame(sdk, started.mono, started.wall, field);
      const auto byte=[&](int address){ return sdk.template get_data_from_device<uint8_t>(address,1); };
      lease.check(byte, sent, field && stopping && wheels_still && locked, frame.board().velocity);
      const auto status = frame.status();
      locked=field && BoardGrant::locked(status);
#ifdef MOVEIT_MOTOR_TIMER
      if (field && !stopping && status.phase!=WheelStatus::commanded) {
        for (int address=150; address<174; ++address)
          if (byte(address)) throw std::invalid_argument("residual command before motion");
      }
#endif
      if (field && lease.expired() && !locked)
        throw std::invalid_argument("board still armed at lease expiry");
      next=static_cast<uint8_t>(byte(19)+1);
      receiver.feedback().capture(frame);
      auto metadata = collect(receiver, frame.board(), seq, stopping);
      auto input = receiver.observe(local_time().mono, std::move(metadata), stopping);
      if (!input.sample || input.sample->read_at != started.mono ||
          input.sample->board_ms != frame.board().board_ms)
        throw std::invalid_argument("unexpected feedback transaction");
      if (field) grant.check(status, sent.has_value(), input, local_time().mono, stopping, wheels_still);
      approval.check(input,local_time().mono,stopping);
      if (!sent && (input.sample->velocity[0] || input.sample->velocity[1] ||
                    (input.command && (input.command->linear || input.command->angular))))
        throw std::invalid_argument("board must start stationary");
      return input;
    }, [&](const auto & worker, int64_t started) {
      // The local supervisor may exchange zero receipts for seconds before
      // approval. Only a validated grant AND its successful worker receipt
      // can start the board heartbeat. No writes to the lease while waiting.
      if (!approval.granted()) return !sent && worker.healthy() && !sdk.guard_fault.load();
      const auto healthy=[&] {
        pollfd pending{fd,POLLIN,0};
        return worker.healthy() && poll(&pending,1,0)==0 &&
               local_time().mono-started<65000000;
      };
      bool refreshed=false;
      sdk.heartbeat_if([&]{return refreshed=healthy();},next);
      if (!refreshed || sdk.guard_fault.load()) return false;
      if (field) {
        grant.acknowledged(local_time().wall);
#ifdef MOVEIT_MOTOR_TIMER
        // Under the same SDK lock, re-check the actual zero ACK for this
        // transaction. Never spend the request on a queued revoke or delay.
        if (!grant.echo_if(sdk,[&] {
          const auto ack=worker.receipt();
          return ack && ack->stop.last_read_at>=started && ack->written_at>=ack->stop.last_read_at &&
                 !ack->written.linear && !ack->written.angular && healthy();
        }) || sdk.guard_fault.load()) return false;
        if (on_ready && grant.controller_startable()) {
          const auto ack=worker.receipt();
          if (ack && ack->motion_ready && ack->stop.last_read_at>=started &&
              ack->written_at>=ack->stop.last_read_at && !ack->written.linear &&
              !ack->written.angular && healthy()) {
            // The exact goal may now compute. The next board sample is
            // mandatory before the writer can consume any nonzero command.
            std::exchange(on_ready,{})(plan.goal_id);
            if (!healthy()) return false;
          }
        }
#endif
      }
      sent=next;
      return true;
    }, std::move(verify), [&lease] {return lease.expired();}, [&locked] {return locked;});
  } catch (...) {
    shutdown(fd, SHUT_RDWR);
    return false;
  }
}
}  // namespace moveit_guard::continuous
