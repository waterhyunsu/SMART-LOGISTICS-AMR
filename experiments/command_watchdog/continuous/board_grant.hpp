// Additional veto on the REAL SDK path, scoped to one reserved leg.
// No grants are written to the board. Never suppress or queue early motion.
#pragma once
#include "../board_interlock/wheel_status.hpp"
#include "session.hpp"
#include <stdexcept>

namespace moveit_guard::continuous {
class BoardGrant {
  uint32_t event_=0, first_board_ms_=0;
  int64_t zero_ack_wall_=0, first_read_=0;
  bool current(const Sample & sample, int64_t now) const {
    return first_read_>0 && now>=sample.read_at && sample.read_at>=first_read_ &&
        now-first_read_<WheelStatus::timeout_ms*1000000LL &&
        sample.board_ms-first_board_ms_<WheelStatus::timeout_ms;
  }
  bool stop_started_=false;
  bool linked_zero_=false, ready_=false, commanded_=false, awaiting_zero_=false;
public:
  template<class SDK>
  static WheelStatus read(SDK & sdk) {
    return {sdk.template get_data_from_device<uint32_t>(WheelStatus::phase_addr,4),
            sdk.template get_data_from_device<uint32_t>(WheelStatus::event_addr,4)};
  }

  static bool locked(WheelStatus status) {
    return status.phase==WheelStatus::locked && !status.event;
  }

  // Called once per new SDK sample, before any submission to the writer.
  // Invalid order invalidates the whole reservation in serve_sdk_leg.
  void check(WheelStatus status, bool heartbeat_sent, const Input & frame, int64_t now,
             bool stopping, bool confirmed) {
    if (!frame.sample) throw std::invalid_argument("missing board report");
    const bool motion=frame.command && (frame.command->linear || frame.command->angular);
    if (stopping) {
      // An in-flight read can still show the previous grant. Before any
      // motion, cancellation zeros do not disarm the board until local expiry.
      // The board has latched the stop but may still be waiting for a
      // motor read AFTER its zero write. Never turn this into a new grant.
      if (commanded_ && event_) {
        // Start at the first revoked observation even if the board is
        // stuck on commanded, or goes straight from commanded to locked.
        if (!stop_started_) {
          first_read_=frame.sample->read_at;
          first_board_ms_=frame.sample->board_ms;
          stop_started_=true;
        }
        if (!current(*frame.sample,now))
          throw std::invalid_argument("late board stop");
        if (status.phase==WheelStatus::stopping && !status.event) {
          awaiting_zero_=true;
          return;
        }
        if (awaiting_zero_ && !locked(status))
          throw std::invalid_argument("reversed board stop");
      }
      if (locked(status)) {event_=0; return;}
      if (event_ && status.event==event_) {
        if (commanded_ && !confirmed && status.phase==WheelStatus::commanded) return;
        if (!commanded_ && current(*frame.sample,now) &&
            (status.phase==WheelStatus::ready || (!ready_ && status.phase==WheelStatus::approved)))
          return;
      }
      throw std::invalid_argument("unrecognized board grant on stop");
    }
    if (locked(status)) {
      if (event_ || motion) throw std::invalid_argument("board locked");
      linked_zero_=heartbeat_sent;  // The next read follows a successful zero receipt.
      return;
    }
    if (!linked_zero_ || !heartbeat_sent || !status.event || (event_ && status.event!=event_))
      throw std::invalid_argument("foreign board event");
    if (status.phase==WheelStatus::commanded && commanded_) return;
    if (!event_ && status.phase==WheelStatus::approved) {
      event_=status.event;
      first_read_=frame.sample->read_at;
      first_board_ms_=frame.sample->board_ms;
    }
    if (!current(*frame.sample,now))
      throw std::invalid_argument("missing or stale board grant");
    if (status.phase==WheelStatus::approved && !ready_ && !motion) return;
    if (status.phase==WheelStatus::ready && zero_ack_wall_ && !commanded_) {
      if (motion && frame.command->stamp<=zero_ack_wall_)
        throw std::invalid_argument("motion predates board zero");
      ready_=true;
      commanded_=motion;
      return;
    }
    throw std::invalid_argument("missing or out-of-order board grant");
  }

  // The caller received a successful worker receipt for the approved state.
  // At this point no motion was permitted and the worker could only write zero.
  void acknowledged(int64_t wall) {
    if (event_ && !zero_ack_wall_) zero_ack_wall_=wall;
  }
};
}  // namespace moveit_guard::continuous
