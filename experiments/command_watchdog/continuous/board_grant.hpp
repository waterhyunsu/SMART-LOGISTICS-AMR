// Additional veto on the REAL SDK path, scoped to one reserved leg.
// Never suppress or queue early motion. The motor-timer build alone can
// answer a live board request after the owner has granted this leg.
#pragma once
#include "../board_interlock/wheel_status.hpp"
#include "session.hpp"
#include <stdexcept>

#if defined(MOVEIT_MOTOR_TIMER) && defined(MOVEIT_BUTTON_TRIAL)
#error "Select one board approval protocol"
#endif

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
#ifdef MOVEIT_MOTOR_TIMER
  enum class Echo { idle, linked, requested, acknowledged, failed, sent, approved, retired };
  Echo echo_=Echo::idle;
  uint32_t request_=0;

  bool check_echo(WheelStatus status, bool heartbeat_sent, const Input & frame,
                  int64_t now, bool confirmed, bool motion) {
    const auto & sample=*frame.sample;
    if (echo_==Echo::retired || confirmed || !frame.active ||
        (!commanded_ && (sample.velocity[0] || sample.velocity[1])) ||
        (heartbeat_sent && frame.manual) ||
        (frame.command && (frame.command->linear_y || frame.command->linear_z ||
                           frame.command->angular_x || frame.command->angular_y)))
      throw std::invalid_argument("unsafe board review");
    if (status.phase==WheelStatus::awaiting_echo) {
      if (echo_!=Echo::linked || !heartbeat_sent || !status.event || motion ||
          sample.read_at<=0 || now<sample.read_at ||
          now-sample.read_at>=WheelStatus::timeout_ms*1000000LL)
        throw std::invalid_argument("unexpected board request");
      request_=status.event;
      first_read_=sample.read_at;
      first_board_ms_=sample.board_ms;
      echo_=Echo::requested;
      return true;
    }
    if (status.phase==WheelStatus::approved || (request_ && !event_)) {
      // Exactly the next read must report the same request as approved.
      if (echo_!=Echo::sent || !heartbeat_sent || status.phase!=WheelStatus::approved ||
          status.event!=request_ || motion || !current(sample,now) ||
          sample.read_at==first_read_ || sample.board_ms==first_board_ms_)
        throw std::invalid_argument("unmatched board approval");
      echo_=Echo::approved;
    }
    if (locked(status)) echo_=Echo::idle;
    return false;
  }
#endif
#ifdef MOVEIT_BUTTON_TRIAL
  bool button_held_=false, button_released_=false;
#endif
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
#ifdef MOVEIT_MOTOR_TIMER
    if (stopping) echo_=Echo::retired;
    else if (check_echo(status,heartbeat_sent,frame,now,confirmed,motion)) return;
#endif
#ifdef MOVEIT_BUTTON_TRIAL
    if (status.phase==WheelStatus::reviewing) {
      // Raw SW1/SW2 and the command registers were checked in OpenCRFrame.
      // Only preserve an existing zero stream. Never issue a grant here.
      if (!linked_zero_ || !heartbeat_sent || event_ || status.event || stopping || confirmed ||
          frame.manual || frame.sample->velocity[0] || frame.sample->velocity[1] || motion ||
          (frame.command && (frame.command->linear_y || frame.command->linear_z ||
                             frame.command->angular_x || frame.command->angular_y)))
        throw std::invalid_argument("unsafe button review");
      button_held_=true;
      button_released_=false;
      return;
    }
#endif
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
#ifdef MOVEIT_BUTTON_TRIAL
      if (button_held_ && heartbeat_sent) button_released_=true;
      if (!heartbeat_sent) button_held_=button_released_=false;
#endif
      linked_zero_=heartbeat_sent;  // The next read follows a successful zero receipt.
      return;
    }
    if (!linked_zero_ || !heartbeat_sent || !status.event || (event_ && status.event!=event_))
      throw std::invalid_argument("foreign board event");
    if (status.phase==WheelStatus::commanded && commanded_) return;
    if (!event_ && status.phase==WheelStatus::approved) {
#ifdef MOVEIT_BUTTON_TRIAL
      if (!button_released_) throw std::invalid_argument("missing button release");
#endif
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

  // Only after this read's worker receipt and a successful lease refresh.
  // A request-cycle zero cannot substitute for the post-approval zero.
  void acknowledged(int64_t wall) {
#ifdef MOVEIT_MOTOR_TIMER
    if (echo_==Echo::idle && linked_zero_) echo_=Echo::linked;
    if (echo_==Echo::requested) echo_=Echo::acknowledged;
#endif
    if (event_ && !zero_ack_wall_) zero_ack_wall_=wall;
  }

#ifdef MOVEIT_MOTOR_TIMER
  // The controller can compute while the board confirms the post-approval
  // zero. check() still rejects any movement without that next ready sample.
  bool controller_startable() const {
    return echo_==Echo::approved && request_ && request_==event_ &&
           !commanded_ && zero_ack_wall_>0;
  }
  bool motion_ready() const {
    return controller_startable() && ready_;
  }

  template<class SDK, class Healthy>
  bool echo_if(SDK & sdk, Healthy healthy) {
    if (echo_!=Echo::acknowledged)
      return echo_!=Echo::requested && echo_!=Echo::failed &&
             echo_!=Echo::sent && echo_!=Echo::retired;
    echo_=Echo::failed;  // A veto, exception or lost ACK consumes this attempt.
    if (!sdk.echo_if(healthy,request_)) return false;
    echo_=Echo::sent;
    return true;
  }
#endif
};
}  // namespace moveit_guard::continuous
