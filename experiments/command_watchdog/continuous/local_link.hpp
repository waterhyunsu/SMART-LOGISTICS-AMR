// One inherited socketpair per reservation. The supervisor, not the client,
// pins the mode, sources and plan. The observer supplies independent inputs.
#pragma once
#include "leg_worker.hpp"
#include <memory>
#include <functional>
#include <poll.h>
#include <sstream>
#include <sys/socket.h>

namespace moveit_guard::continuous {
template<class Bytes>
std::string link_hex(const Bytes & value) {
  const char digits[] = "0123456789abcdef";
  std::string out;
  for (unsigned char byte : value) {
    out += digits[byte >> 4];
    out += digits[byte & 15];
  }
  return out;
}

// Only after revocation and a confirmed stop. The writer periodically
// takes its mutex even when idle. A busy snapshot is not a new observation.
// Wait at most one writer interval for the same receipt, never retry a
// negative result or extend the original sample lifetime.
template<class Worker, class Now, class Pause>
std::optional<Receipt> release_snapshot(Worker & worker, int64_t last_read,
                                        Now now, Pause pause) {
  const auto start = now();
  for (;;) {
    auto report = worker.receipt();
    const auto t = now();
    if (last_read <= 0 || last_read > start || t < start ||
        t - start >= 5000000 || t - last_read >= 180000000) return std::nullopt;
    if (report) return report;
    pause();
  }
}

// The installed OpenCR updates its time register every 20 ms. Wait before
// reading, outside the SDK lock, without retrying or re-dating a stale read.
// Charge the wait to the current request and keep servicing ROS and cancel.
inline constexpr int64_t board_update_ns=20000000;

template<class Now, class Pump>
bool board_interval(int64_t completed, int64_t entered, Now now, Pump pump) {
  if (completed<=0 || completed>entered) return false;
  auto previous=entered;
  for (;;) {
    const auto t=now();
    if (t<previous || t-entered>=50000000) return false;
    if (t-completed>=board_update_ns) return true;
    previous=t;
    if (!pump()) return false;
  }
}

// A separate local supervisor verifies each REAL transaction. A preflight
// is a fresh stationary board read, never a worker poll or a motion sample.
using FieldCheck = std::function<std::string(const std::string &,uint64_t)>;

template<class Device, class Observe, class Refresh>
bool serve_leg(int fd, const std::string & mode, Device & device,
               const Binding & sources, const LegPlan & leg, Observe observe, Refresh refresh,
               FieldCheck verify = {}, std::function<bool()> lease_expired = {},
               std::function<bool()> board_locked = {}) {
  using Worker = LegWorker<Device>;
  std::unique_ptr<Worker> worker;
  auto fail = [&] {
    if (worker) worker->invalidate();
    shutdown(fd, SHUT_RDWR);
    return false;
  };
  auto reply = [&](const std::string & data) {
    return send(fd, data.data(), data.size(), MSG_NOSIGNAL|MSG_DONTWAIT) == ssize_t(data.size());
  };
  int type = 0, family = 0;
  socklen_t size = sizeof(int);
  const auto limit = estimate_leg(leg);
  if (getsockopt(fd, SOL_SOCKET, SO_TYPE, &type, &size) || type != SOCK_SEQPACKET ||
      getsockopt(fd, SOL_SOCKET, SO_DOMAIN, &family, &size) || family != AF_UNIX ||
      (mode != "BENCH" && mode != "REAL") || (mode == "REAL" && (!verify || !lease_expired || !board_locked)) ||
      !limit || sources.goal != leg.goal_id)
    return fail();
  bool bound = false, revoked = false, confirmed = false, wheels_still = false;
  bool moving = false, awaiting_revoke = false;
  uint64_t sequence = 0, parked = 0;
  int64_t last_read = 0;
  try {
    for (;;) {
      pollfd p{fd, POLLIN, 0};
      if (poll(&p, 1, bound ? 180 : 5000) != 1 || p.revents != POLLIN) return fail();
      char buf[512];
      auto n = recv(fd, buf, sizeof(buf), MSG_DONTWAIT|MSG_TRUNC);
      if (n <= 0 || n > ssize_t(sizeof(buf))) return fail();
      std::istringstream in(std::string(buf, n));
      std::string op;
      if (!(in >> op)) return fail();
      if (!bound) {
        std::string tag, goal, gid, plan, revision;
        double length, distance;
        int duration;
        if (op != "bind" || !(in >> tag >> goal >> gid >> plan >> revision
                                 >> length >> distance >> duration) || !in.eof() ||
            tag != mode || goal != link_hex(sources.goal) || gid != link_hex(sources.navigator) ||
            plan != link_hex(leg.plan_id) || revision != leg.revision || length != leg.planned_m ||
            distance != limit->distance_m || duration != limit->duration_s ||
            (verify && !verify("bind",0).empty()) || !reply("bound " + mode)) return fail();
        bound = true;
        continue;
      }
      if (op == "revoke" && in.eof() && worker && !revoked) {
        worker->revoke();
        revoked = true;
        awaiting_revoke = false;
        continue;
      }
      if (awaiting_revoke) return fail();
      uint64_t seq;
      if (!(in >> seq)) return fail();
      if (verify && op == "preflight") {
        if (worker || revoked || sequence || !in.eof() || !seq || seq != ++parked) return fail();
        auto result = verify(op, seq);
        if (result.empty() || !reply(result)) return fail();
        continue;
      }
      if (op == "release" && in.eof() && revoked && confirmed && seq == sequence) {
        // Wheel confirmation alone cannot retire the REAL reservation. Require
        // the SDK's post-stop observation, even if the supervisor waited.
        if (mode == "REAL" && !lease_expired()) return fail();
        if (verify && !verify(op,seq).empty()) return fail();
        auto r = release_snapshot(*worker, last_read, [] {return local_time().mono;},
          [] {std::this_thread::sleep_for(std::chrono::microseconds(250));});
        if (!r || r->sequence != seq || r->stop.state != StopState::confirmed ||
            r->stop.last_read_at != last_read || local_time().mono-last_read >= 180000000)
          return fail();
        worker.reset();
        return !device.guard_fault.load() && reply("released");
      }
      int64_t stamp = 0;
      double remaining = 0.;
      if (seq != ++sequence || !seq || (revoked ? op != "stop" :
          (op != "tick" || !(in >> stamp >> remaining) || stamp <= 0 ||
           !(remaining >= 0 && remaining <= 5))) || !in.eof()) return fail();
      // Charge the board read and ROS join against the same 65 ms deadline.
      // A disconnect or queued revoke during observation must veto submission.
      const auto started = local_time().mono;
      if (verify && (!parked || !verify(op,seq).empty())) return fail();
      auto frame = observe(seq, revoked, wheels_still);
      const auto field=frame.field;
      const auto now = local_time().mono;
      pollfd pending{fd, POLLIN, 0};
      if (poll(&pending, 1, 0) != 0 || now-started >= 65000000 ||
          !frame.sample || frame.sample->read_at <= last_read ||
          (revoked && (frame.active || frame.manual || frame.command || frame.plan)) ||
          (!revoked && (!frame.active || stamp > now || now-stamp >= 180000000)))
        return fail();
      if (!revoked)
        frame.plan = PlanSample{leg.goal_id, leg.plan_id, leg.revision, stamp, remaining};
      if (!worker) worker = std::make_unique<Worker>(device, sources, leg, std::move(frame));
      else if (!worker->submit(seq, std::move(frame))) return fail();
      const auto deadline = std::chrono::steady_clock::time_point(
          std::chrono::nanoseconds(started)) + std::chrono::milliseconds(65);
      auto receipt = worker->wait_receipt(seq, deadline);
      if (!receipt) return fail();
      const auto & stop = receipt->stop;
      if (receipt->sequence != seq || stop.goal != leg.goal_id ||
          stop.navigator != sources.navigator || stop.state == StopState::fault ||
          stop.last_read_at <= last_read || local_time().mono-started >= 65000000) return fail();
      // A Nav2 zero can end the writer before the supervisor sees the result.
      // Preserve its actual ACK, stop refreshing immediately and accept only
      // revoke next. Neither this receipt nor a later zero proves wheel rest.
      const bool motion = receipt->written.linear || receipt->written.angular;
      if (mode == "REAL" && !revoked && (stop.zero_ack_at || (moving && !motion))) {
        if (!moving || motion || receipt->reason != Reason::stop ||
            stop.state != StopState::pending || stop.zero_ack_at != receipt->written_at ||
            stop.zero_ack_at != stop.checked_at || receipt->armed_input) return fail();
        awaiting_revoke = true;
      }
      moving = motion;
      if (!revoked && !awaiting_revoke &&
          (!refresh(*worker, started) || local_time().mono-started >= 65000000))
        return fail();
      wheels_still = stop.state == StopState::confirmed;
      confirmed = wheels_still && (mode != "REAL" || board_locked());
      last_read = stop.last_read_at;
      std::ostringstream out;
      out << (awaiting_revoke ? "stopping " : confirmed ? "confirmed " : "pending ")
          << seq << ' ' << stop.zero_ack_at
          << ' ' << last_read << ' ' << stop.checked_at;
      if (verify) {
        if (receipt->written_at < last_read || receipt->written_at > stop.checked_at)
          return fail();
        out << ' ' << receipt->written_at << ' ' << receipt->written.linear
            << ' ' << receipt->written.angular;
#ifdef MOVEIT_FIELD_INPUT_ACK
        if (mode == "REAL" && op == "tick" && receipt->armed_input && board_locked())
          out << " armed_input";
#endif
      }
      if ((field && !field->current(local_time().mono)) || !reply(out.str())) return fail();
    }
  } catch (...) { return fail(); }
}
}  // namespace moveit_guard::continuous
