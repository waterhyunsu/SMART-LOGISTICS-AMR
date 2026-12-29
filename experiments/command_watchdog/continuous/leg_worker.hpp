// Opt-in single-goal writer for the staged v5 write_guarded contract.
// No port selection, ROS graph, heartbeat generation, torque control or arming.
#pragma once
#include "driver_cycle.hpp"
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <thread>

namespace moveit_guard::continuous {
inline Time local_time() {
  using namespace std::chrono;
  return {duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count(),
          duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count()};
}

struct Receipt {
  uint64_t sequence;
  LegPlan leg;
  StopReport stop;
  Reason reason;
  Command written{};
  int64_t written_at{};
  bool armed_input = false;
  bool motion_ready = false;
};

// Submit one complete observed frame per cycle, including the first at
// construction. Never enqueue commands behind stalled writes. A revoke wakes
// the writer directly and needs neither a new frame nor a ROS callback.
template<class Device>
class LegWorker {
  Device & device_;
  const LegPlan leg_;
  DriverCycle cycle_;
  mutable std::timed_mutex writer_;
  mutable std::mutex mailbox_;
  std::condition_variable completed_;
  bool exited_ = false;
  std::condition_variable wake_;
  std::optional<Input> pending_;
  uint64_t submitted_ = 1, checked_ = 0;
  bool revoke_pending_ = false, closing_ = false;
  std::atomic<bool> failed_{false};
  std::thread worker_;

  void trip() {
    failed_.store(true);
    cycle_.revoke();
    device_.guard_fault.store(true);
  }

  void run() {
    Input last;
    for (;;) {
      std::unique_lock<std::mutex> lock(mailbox_);
      wake_.wait_for(lock, std::chrono::milliseconds(5), [&] {
        return pending_ || revoke_pending_ || closing_ || failed_.load();
      });
      auto frame = std::exchange(pending_, std::nullopt);
      const auto sequence = submitted_;
      const bool cancel = std::exchange(revoke_pending_, false);
      const bool closing = closing_;
      lock.unlock();  // Never block callbacks behind SDK I/O.

      std::lock_guard<std::timed_mutex> writer(writer_);
      const auto now = local_time();
      if (!frame && !failed_.load() && !device_.guard_fault.load() && cycle_.current(now)) {
        if (closing && cycle_.stop_report(now).state == StopState::confirmed) return;
        if (!closing && !cancel) continue;
      }
      // Missing the first or next complete frame, a lost lease, or closing
      // before confirmed stop always sends zero and latches this device.
      if (closing || (!frame && !cancel) || failed_.load() || device_.guard_fault.load()) {
        trip();
        cycle_.abort(device_, Reason::watchdog);
        return;
      }
      const bool running = cycle_.poll(device_, [&] {
        if (frame) {
          last = *frame;
          return std::move(*frame);
        }
        // Revocation without a new observation. Never count a stale read
        // as proof of stopping, nor replay a command, plan or approval.
        last.sample.reset();
        last.command.reset();
        last.scan.reset();
        last.manual.reset();
        last.plan.reset();
        last.active = false;
        return last;
      }, local_time);
      if ((!running && cycle_.reason() != Reason::stop) || !cycle_.current(local_time())) {
        trip();
        // Revocation or a deadline may have occurred after the SDK accepted
        // the preceding write. Always attempt zero, never claim a clean stop.
        cycle_.abort(device_, Reason::interlock);
        return;
      }
      if (frame) {
        std::lock_guard<std::mutex> commit(mailbox_);
        checked_ = sequence;
        completed_.notify_all();
      }
    }
  }

public:
  LegWorker(Device & device, Binding binding, LegPlan plan, Input initial)
    : device_(device), leg_(std::move(plan)), cycle_(std::move(binding), leg_),
      pending_(std::move(initial)), worker_([this] {
        run();
        std::lock_guard<std::mutex> lock(mailbox_);
        exited_ = true;
        completed_.notify_all();
      }) {}
  LegWorker(const LegWorker &) = delete;
  LegWorker & operator=(const LegWorker &) = delete;

  // One-based, leg-local sequence, never a replacement for source stamps.
  // Skipping or overwriting even one command could hide a stop request.
  bool submit(uint64_t sequence, Input frame) {
    std::lock_guard<std::mutex> lock(mailbox_);
    if (closing_ || failed_.load()) return false;
    // Every owner sequence must advance the board observation. Only the
    // writer's own asynchronous stop can proceed without another read.
    if (checked_ != submitted_ || !sequence || sequence != submitted_ + 1 || !frame.sample) trip();
    else {
      pending_ = std::move(frame);
      submitted_ = sequence;
    }
    wake_.notify_one();
    return !failed_.load();
  }

  void revoke() {
    cycle_.revoke();  // Also checked between selection and write completion.
    std::lock_guard<std::mutex> lock(mailbox_);
    revoke_pending_ = true;
    wake_.notify_one();
  }

  // Any invalid conversion, identity loss or disconnection is a fault,
  // rather than an operator's normal stop followed by release.
  void invalidate() {
    std::lock_guard<std::mutex> lock(mailbox_);
    trip();
    wake_.notify_one();
  }

  // May be called from heartbeat_if under the SDK lock. Never wait here:
  // write_guarded selects only after taking that same lock.
  bool healthy() const {
    std::unique_lock<std::timed_mutex> writer(writer_, std::try_to_lock);
    return writer && !failed_.load() && !device_.guard_fault.load() &&
           cycle_.can_heartbeat(local_time());
  }

  // Do not expose the preceding ACK during an in-flight transaction.
  std::optional<Receipt> receipt() const {
    std::unique_lock<std::timed_mutex> writer(writer_, std::try_to_lock);
    if (!writer) return std::nullopt;
    return snapshot();
  }

  // Only the owner waits. Never hold the mailbox while acquiring writer_.
  // The caller owns the absolute deadline, including sensor acquisition.
  std::optional<Receipt> wait_receipt(uint64_t seq, std::chrono::steady_clock::time_point end) {
    using Clock = std::chrono::steady_clock;
    {
      std::unique_lock<std::mutex> lock(mailbox_);
      if (!seq || seq != submitted_ ||
          !completed_.wait_until(lock, end, [&] {return checked_ >= seq || exited_;}))
        return std::nullopt;
    }
    std::unique_lock<std::timed_mutex> writer(writer_, std::defer_lock);
    if (Clock::now() >= end || !writer.try_lock_until(end)) return std::nullopt;
    auto r = snapshot();
    if (Clock::now() >= end || !r ||
        (r->sequence != seq && r->stop.state != StopState::fault)) return std::nullopt;
    return r;
  }

private:
  std::optional<Receipt> snapshot() const {
    std::lock_guard<std::mutex> lock(mailbox_);
    if (!failed_.load() && (checked_ != submitted_ || revoke_pending_ ||
        (cycle_.state() == State::ended && cycle_.reason() == Reason::none)))
      return std::nullopt;
    const auto now = local_time();
    auto report = cycle_.stop_report(now);
    if (failed_.load() || device_.guard_fault.load()) report.state = StopState::fault;
    const bool armed = report.state == StopState::pending && cycle_.armed_input(now);
    const bool ready = report.state == StopState::pending && cycle_.motion_ready(now);
    return Receipt{checked_, leg_, std::move(report), cycle_.reason(),
                   cycle_.written(), cycle_.written_at(), armed, ready};
  }

public:
  ~LegWorker() {
    {
      std::lock_guard<std::mutex> lock(mailbox_);
      closing_ = true;
      cycle_.revoke();
      wake_.notify_one();
    }
    worker_.join();
  }
};
}  // namespace moveit_guard::continuous
