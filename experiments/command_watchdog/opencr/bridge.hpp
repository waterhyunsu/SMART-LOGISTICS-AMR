// One goal, one staged TurtleBot3 DynamixelSDKWrapper, one command writer.
// No device discovery, torque enable, ROS graph, approval or retry policy here.
#pragma once

#include <chrono>
#include <condition_variable>
#include <array>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>
#include "../continuous/driver_cycle.hpp"

namespace moveit_guard::continuous {
struct BoardFrame {
  Time start;
  uint32_t millis;
  std::array<int32_t, 2> velocity, ticks;

  // Compatible with ros_input::BoardRead without pulling ROS into the SDK loop.
  template<class BoardRead>
  BoardRead board_read() const {
    return {start.mono, millis, start.wall, ticks, velocity, true};
  }

  bool matches(const Sample & s) const {
    return s.read_at == start.mono && s.wheel_stamp == start.wall &&
      s.board_ms == millis && s.velocity == velocity && s.ticks == ticks;
  }
};

inline Time board_time() {
  using namespace std::chrono;
  return {duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count(),
          duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count()};
}

// Snapshot from one report() call. A cached session reason (even "stop")
// does not identify which deadline subsequently invalidated that report.
struct ReportCheck {
  Reason reason = Reason::none;
  bool sdk_fault = false;
  int64_t ack_age = 0, read_age = 0, wheel_age = 0, scan_age = 0;
  int64_t wall_elapsed = 0, skew = 0;  // all intervals in ns
  const char * failure = nullptr;
};

namespace detail {
inline StopReport review_report(StopReport result, const DriverCycle & cycle, Time now,
                                bool pending, ReportCheck & check) {
  constexpr int64_t ms = 1000000;
  check.failure = nullptr;
  if (result.state == StopState::fault) check.failure = "worker";
  else if (check.sdk_fault) check.failure = "sdk";
  else if (check.ack_age >= 100*ms) check.failure = "ack_age";
  else if (check.read_age >= 180*ms) check.failure = "read_age";
  else if (check.wall_elapsed < 0) check.failure = "wall_rollback";
  else if (check.wheel_age >= 180*ms) check.failure = "wheel_age";
  else if (check.scan_age >= 500*ms) check.failure = "scan_age";
  else if (std::abs(check.skew) > 30*ms) check.failure = "clock_skew";
  // An ACK may trail the decision. Check the original decision deadline
  // even after an ordered stop, without requiring another motion command.
  else if (!cycle.current(now)) check.failure = "cycle";
  if (check.failure) result.state = StopState::fault;
  else if (pending && result.state == StopState::confirmed) result.state = StopState::pending;
  return result;
}
}  // namespace detail

template<class Device>
class OpenCrBridge {
  Device & sdk_;
  DriverCycle cycle_;
  mutable std::mutex poll_mutex_;
  // Single reader publishes complete frames. The watcher never waits for
  // the reader and never mistakes mutex contention for a sensor failure.
  std::array<BoardFrame, 9> frames_{};
  std::atomic<size_t> head_{0}, tail_{0};  // one slot distinguishes full from empty
  std::atomic<bool> reading_{false};
  std::atomic<int> voltage_{0};
  int64_t read_at_ = 0;
  uint32_t board_ms_ = 0;
  std::shared_ptr<Input> next_;
  Input last_;  // accessed by the watchdog thread only
  std::optional<StopReport> latest_;
  int64_t wheel_stamp_ = 0, scan_stamp_ = 0;
  Time sampled_{};
  std::atomic<Reason> reason_{Reason::none};
  std::atomic<bool> closing_{false}, overrun_{false};
  std::thread worker_;
  std::mutex wake_mutex_;
  std::condition_variable wake_;
  bool notified_ = false;

  // Remember a notification even if it arrives during an SDK transaction.
  // Never hold the wait mutex across a poll, SDK access or thread join.
  void notify_worker() {
    {
      std::lock_guard<std::mutex> lock(wake_mutex_);
      notified_ = true;
    }
    wake_.notify_one();
  }

  template<class T>
  T reg(uint16_t address) {
    return sdk_.template get_data_from_device<T>(address, sizeof(T));
  }

  // Called inside the SDK write lock. Never wait for a ROS callback or read.
  Input checked() {
    auto input = std::atomic_exchange(&next_, std::shared_ptr<Input>{});
    if (input) {
      last_ = *input;
      last_.sample.reset();
      last_.scan.reset();
      last_.command.reset();
      last_.manual.reset();
    }
    auto in = input ? std::move(*input) : last_;
    if (in.sample) {
      const auto head = head_.load();
      if (head == tail_.load() || !frames_[head].matches(*in.sample))
        throw std::runtime_error("Unmatched or replayed OpenCR frame");
      head_ = (head + 1) % frames_.size();
      wheel_stamp_ = in.sample->wheel_stamp;
    }
    if (in.scan) scan_stamp_ = in.scan->stamp;
    in.voltage_cv = voltage_;
    // read() rejects any unsuccessful board state before accepting a frame.
    in.board_ok = in.torque_on = in.buttons_clear = !sdk_.guard_fault.load();
    return in;
  }

  void shutdown_zero() noexcept {
    cycle_.revoke();
    // Closing is never proof of standstill. Do not recycle this SDK instance.
    sdk_.guard_fault = true;
    for (int i = 0; i < 3; ++i) {
      try {
        sdk_.write_guarded([](uint8_t * bytes) { std::memset(bytes, 0, 24); });
      } catch (...) {}
    }
  }

public:
  OpenCrBridge(Device & sdk, Binding sources) : sdk_(sdk), cycle_(std::move(sources)) {
    sdk_.init_read_memory(10, 172);  // millis through profile_acceleration_right
  }
  OpenCrBridge(const OpenCrBridge &) = delete;
  OpenCrBridge & operator=(const OpenCrBridge &) = delete;

  // Sole reader, replacing (not duplicating) the driver's read_data_set().
  // Use start.wall for the joint/IMU publication from this exact read.
  BoardFrame read() {
    reading_ = true;
    try {
      if (sdk_.guard_fault) throw std::runtime_error("OpenCR locked");
      const Time start = board_time();
      sdk_.read_data_set();  // void API: the staged wrapper latches every error
      if (sdk_.guard_fault) throw std::runtime_error("OpenCR read failed");
      BoardFrame frame{start, reg<uint32_t>(10), {reg<int32_t>(128), reg<int32_t>(132)},
                       {reg<int32_t>(136), reg<int32_t>(140)}};
      if (classify_feedback(board_ms_, frame.millis, read_at_, start.mono).reason)
        throw std::runtime_error("OpenCR clock stalled or reset");
      board_ms_ = frame.millis;
      read_at_ = start.mono;
      const int voltage = reg<int32_t>(42);
      if (reg<int8_t>(18) || reg<uint8_t>(26) || reg<uint8_t>(27) ||
          reg<uint8_t>(59) || reg<uint8_t>(149) != 1 || voltage < 1120 || voltage > 1300)
        throw std::runtime_error("OpenCR interlock");
      const auto tail = tail_.load();
      const auto next = (tail + 1) % frames_.size();
      if (next == head_.load()) throw std::runtime_error("OpenCR feedback backlog");
      frames_[tail] = frame;
      voltage_ = voltage;
      tail_ = next;
      reading_ = false;
      return frame;
    } catch (...) {
      sdk_.guard_fault = true;
      reading_ = false;
      revoke();
      throw;
    }
  }

  // Single producer. Never replace an unconsumed stop or safety observation.
  // Reject overload rather than queuing commands behind delayed writes.
  bool submit(Input input) {
    std::shared_ptr<Input> empty;
    // Only the watchdog's internal tick may lack a new observation. A
    // producer must not renew motion against the previous wheel sample.
    if (!input.sample || sdk_.guard_fault || closing_ || !std::atomic_compare_exchange_strong(
          &next_, &empty, std::make_shared<Input>(std::move(input)))) {
      sdk_.guard_fault = true;
      if (empty) overrun_ = true;  // failed CAS returned the unconsumed input
      revoke();
      return false;
    }
    notify_worker();
    return true;
  }

  // Start once after submitting the first matched telemetry set.
  void start() {
    if (worker_.joinable() || sdk_.guard_fault || !std::atomic_load(&next_))
      throw std::logic_error("Invalid OpenCR session");
    worker_ = std::thread([this] {
      try {
        while (true) {
          {
            std::unique_lock<std::mutex> lock(wake_mutex_);
            wake_.wait_for(lock, std::chrono::milliseconds(10),
                           [this] { return notified_ || closing_.load(); });
            if (closing_) break;
            notified_ = false;
          }
          {
            std::lock_guard<std::mutex> lock(poll_mutex_);
            // A timer wake owns no fresh observation. Check the existing
            // leases, but do not retransmit an old motion packet. Revocation
            // must still write zero immediately, without a new sensor frame.
            const bool stop_due = cycle_.state() == State::ended && cycle_.reason() != Reason::stop;
            if (!std::atomic_load(&next_) && !stop_due) {
              if (!sdk_.guard_fault && cycle_.current(board_time())) continue;
              cycle_.abort(sdk_, Reason::watchdog);
            } else {
              cycle_.poll(sdk_, [this] {return checked();}, board_time);
            }
            reason_ = cycle_.reason();
            sampled_ = board_time();
            latest_ = cycle_.stop_report(sampled_);
            if (latest_->state == StopState::fault) break;
          }
        }
      } catch (...) {
        sdk_.guard_fault = true;
      }
      shutdown_zero();
    });
  }

  bool input_overrun() const { return overrun_.load(); }
  Reason reason() const { return reason_.load(); }
  void revoke() {
    cycle_.revoke();
    notify_worker();
  }
  void heartbeat(uint8_t count) {
    sdk_.heartbeat_if([this] {return healthy();}, count);
  }

  bool healthy() const {
    // Called inside the SDK lock. Never wait for a writer waiting on us.
    std::unique_lock<std::mutex> lock(poll_mutex_, std::try_to_lock);
    return lock && !sdk_.guard_fault && cycle_.state() != State::ended &&
      cycle_.can_heartbeat(board_time());
  }

  // Never serve a cached confirmation past an input deadline. Access to
  // DriverCycle is serialized with poll. No report while a write is in flight.
  std::optional<StopReport> report(ReportCheck * diagnostic = nullptr) {
    std::unique_lock<std::mutex> lock(poll_mutex_, std::try_to_lock);
    if (!lock || !latest_) return std::nullopt;
    // A read is pending from before the SDK call until the frame or the
    // fault is published. Check the marker before the queue and fault.
    const bool pending = reading_.load() || head_.load() != tail_.load() || std::atomic_load(&next_);
    const auto now = board_time();
    const auto wall_elapsed = now.wall - sampled_.wall;
    ReportCheck check{cycle_.reason(), sdk_.guard_fault.load(),
                      now.mono - latest_->checked_at, now.mono - latest_->last_read_at,
                      now.wall - wheel_stamp_, now.wall - scan_stamp_,
                      wall_elapsed, wall_elapsed - (now.mono - sampled_.mono)};
    auto result = detail::review_report(*latest_, cycle_, now, pending, check);
    if (diagnostic) *diagnostic = check;
    return result;
  }

  // For normal completion revoke first and keep feeding observations through
  // confirmation. On process shutdown join before destroying the SDK object.
  ~OpenCrBridge() {
    cycle_.revoke();
    closing_ = true;
    notify_worker();
    if (worker_.joinable()) worker_.join();
    else shutdown_zero();
  }
};
}  // namespace moveit_guard::continuous
