// One synthetic leg per process. stdin is a BENCH fixture, never an arm service.
// No device, ROS participant, socket, or host timestamps are accepted.
#include "driver_cycle.hpp"
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>

using namespace moveit_guard::continuous;
using moveit_guard::Command;
using moveit_guard::Time;

namespace {
constexpr int64_t ms = 1000000;

Gid bytes(const std::string & hex) {
  const std::string digits = "0123456789abcdef";
  if ((hex.size() != 32 && hex.size() != 48) ||
      hex.find_first_not_of(digits) != std::string::npos ||
      hex.find_first_not_of('0') == std::string::npos)
    throw std::invalid_argument("invalid BENCH ID");
  Gid result;
  for (size_t i = 0; i < hex.size(); i += 2)
    result += static_cast<char>(16*digits.find(hex[i]) + digits.find(hex[i+1]));
  return result;
}

Goal uuid(const std::string & hex) {
  const auto decoded = bytes(hex);
  Goal result{};
  if (decoded.size() != result.size()) throw std::invalid_argument("invalid BENCH UUID");
  std::copy(decoded.begin(), decoded.end(), result.begin());
  return result;
}

struct VirtualPort {
  std::atomic<bool> guard_fault{false};
  Command held;
  Time now{};

  template<class Select>
  bool write_guarded(Select select) {
    uint8_t data[24]{};
    select(data);
    std::memcpy(&held.linear, data, 4);
    std::memcpy(&held.angular, data+20, 4);
    now.mono += ms;
    now.wall += ms;
    return true;
  }
};

struct Replay {
  const Binding binding;
  const LegPlan plan;
  DriverCycle driver;
  VirtualPort port;
  int64_t previous = 0;
  double distance = 0, angle = 0;
  std::array<double, 2> ticks{};

  Replay(Binding b, LegPlan p)
    : binding(std::move(b)), plan(std::move(p)), driver(binding, plan) {}

  void poll(int64_t mono, double remaining, double v, double w, bool approve, bool revoke) {
    port.now = {mono, mono + 10000*ms};
    const double dt = previous ? (mono-previous)*1e-9 : 0;
    previous = mono;
    const auto linear = port.held.linear*.01, angular = port.held.angular*.01;
    distance += linear*dt;
    angle = std::remainder(angle + angular*dt, 2*std::acos(-1.));

    // Dead reckoning along the leg, not target pose or braking evidence.
    const auto stamp = port.now.wall - ms;
    Sample sample{mono-ms, static_cast<uint32_t>(mono/ms), stamp, stamp, stamp,
                  {}, {}, distance, 0., angle};
    for (size_t i = 0; i < 2; ++i) {
      const double speed = linear + (i ? .1435 : -.1435)*angular;
      ticks[i] += dt*speed*4096/(2*std::acos(-1.)*.033);
      sample.ticks[i] = std::lround(ticks[i]);
      sample.velocity[i] = std::lround(speed/(.229*.0034557519189487725));
    }
    Input in;
    in.sources = binding;
    in.publishers = 1;
    in.active = !revoke;
    in.unique_sensors = in.watchdog_ok = in.interlocks_ok = in.clearance_ok = true;
    in.localized = in.board_ok = in.torque_on = in.buttons_clear = in.telemetry_ok = true;
    in.voltage_cv = 1200;
    in.sample = sample;
    in.scan = Scan{stamp, true, 0};
    if (revoke) driver.revoke();
    else {
      in.plan = PlanSample{binding.goal, plan.plan_id, plan.revision, mono-ms, remaining};
      in.command = Twist{binding.goal, binding.sender, binding.navigator, stamp, v, w};
      if (approve) in.manual = Approval{binding.goal, mono-ms, plan.plan_id};
    }
    driver.poll(port, [&]{return in;}, [&]{return port.now;});
  }

  void tick(int index, double remaining, double v, double w, bool revoke) {
    const auto mono = (5000 + index*50LL)*ms;
    // Exercise the local one-shot approval and post-approval zero in two
    // distinct virtual writes. Never synthesize approval in the driver.
    if (!revoke && (v || w) && driver.state() == State::locked) {
      poll(mono-20*ms, remaining, 0, 0, true, false);
      poll(mono-10*ms, remaining, 0, 0, false, false);
    }
    poll(mono, remaining, v, w, false, revoke);
  }
};

int run(char ** argv) {
  const auto goal = uuid(argv[2]);
  Binding binding{goal, Gid(16, 'v'),
      {Gid(16, 'r'), Gid(16, 'j'), Gid(16, 'i'), Gid(16, 'o')}, Gid(16, 'l'), bytes(argv[3])};
  size_t length = 0;
  const double planned_m = std::stod(argv[6], &length);
  LegPlan plan{goal, uuid(argv[4]), argv[5], planned_m};
  if (length != std::strlen(argv[6]) || !estimate_leg(plan)) return 2;
  Replay leg(binding, plan);
  std::cout << std::setprecision(17);
  std::string line;
  for (int i = 1; std::getline(std::cin, line); ++i) {
    if (line.size() > 256 || i > 10000) return 2;
    std::istringstream fields(line);
    std::string op, extra;
    double remaining = 0, v = 0, w = 0;
    if (!(fields >> op) || (op != "revoke" && (op != "tick" ||
        !(fields >> remaining >> v >> w))) || (fields >> extra)) return 2;
    leg.tick(i, remaining, v, w, op == "revoke");
    const auto r = leg.driver.stop_report(leg.port.now);
    const auto state = r.state == StopState::confirmed ? "confirmed" :
                       r.state == StopState::pending ? "pending" : "fault";
    std::cout << "{\"motion_authorized\":false,\"goal_id\":\"" << argv[2]
              << "\",\"status_gid\":\"" << argv[3] << "\",\"plan_id\":\"" << argv[4]
              << "\",\"revision\":\"" << plan.revision << "\",\"state\":\"" << state
              << "\",\"tick\":" << i << ",\"reason\":" << static_cast<int>(leg.driver.reason())
              << ",\"zero_ack_at\":" << r.zero_ack_at << ",\"last_read_at\":" << r.last_read_at
              << ",\"checked_at\":" << r.checked_at << ",\"elapsed_s\":" << (i-1)*.05
              << ",\"linear_cm_s\":" << leg.port.held.linear
              << ",\"angular_centirad_s\":" << leg.port.held.angular
              << ",\"distance_m\":" << leg.distance << "}" << std::endl;
  }
  return std::cin.eof() && leg.driver.stop_report(leg.port.now).state == StopState::confirmed
      ? 0 : 1;
}
}  // namespace

int main(int argc, char ** argv) {
  if (argc != 7 || std::string(argv[1]) != "--leg") return 2;
  try {return run(argv);}
  catch (const std::exception &) {return 2;}
}
