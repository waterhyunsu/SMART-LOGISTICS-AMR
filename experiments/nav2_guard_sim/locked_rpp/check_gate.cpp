// In-memory callbacks only. No DDS graph, controller server or device.
#include "gate.hpp"
#include <nav2_core/controller.hpp>
#include <pluginlib/class_loader.hpp>
#include <stdexcept>

using namespace moveit_field;

void expect(bool value) {
  if (!value) throw std::runtime_error("unexpected gate state");
}

Status row(uint8_t id, int8_t state = Status::STATUS_EXECUTING) {
  Status s;
  s.goal_info.goal_id.uuid[0] = id;
  s.status = state;
  return s;
}

int main(int argc, char **) {
  const auto one = row(1).goal_info.goal_id;
  Gate g;
  g.status({});
  g.status({row(1, Status::STATUS_ACCEPTED)});
  expect(!g.run(10));
  g.status({row(1)});
  expect(!g.run(20));
  g.ready(one, 25, 26);
  expect(g.run(30));
  g.status({row(1)});
  expect(g.run(40));
  for (auto end : {Status::STATUS_CANCELING, Status::STATUS_CANCELED,
                   Status::STATUS_SUCCEEDED, Status::STATUS_ABORTED, Status::STATUS_UNKNOWN,
                   Status::STATUS_ACCEPTED}) {
    auto test = g;
    test.status({row(1, end)});
    test.status({row(1)});
    expect(!test.run(50));
  }
  for (auto rows : {Rows{}, Rows{row(0)}, Rows{row(2)}, Rows{row(1), row(2)},
                    Rows{row(1), row(1)}}) {
    auto test = g;
    test.status(rows);
    expect(!test.run(50));
  }
  g.ready(one, 41, 42);
  expect(!g.run(50));
  for (int mode=0; mode<7; ++mode) {
    Gate test;
    if (mode==0) test.ready(one, 10, 11);
    test.status({row(1)});
    if (mode==1) test.ready(one, 15, 16);
    expect(!test.run(20));
    if (mode==2) test.ready(row(2).goal_info.goal_id, 25, 26);
    if (mode==3) test.ready(one, 19, 26);
    if (mode==4) test.ready(one, 27, 26);
    if (mode==5) test.ready(one, 25, 180000025);
    if (mode==6) test.close();
    test.ready(one, 30, 31);
    expect(!test.run(32));
  }
  Gate wait;
  wait.status({row(1)});
  expect(!wait.run(1) && !wait.run(10000000000LL));
  if (argc > 1) {
    pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core", "nav2_core::Controller");
    auto plugin = loader.createSharedInstance("moveit_field::LockedRPP");
    expect(plugin->cancel());
  }
}
