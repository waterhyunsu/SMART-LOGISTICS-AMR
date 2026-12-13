// Airport SIM only. Record each controller goal at its issuing BT client.
#include "../obstacle_wait/guarded_backup_client.hpp"
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>

#include <behaviortree_cpp/bt_factory.h>
#include <nav2_behavior_tree/plugins/action/back_up_action.hpp>
#include <nav2_behavior_tree/plugins/action/follow_path_action.hpp>
#include <nav2_behavior_tree/plugins/action/spin_action.hpp>

namespace
{
struct FollowBinding {
  using Action = nav2_msgs::action::FollowPath;
  using Node = nav2_behavior_tree::FollowPathAction;
  static constexpr const char * name = "follow_path";
};
struct SpinBinding {
  using Action = nav2_msgs::action::Spin;
  using Node = nav2_behavior_tree::SpinAction;
  static constexpr const char * name = "spin";
};
struct BackupBinding {
  using Action = nav2_msgs::action::BackUp;
  using Node = nav2_behavior_tree::BackUpAction;
  static constexpr const char * name = "backup";
};
struct ClosedParent {};

class ParentLock
{
public:
  explicit ParentLock(const std::filesystem::path & directory)
  : fd_(open((directory / "lock").c_str(), O_RDWR | O_CLOEXEC))
  {
    if (fd_ < 0) {
      throw std::runtime_error("Missing SIM parent lock");
    }
    if (flock(fd_, LOCK_EX) != 0) {
      close(fd_);
      throw std::runtime_error("Could not lock SIM parent");
    }
  }

  ParentLock(const ParentLock &) = delete;
  ParentLock & operator=(const ParentLock &) = delete;
  ~ParentLock() { close(fd_); }

private:
  int fd_;
};

template<typename Binding>
class TrackedClient : public rclcpp_action::Client<typename Binding::Action>
{
public:
  using Client = rclcpp_action::Client<typename Binding::Action>;
  using ResponseCallback = typename Client::ResponseCallback;
  using Client::Client;
  std::string parent;

protected:
  void send_goal_request(std::shared_ptr<void> opaque, ResponseCallback callback) override
  {
    const char * root = std::getenv("MOVEIT_SIM_LEDGER");
    if (!root) {
      throw std::runtime_error("Missing SIM ledger");
    }
    const auto directory = std::filesystem::path(root) / parent;
    // Seal and reserve share a lock through the send, closing the late-send race.
    ParentLock lock(directory);
    if (std::filesystem::exists(directory / "closed")) {
      std::fprintf(stderr, "MOVEIT_BT_BLOCK %s\n", parent.c_str());
      throw ClosedParent{};
    }

    using Request = typename Binding::Action::Impl::SendGoalService::Request;
    const auto request = std::static_pointer_cast<Request>(opaque);
    constexpr char digits[] = "0123456789abcdef";
    std::string child;
    for (auto byte : request->goal_id.uuid) {
      child += digits[byte >> 4];
      child += digits[byte & 15];
    }

    if constexpr (!std::is_same_v<Binding, FollowBinding>) {
      child = std::string(Binding::name) + "." + child;
    }
    const int fd = open((directory / child).c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0600);
    if (fd < 0) {
      throw std::runtime_error("Could not reserve SIM motion UUID");
    }
    close(fd);
    Client::send_goal_request(opaque, callback);
    std::fprintf(stderr, "MOVEIT_BT_SEND %s %s\n", parent.c_str(), child.c_str());
  }
};

template<typename Binding>
class OwnedMotion : public Binding::Node
{
public:
  using Base = typename Binding::Node;
  OwnedMotion(const std::string & tag, const BT::NodeConfiguration & config)
  : Base(tag, Binding::name, config)
  {
    const auto parent = this->template getInput<std::string>("parent_uuid").value();
    if (parent.size() != 32 || parent.find_first_not_of("0123456789abcdef") != std::string::npos) {
      throw std::runtime_error("Invalid SIM parent goal UUID");
    }
    if (this->action_name_ != Binding::name) {
      throw std::runtime_error("Owned SIM motion requires the configured airport action name");
    }
    auto client = std::make_shared<TrackedClient<Binding>>(
      this->node_->get_node_base_interface(), this->node_->get_node_graph_interface(),
      this->node_->get_node_logging_interface(), this->action_name_, rcl_action_client_get_default_options());
    client->parent = parent;
    if (!client->wait_for_action_server(this->wait_for_service_timeout_)) {
      throw std::runtime_error("SIM motion server unavailable");
    }
    this->node_->get_node_waitables_interface()->add_waitable(client, this->callback_group_);
    this->action_client_ = client;
  }

  ~OwnedMotion() override
  {
    this->node_->get_node_waitables_interface()->remove_waitable(this->action_client_, this->callback_group_);
  }

  BT::NodeStatus tick() override
  {
    try {
      return Base::tick();
    } catch (const ClosedParent &) {
      return BT::NodeStatus::FAILURE;
    }
  }

  static BT::PortsList providedPorts()
  {
    auto ports = Base::providedPorts();
    ports.insert(BT::InputPort<std::string>("parent_uuid"));
    return ports;
  }
};
}  // namespace

// The runner checks this before launching Nav2. Version 1 registers the three
// airport motion nodes and writes action-qualified Spin and BackUp goal keys.
extern "C" int moveit_airport_motion_abi()
{
  return 1;
}

// Additional capability required only when combining the two opt-in profiles.
extern "C" int moveit_airport_guarded_backup_abi() { return 1; }

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<OwnedMotion<FollowBinding>>("MoveitOwnedFollow");
  factory.registerNodeType<OwnedMotion<SpinBinding>>("MoveitOwnedSpin");
  factory.registerNodeType<OwnedMotion<BackupBinding>>("MoveitOwnedBackUp");
  using OwnedGuardedBackup = airport_backup::GuardedClient<OwnedMotion<BackupBinding>>;
  factory.registerNodeType<OwnedGuardedBackup>("MoveitOwnedAirportGuardedBackUp");
}
