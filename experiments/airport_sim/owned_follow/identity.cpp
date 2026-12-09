// Airport SIM only. Record each controller goal at its issuing BT client.
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>

#include <behaviortree_cpp/bt_factory.h>
#include <nav2_behavior_tree/plugins/action/follow_path_action.hpp>

namespace
{
using Follow = nav2_msgs::action::FollowPath;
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

class TrackedClient : public rclcpp_action::Client<Follow>
{
public:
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

    using Request = Follow::Impl::SendGoalService::Request;
    const auto request = std::static_pointer_cast<Request>(opaque);
    constexpr char digits[] = "0123456789abcdef";
    std::string child;
    for (auto byte : request->goal_id.uuid) {
      child += digits[byte >> 4];
      child += digits[byte & 15];
    }

    const int fd = open((directory / child).c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0600);
    if (fd < 0) {
      throw std::runtime_error("Could not reserve FollowPath UUID");
    }
    close(fd);
    Client::send_goal_request(opaque, callback);
    std::fprintf(stderr, "MOVEIT_BT_SEND %s %s\n", parent.c_str(), child.c_str());
  }
};

class OwnedFollow : public nav2_behavior_tree::FollowPathAction
{
public:
  OwnedFollow(const std::string & tag, const BT::NodeConfiguration & config)
  : FollowPathAction(tag, "follow_path", config)
  {
    const auto parent = getInput<std::string>("parent_uuid").value();
    if (parent.size() != 32 || parent.find_first_not_of("0123456789abcdef") != std::string::npos) {
      throw std::runtime_error("Invalid SIM parent goal UUID");
    }
    auto client = std::make_shared<TrackedClient>(
      node_->get_node_base_interface(), node_->get_node_graph_interface(),
      node_->get_node_logging_interface(), action_name_, rcl_action_client_get_default_options());
    client->parent = parent;
    if (!client->wait_for_action_server(wait_for_service_timeout_)) {
      throw std::runtime_error("FollowPath unavailable");
    }
    node_->get_node_waitables_interface()->add_waitable(client, callback_group_);
    action_client_ = client;
  }

  ~OwnedFollow() override
  {
    node_->get_node_waitables_interface()->remove_waitable(action_client_, callback_group_);
  }

  BT::NodeStatus tick() override
  {
    try {
      return FollowPathAction::tick();
    } catch (const ClosedParent &) {
      return BT::NodeStatus::FAILURE;
    }
  }

  static BT::PortsList providedPorts()
  {
    auto ports = FollowPathAction::providedPorts();
    ports.insert(BT::InputPort<std::string>("parent_uuid"));
    return ports;
  }
};
}  // namespace

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<OwnedFollow>("MoveitOwnedFollow");
}
