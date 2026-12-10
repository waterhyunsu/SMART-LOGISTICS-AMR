// Optional Jazzy SIM diagnostic. Observe the Nav2 action goal handshake only.
#include <nav2_msgs/action/compute_path_to_pose.hpp>
#include <nav2_msgs/action/follow_path.hpp>
#include <rcl/client.h>
#include <rcl/service.h>
#include <rmw/rmw.h>
#include <dlfcn.h>
#include <chrono>
#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {
using Clock = std::chrono::steady_clock;

bool trace_follow() {
  static const bool follow = [] {
    const char * action = std::getenv("MOVEIT_SIM_ACK_ACTION");
    return action && std::strcmp(action, "follow_path") == 0;
  }();
  return follow;
}

bool traced_goal(const char * name) {
  return name && std::strcmp(name, trace_follow() ? "/follow_path/_action/send_goal" :
                           "/compute_path_to_pose/_action/send_goal") == 0;
}

template<typename Function>
Function next(const char * name) {
  auto fn = reinterpret_cast<Function>(dlsym(RTLD_NEXT, name));
  if (!fn) {
    std::fprintf(stderr, "plan_ack_probe: %s\n", dlerror());
    std::abort();
  }
  return fn;
}

void record(const char * event, const uint8_t * gid, int64_t seq,
            Clock::time_point stamp, rcl_ret_t rc, const void * request = nullptr) {
  char hex[2 * RMW_GID_STORAGE_SIZE + 1] = {};
  for (size_t i = 0; gid && i < RMW_GID_STORAGE_SIZE; ++i) {
    std::snprintf(hex + 2 * i, 3, "%02x", gid[i]);
  }
  char uuid[33] = {};
  if (request) {
    // The launch filter selects only Jazzy Nav2's C++ client and server.
    using Plan = nav2_msgs::action::ComputePathToPose::Impl::SendGoalService::Request;
    using Follow = nav2_msgs::action::FollowPath::Impl::SendGoalService::Request;
    const auto & bytes = trace_follow() ? static_cast<const Follow *>(request)->goal_id.uuid :
      static_cast<const Plan *>(request)->goal_id.uuid;
    for (size_t i = 0; i < bytes.size(); ++i) {
      std::snprintf(uuid + 2 * i, 3, "%02x", bytes[i]);
    }
  }
  const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(stamp.time_since_epoch());
  std::fprintf(stderr, "%s %s %s %" PRId64 " %" PRId64 " %d %s\n",
               trace_follow() ? "FOLLOW_ACK" : "PLAN_ACK", event, gid ? hex : "-", seq, static_cast<int64_t>(ns.count()), rc, request ? uuid : "-");
}

void record_client(const char * event, const rcl_client_t * client, int64_t seq,
                   Clock::time_point stamp, rcl_ret_t rc, const void * request = nullptr) {
  rmw_gid_t gid{};
  const bool known = rmw_get_gid_for_client(rcl_client_get_rmw_handle(client), &gid) == RMW_RET_OK;
  record(event, known ? gid.data : nullptr, seq, stamp, rc, request);
}
}  // namespace

extern "C" rcl_ret_t rcl_send_request(
  const rcl_client_t * client, const void * request, int64_t * seq) {
  static auto call = next<decltype(&rcl_send_request)>(__func__);
  const bool trace = client && traced_goal(rcl_client_get_service_name(client));
  if (!trace) return call(client, request, seq);
  const auto stamp = Clock::now();
  const auto rc = call(client, request, seq);
  const auto end = Clock::now();
  const int64_t sequence = rc == RCL_RET_OK ? *seq : -1;
  record_client("request_send", client, sequence, stamp, rc, request);
  record_client("request_return", client, sequence, end, rc);
  return rc;
}

extern "C" rcl_ret_t rcl_take_request(
  const rcl_service_t * service, rmw_request_id_t * id, void * request) {
  static auto call = next<decltype(&rcl_take_request)>(__func__);
  const auto rc = call(service, id, request);
  if (rc == RCL_RET_OK && traced_goal(rcl_service_get_service_name(service))) {
    record("request_take", id->writer_guid, id->sequence_number, Clock::now(), rc, request);
  }
  return rc;
}

extern "C" rcl_ret_t rcl_send_response(
  const rcl_service_t * service, rmw_request_id_t * id, void * response) {
  static auto call = next<decltype(&rcl_send_response)>(__func__);
  if (!service || !id || !traced_goal(rcl_service_get_service_name(service))) {
    return call(service, id, response);
  }
  const auto start = Clock::now();
  const auto rc = call(service, id, response);
  const auto end = Clock::now();
  record("reply_send", id->writer_guid, id->sequence_number, start, rc);
  record("reply_return", id->writer_guid, id->sequence_number, end, rc);
  return rc;
}

extern "C" rcl_ret_t rcl_take_response(
  const rcl_client_t * client, rmw_request_id_t * id, void * response) {
  static auto call = next<decltype(&rcl_take_response)>(__func__);
  const auto rc = call(client, id, response);
  if (rc == RCL_RET_OK && traced_goal(rcl_client_get_service_name(client))) {
    record_client("reply_take", client, id->sequence_number, Clock::now(), rc);
  }
  return rc;
}
