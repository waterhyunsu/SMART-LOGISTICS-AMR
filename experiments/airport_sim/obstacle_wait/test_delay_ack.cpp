// Test-only preload for the SIM behavior_server. Delay exactly the /backup
// goal-acceptance response; cancellation, status and result remain unmodified.
#include <rcl/service.h>
#include <dlfcn.h>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>

extern "C" rcl_ret_t rcl_send_response(
  const rcl_service_t* service, rmw_request_id_t* id, void* response) {
  static const auto real_send = reinterpret_cast<decltype(&rcl_send_response)>(
    dlsym(RTLD_NEXT, "rcl_send_response"));
  if (!real_send) std::abort();
  const auto name = rcl_service_get_service_name(service);
  if (name && std::strcmp(name, "/backup/_action/send_goal") == 0) {
    std::fprintf(stderr, "AIRPORT_TEST_BACKUP_ACK_DELAY_MS 250\n");
    std::this_thread::sleep_for(std::chrono::milliseconds(250));
  }
  return real_send(service, id, response);
}
