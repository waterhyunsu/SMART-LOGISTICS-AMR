#pragma once
#include "intake.hpp"

namespace moveit_guard::continuous {
// All dependencies are provided in-process by the exclusive owner. It must
// publish the current SDK reading with its original timestamp, service the
// serialized executor, and provide the independently approved goal evidence.
// No mode switch, port opening, automatic approval or recovery here.
template<class SDK, class Owner>
bool serve_live_leg(int fd, SDK & sdk, const Binding & binding,
                    const LegPlan & plan, Intake & intake, Owner & owner, const std::string & mode="REAL", FieldCheck verify = {},
                   std::function<void(const Goal &)> on_ready = {}) {
  if (mode == "REAL" && !verify) return false;
  return serve_sdk_leg(fd,mode,sdk,binding,plan,
    [&](ros_input::NavFrame & receiver, const ros_input::BoardRead & read,
        uint64_t seq, bool stopping) {
      auto meta=owner.collect(read,seq,stopping,receiver);
      if (meta.manual) throw std::invalid_argument("unexpected embedded approval");
      const auto proof=owner.clearance();
      const auto now=local_time();
      if (proof.goal!=binding.goal || proof.plan_id!=plan.plan_id ||
          !proof.current(now.mono) || !proof.covered)
        throw std::invalid_argument("missing independent visibility");
      if (proof.decision_ns)
        meta.field=FieldTimes{proof.observed_ns,*proof.decision_ns,proof.lifecycle_ns};
      auto input=intake.join(receiver,read,std::move(meta),proof.covered,stopping);
      if (!stopping) input.manual=owner.take_local_approval();
      return input;
    }, std::move(verify),std::move(on_ready));
}
}  // namespace moveit_guard::continuous
