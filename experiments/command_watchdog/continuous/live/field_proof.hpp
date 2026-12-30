#pragma once
#include "nav_owner.hpp"
#include <unistd.h>

namespace moveit_guard::continuous {
// Both anonymous channels must come from the same co-located supervisor.
// No ROS topic, URL or file can confer an approval.
inline void require_parent(int fd) {
  int type=0, family=0;
  socklen_t len=sizeof(int);
  ucred peer{};
  socklen_t size=sizeof(peer);
  if (getsockopt(fd,SOL_SOCKET,SO_TYPE,&type,&len) || type!=SOCK_SEQPACKET ||
      getsockopt(fd,SOL_SOCKET,SO_DOMAIN,&family,&len) || family!=AF_UNIX ||
      getsockopt(fd,SOL_SOCKET,SO_PEERCRED,&peer,&size) || size!=sizeof(peer) ||
      peer.pid!=getppid() || peer.uid!=geteuid())
    throw std::invalid_argument("expected inherited supervisor socket");
}

inline Goal field_uuid(const std::string & hex) {
  if (hex.size()!=32 || hex.find_first_not_of("0123456789abcdef")!=std::string::npos)
    throw std::invalid_argument("invalid UUID");
  Goal id{};
  for (size_t i=0;i<id.size();++i) id[i]=std::stoi(hex.substr(2*i,2),nullptr,16);
  if (id==Goal{}) throw std::invalid_argument("zero UUID");
  return id;
}

inline std::string packet(int fd,int flags=0) {
  char bytes[512];
  auto n=recv(fd,bytes,sizeof(bytes),MSG_TRUNC|MSG_DONTWAIT|flags);
  if (n<=0 || n>ssize_t(sizeof(bytes))) throw std::invalid_argument("missing local evidence");
  return std::string(bytes,n);
}

// Peek only. serve_leg independently compares all fields with the graph,
// estimate and the proof channel before acknowledging the bind.
inline LegPlan reservation(int fd) {
  std::istringstream request(packet(fd,MSG_PEEK));
  std::string op,mode,goal,status,plan;
  LegPlan leg;
  if (!(request>>op>>mode>>goal>>status>>plan>>leg.revision>>leg.planned_m) ||
      op!="bind" || mode!="REAL" || goal==plan)
    throw std::invalid_argument("expected REAL reservation");
  leg.goal_id=field_uuid(goal);
  leg.plan_id=field_uuid(plan);
  if (!estimate_leg(leg)) throw std::invalid_argument("invalid budget");
  return leg;
}

class FieldProof {
  int fd_;
  const LegPlan leg_;
  const bool f75_, onboard_;
  FieldTimes last_{};
  std::string last_phase_;
  uint64_t last_seq_=0;
  bool approved_=false;
public:
  FieldProof(int fd,const LegPlan & leg,bool f75=false,bool onboard=false)
      :fd_(fd),leg_(leg),f75_(f75),onboard_(onboard) {
    if (onboard_ && !f75_) throw std::invalid_argument("onboard requires F75");
  }
  FieldEvidence take(const std::string & phase,uint64_t seq) {
    std::istringstream input(packet(fd_));
    std::string op,goal,plan,event;
    uint64_t number{};
    int64_t stamp{},grant{},decision{},lifecycle{};
    const auto now=local_time().mono;
    if (!(input>>op>>goal>>plan>>event>>number>>stamp>>grant) ||
        (f75_ && (input.peek()!=' ' || !(input>>decision))) ||
        (onboard_ && (input.peek()!=' ' || !(input>>lifecycle) || lifecycle<=0)) ||
        !input.eof() ||
        op!="proof" || event!=phase || number!=seq ||
        field_uuid(goal)!=leg_.goal_id || field_uuid(plan)!=leg_.plan_id ||
        stamp<last_.source_ns ||
        (grant && (approved_ || phase!="tick" || seq<=1 || grant<1 ||
                    grant>now || now-grant>=100000000)))
      throw std::invalid_argument("expired or mismatched field evidence");
    FieldEvidence value;
    // The sender only emits an all-of attestation after restrictive sensor,
    // clock, localization, brake, visibility, supervision and map checks.
    value.view={leg_.goal_id,leg_.plan_id,stamp,true};
    if (f75_) {
      value.view.decision_ns=decision;
      value.view.lifecycle_ns=lifecycle;
      const FieldTimes times{stamp,decision,lifecycle};
      // These two control packets may share an existing observation. Neither
      // may change its oldest source while reusing the wheel decision.
      const bool shared=(phase=="preflight" && seq==1 && last_phase_=="bind" && !last_seq_) ||
                        (phase=="release" && last_phase_=="stop" && last_seq_==seq);
      if (!times.follows(last_) && !(shared && times.same(last_)))
        throw std::invalid_argument("repeated or reversed field decision");
    }
    if (!value.view.current(now)) throw std::invalid_argument("expired field evidence");
    last_={stamp,decision,lifecycle};
    last_phase_=phase;
    last_seq_=seq;
    value.localized=value.interlocks=value.watchdog=true;
    value.active=phase=="tick";
    if (grant) {
      approved_=true;
      value.grant=Approval{leg_.goal_id,grant,leg_.plan_id};
    }
    return value;
  }
};
} // namespace moveit_guard::continuous
