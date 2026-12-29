// Compile the real SDK specialization without providing any launch or arm path.
#include "nav_owner.hpp"
#include "turtlebot3_node/dynamixel_sdk_wrapper.hpp"
namespace moveit_guard::continuous {
using Driver=robotis::turtlebot3::DynamixelSDKWrapper;
template bool serve_live_leg<Driver,NavOwner>(
    int,Driver &,const Binding &,const LegPlan &,Intake &,NavOwner &,const std::string &,FieldCheck,
    std::function<void(const Goal &)>);
}
