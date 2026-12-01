#pragma once
// Fixed, engine-independent research routes. t is observed simulation time,
// never a frame number. Geometry and formulas are predeclared in S1c protocol.
#include <cmath>
#include <cstring>
namespace ContinuousSlam {
enum class ResearchRoute { DevLoop, TestLoop, TestNoLoop };
struct RoutePose { double X=0,Y=0,Z=0,Yaw=0; };
inline bool ParseResearchRoute(const char* Name,ResearchRoute& Route) {
    if (!Name) return false;
    if (std::strcmp(Name,"dev-loop")==0) Route=ResearchRoute::DevLoop;
    else if (std::strcmp(Name,"test-loop")==0) Route=ResearchRoute::TestLoop;
    else if (std::strcmp(Name,"test-no-loop")==0) Route=ResearchRoute::TestNoLoop;
    else return false;
    return true;
}
inline bool ResearchPose(ResearchRoute Route,double Seconds,RoutePose& Pose) {
    if (!std::isfinite(Seconds) || Seconds<0 || Seconds>120) return false;
    constexpr double Pi=3.1415926535897932384626433832795;
    const double Theta=2*Pi*Seconds/30;
    switch(Route) {
    case ResearchRoute::DevLoop:
        Pose={0,110*std::sin(Theta),150+45*std::cos(Theta),0}; break;
    case ResearchRoute::TestLoop:
        Pose={25*std::sin(Theta),95*std::cos(Theta),150+35*std::sin(2*Theta),10*std::sin(Theta)}; break;
    case ResearchRoute::TestNoLoop:
        Pose={20*std::sin(Pi*Seconds/30),-140+10*Seconds,150+35*std::sin(Pi*Seconds/30),0}; break;
    default: return false;
    }
    return true;
}
}
