#pragma once
// Engine-independent arithmetic shared by the producer and an executable CPU test.
#include <cmath>
#include <cstdint>
namespace ContinuousSlam {
inline std::uint16_t DepthMillimetres(double cm) {
    return std::isfinite(cm) && cm>0 && cm<=3000
        ? static_cast<std::uint16_t>(std::floor(cm*10+.5)) : 0;
}
struct AttemptClock {
    int Expected, Finished=0, Slot=-1;
    double Period, Next=0, Sensor=0, Sim=0, Start=0, EndTime=0;
    bool Active=false;
    AttemptClock(int count, double hz): Expected(count), Period(1/hz) {}
    bool Complete() const { return Finished==Expected; }
    bool Due(double now) const { return !Active && !Complete() && now>=Next; }
    bool Begin(double now,double sim) {
        if (!std::isfinite(now) || !std::isfinite(sim) || now<0 || sim<0 || !Due(now)
            || (Finished && (now<=Sensor || now<EndTime || sim<=Sim))) return false;
        Slot=Finished; Start=Sensor=now; Sim=sim; Active=true;
        return true;
    }
    bool End(double end) {
        if (!Active || !std::isfinite(end) || end<Sensor) return false;
        EndTime=end; Next=Sensor+Period; ++Finished; Active=false; return true;
    }
};
inline void CameraToCV(const double* r,const double* t,double* pose) {
    const double b[3][3]={{0,1,0},{0,0,-1},{1,0,0}};
    for(int i=0;i<16;++i) pose[i]=0;
    pose[15]=1;
    for(int i=0;i<3;++i) {
        for(int j=0;j<3;++j)
            for(int k=0;k<3;++k)
                for(int l=0;l<3;++l) pose[4*i+j]+=b[i][k]*r[3*k+l]*b[j][l];
        for(int k=0;k<3;++k) pose[4*i+3]+=b[i][k]*t[k]/100;
    }
}
}
