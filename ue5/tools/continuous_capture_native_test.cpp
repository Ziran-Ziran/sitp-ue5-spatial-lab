#include "../GSVSLAM/Source/GSVSLAM/ContinuousSlamCore.h"
#include "../GSVSLAM/Source/GSVSLAM/ContinuousSlamWindowsHash.h"
#include <cassert>
#include <limits>
#include <iostream>
#include <iomanip>
#include <string>
#include <vector>
#ifdef NDEBUG
#error Native capture controls require active assertions
#endif
static std::string HashText(const void* data,std::size_t size) {
    unsigned char hash[32];
    assert(ContinuousSlam::WindowsSHA256(data,size,hash));
    const char* digits="0123456789abcdef"; std::string result;
    for(auto byte:hash) { result+=digits[byte>>4]; result+=digits[byte&15]; }
    return result;
}
int main(int argc,char** argv) {
    if(argc==2 && std::string(argv[1])=="--hash-crosscheck") {
        std::vector<unsigned char> data(1048699);
        for(std::size_t i=0;i<data.size();++i) data[i]=static_cast<unsigned char>((i*31+7)%256);
        std::cout << HashText(data.data(),data.size()) << '\n'; return 0;
    }
    assert(HashText(nullptr,0)=="e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
    assert(HashText("abc",3)=="ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
    using namespace ContinuousSlam;
    assert(DepthMillimetres(1.25)==13);
    assert(DepthMillimetres(3000)==30000);
    assert(DepthMillimetres(3000.01)==0);
    assert(DepthMillimetres(-1)==0);
    assert(DepthMillimetres(std::numeric_limits<double>::infinity())==0);
    assert(DepthMillimetres(std::numeric_limits<double>::quiet_NaN())==0);
    AttemptClock c(4,10);
    assert(c.Due(50)); assert(c.Begin(50,2)); assert(c.End(50.02));
    assert(!c.Due(50.05));
    // Slow readback skips no invented slots; the second trigger is really 51.3.
    assert(c.Begin(51.3,2.4)); assert(c.Sensor==51.3); assert(c.Slot==1);
    assert(!c.End(51.2)); assert(c.End(51.31));
    assert(!c.Begin(51.32,2.4)); // unchanged simulation cannot produce a fake frame
    assert(c.Begin(51.5,2.5)); assert(c.End(51.6));
    assert(c.Begin(51.7,2.7)); assert(c.End(51.71));
    assert(c.Complete()); assert(!c.Begin(52,3));
    const double r[]={1,0,0,0,1,0,0,0,1}, t[]={100,200,300};
    double pose[16]; CameraToCV(r,t,pose);
    assert(pose[0]==1 && pose[5]==1 && pose[10]==1 && pose[15]==1);
    assert(pose[3]==2 && pose[7]==-3 && pose[11]==1);
    std::cout << "continuous_capture_native: SHA256 vectors, depth, actual clock, prefix, basis controls passed\n";
}
