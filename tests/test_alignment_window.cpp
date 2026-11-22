#include "navbridge/navigation.hpp"
#include <cassert>
#include <iostream>
using namespace navbridge;
static void advance(Header &h) { ++h.sequence; h.capture_ns+=50000000; h.sensor_ns+=50000000; h.sent_ns=h.capture_ns+10000000; }
int main() {
    Pose out;
    // Initial alignment needs a continuous valid window. Invalid status
    // messages cannot leave samples behind to be accumulated across outages.
    Navigation fragmented;
    fragmented.limits.window_s=1; fragmented.limits.min_samples=10;
    Reference local;
    local.disarmed=local.source2=local.origin_ready=local.indoor_allowed=true;
    assert(fragmented.request_indoor(local,0));
    Pose stationary; stationary.state=State::Healthy; stationary.quality=60;
    Header stamp; stamp.session=42; stamp.sensor_ns=stamp.capture_ns=10000000000ULL;
    for (int j=0;j<240;++j) {
        const bool valid=j%6==0;
        stamp.flags=valid?15:7;
        stationary.state=valid?State::Healthy:State::Degraded;
        stationary.quality=valid?60:0;
        advance(stamp);
        assert(!fragmented.process(stamp,stationary,stamp.sent_ns,local,out));
        assert(!fragmented.aligned);
    }
    stationary.state=State::Healthy; stationary.quality=60; stamp.flags=15;
    for (int j=0;j<30;++j) {advance(stamp);fragmented.process(stamp,stationary,stamp.sent_ns,local,out);}
    assert(fragmented.aligned);
    std::cout << "PASS: initial alignment requires a continuous valid window; subsequent healthy initialization succeeds\n";
}
