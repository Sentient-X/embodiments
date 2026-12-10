#include "capture_clock.hpp"
#include <cassert>

int main(){
    CaptureClock clock;
    uint64_t stamp=10000000000ULL;
    auto add=[&](uint64_t seq) {
        stamp+=16800000;
        clock.add(seq,stamp,stamp,59.4,60.6);
    };
    for(unsigned n=0;n<=17;++n)add(n);
    add(0);
    assert(clock.recent.size()==1 && !clock.ready_at(stamp));
    clock.invalid(false,"exposure clock outside host interval");
    assert(clock.recent.empty());
    for(unsigned n=1;n<=60;++n)add(n);
    assert(!clock.ready_at(stamp));
    add(61);
    assert(clock.ready_at(stamp) && !clock.ready_at(stamp+50000000));
    clock.invalid(false,"lost global exposure clock");
    assert(!clock.ready_at(stamp));
    for(unsigned n=0;n<=60;++n)add(n);
    assert(clock.ready_at(stamp));
    try {clock.invalid(true,"exposure clock outside host interval");}
    catch(const std::runtime_error&) {return 0;}
    return 1;
}
