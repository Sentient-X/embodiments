#include "capture_clock.hpp"
#include <cassert>

#ifdef NDEBUG
#error "build this test without NDEBUG: it checks with assert"
#endif

static void exposure_ages() {
    uint64_t age=7;
    const uint64_t wall=1760000000000000000ULL;
    assert(exposure_age(wall,wall-21500000,age) && age==21500000);
    // A lead within the regression's uncertainty is age zero, as in sx_realsense::clock.
    assert(exposure_age(wall,wall+MAX_GLOBAL_TIME_LEAD_NS,age) && age==0);
    assert(!exposure_age(wall,wall+MAX_GLOBAL_TIME_LEAD_NS+1,age));
    // A frame read from the back of a full queue is still an honest exposure.
    assert(exposure_age(wall,wall-QUEUE_FRAMES*NOMINAL_PERIOD_NS,age));
    assert(MAX_EXPOSURE_AGE_NS>QUEUE_FRAMES*NOMINAL_PERIOD_NS);
    assert(!exposure_age(wall,wall-MAX_EXPOSURE_AGE_NS-1,age));
}

static void gaps_after_readiness() {
    CaptureClock clock;
    clock.sequence(1,false);
    clock.sequence(5,false);
    assert(clock.gaps==0 && clock.missing==0);
    clock.sequence(6,true);
    clock.sequence(9,true);
    clock.sequence(10,true);
    clock.sequence(12,true);
    assert(clock.gaps==2 && clock.missing==3);
    // A reset counts as a break with nothing known missing.
    clock.sequence(0,true);
    assert(clock.gaps==3 && clock.missing==3);
}

int main(){
    exposure_ages();
    gaps_after_readiness();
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
