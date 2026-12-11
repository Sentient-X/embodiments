#pragma once

#include <cstdint>
#include <deque>
#include <stdexcept>
#include <utility>

// librealsense's global timestamp is the device clock regressed onto the host's wall clock.
// It may lead the host sample by the regression's own uncertainty and no more. This is
// sx_realsense::clock::MAX_GLOBAL_TIME_LEAD; tests/native60_clock.rs holds the two equal.
constexpr uint64_t MAX_GLOBAL_TIME_LEAD_NS=10000000ULL;

// Each imager's frames wait in a queue this deep before its journal reads the host clock.
constexpr unsigned QUEUE_FRAMES=32;
constexpr uint64_t NOMINAL_PERIOD_NS=1000000000ULL/60;
// USB transfer and SDK processing before a frame reaches the queue.
constexpr uint64_t TRANSPORT_ALLOWANCE_NS=100000000ULL;
// The oldest an exposure can honestly be when read: behind a full queue, plus transport.
constexpr uint64_t MAX_EXPOSURE_AGE_NS=(QUEUE_FRAMES+1)*NOMINAL_PERIOD_NS+TRANSPORT_ALLOWANCE_NS;

// The age of an exposure stamped `exposure_ns` (global time) at the host wall-clock sample
// `wall_ns`, or false when it cannot be an exposure seen at that sample. A lead within the
// regression's uncertainty is age zero, as sx_realsense::clock::captured_at treats it.
inline bool exposure_age(uint64_t wall_ns,uint64_t exposure_ns,uint64_t& age) {
    if(exposure_ns>wall_ns){
        if(exposure_ns-wall_ns>MAX_GLOBAL_TIME_LEAD_NS)return false;
        age=0;
        return true;
    }
    age=wall_ns-exposure_ns;
    return age<=MAX_EXPOSURE_AGE_NS;
}

// Callers hold the readiness mutex when updating or checking a stream's window.
struct CaptureClock {
    std::deque<std::pair<uint64_t,uint64_t>> recent;
    bool stable=false;
    uint64_t latest=0;
    // Sequence breaks journaled after readiness, and the frames they skipped. Every break is
    // counted; the summary the recorder writes at stop reports them.
    uint64_t gaps=0;
    uint64_t missing=0;
    bool have_sequence=false;
    uint64_t last_sequence=0;

    void invalid(bool acknowledged,const char* reason) {
        recent.clear();
        stable=false;
        latest=0;
        if(acknowledged)throw std::runtime_error(reason);
    }

    void sequence(uint64_t sequence,bool acknowledged) {
        if(acknowledged && have_sequence && sequence!=last_sequence+1){
            ++gaps;
            if(sequence>last_sequence+1)missing+=sequence-last_sequence-1;
        }
        have_sequence=true;
        last_sequence=sequence;
    }

    void add(uint64_t sequence,uint64_t tick,uint64_t received,double lo,double hi) {
        if(!recent.empty() && (sequence!=recent.back().first+1 || tick<=recent.back().second
                              || tick-recent.back().second>25000000ULL))recent.clear();
        recent.emplace_back(sequence,tick);
        if(recent.size()>61)recent.pop_front();
        const double fps=recent.size()==61 ? 60e9/(tick-recent.front().second) : 0.0;
        latest=received;
        stable=fps>=lo && fps<=hi;
    }

    bool ready_at(uint64_t now) const {
        return stable && now>=latest && now-latest<50000000ULL;
    }
};
