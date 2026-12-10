#pragma once

#include <cstdint>
#include <deque>
#include <stdexcept>
#include <utility>

// Callers hold the readiness mutex when updating or checking a stream's window.
struct CaptureClock {
    std::deque<std::pair<uint64_t,uint64_t>> recent;
    bool stable=false;
    uint64_t latest=0;

    void invalid(bool acknowledged,const char* reason) {
        recent.clear();
        stable=false;
        latest=0;
        if(acknowledged)throw std::runtime_error(reason);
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
