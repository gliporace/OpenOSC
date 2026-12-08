#pragma once
#include <atomic>
#include <cstdint>

namespace openosc::scope {
// Every captured edge of CH1, in order, from the input capture interrupt to the foreground
// (PulseCounters::stream; the wow and flutter meter reads it). A stamp's lowest bit is its slope
// (Falling set, a rising edge's clear: the timer's lowest bit given up, a few ns). One producer, push() in the interrupt
// (integer loads, compares and stores only), one consumer, the foreground's drain(); single core, so a
// compiler fence orders the stamp's store before the index that publishes it.
// - Full: the newest stamp is dropped and counted. The consumer sees the gap as a long period.
// - The storm guard: FastLimit gaps in a row shorter than the fast gap trip it; push() then returns false
//   and the caller disables the interrupt until the foreground re-arms it.
// arm() and rearm() run with the interrupt off or masked.
class EdgeStream {
public:
    static constexpr uint32_t Capacity=512; // A power of two: 0.16 s of a 3150 Hz tone (the analysis slot holds it).
    static constexpr uint32_t FastLimit=1000;
    static constexpr uint32_t Falling=1;
    static constexpr bool rising(uint32_t stamp) { return !(stamp&Falling); }
    static constexpr uint32_t mark(uint32_t stamp,bool rising) { return rising ? stamp&~Falling : stamp|Falling; }
    static_assert((Capacity&(Capacity-1))==0,"Capacity is a power of two");

    void arm(uint32_t fastTicks) { fastTicks_=fastTicks; total_=rises_=dropped_=0; rearm(); }
    void rearm() { head_=tail_=0; fast_=0; first_=true; tripped_=false; }

    // Interrupt side.
    bool push(uint32_t stamp) {
        ++total_; rises_+=rising(stamp);
        const uint32_t gap=stamp-last_;
        const bool fast=!first_ && gap<fastTicks_;
        first_=false; last_=stamp;
        if (!fast) fast_=0;
        else if (++fast_>=FastLimit) { tripped_=true; return false; }
        const uint32_t head=head_;
        if (head-tail_>=Capacity) { ++dropped_; return true; }
        buffer_[head&(Capacity-1)]=stamp;
        std::atomic_signal_fence(std::memory_order_release);
        head_=head+1;
        return true;
    }

    // Foreground side: up to `maximum` stamps, oldest first.
    uint32_t drain(uint32_t *out,uint32_t maximum) {
        const uint32_t head=head_;
        std::atomic_signal_fence(std::memory_order_acquire);
        uint32_t tail=tail_, n=0;
        while (tail!=head && n<maximum) out[n++]=buffer_[(tail++)&(Capacity-1)];
        std::atomic_signal_fence(std::memory_order_release);
        tail_=tail;
        return n;
    }
    uint32_t pending() const { return head_-tail_; }
    bool tripped() const { return tripped_; }
    uint32_t total() const { return total_; }     // Every edge since arm(), dropped ones too.
    uint32_t rises() const { return rises_; }     // Of them rising.
    uint32_t dropped() const { return dropped_; } // Lost to a full buffer since arm().

private:
    uint32_t buffer_[Capacity];
    volatile uint32_t head_=0,tail_=0;
    volatile uint32_t total_=0,rises_=0,dropped_=0;
    uint32_t last_=0,fast_=0,fastTicks_=0;
    bool first_=true;
    volatile bool tripped_=false;
};
} // namespace openosc::scope
