// CH1's edge stream (include/openosc/acquisition/edge_stream.hpp): order, wrap of its indices and of the
// timer, the full buffer, and the storm guard.
#include "openosc/acquisition/edge_stream.hpp"
#include <cstdint>
#include <unity.h>

using openosc::scope::EdgeStream;

namespace {
EdgeStream stream; // 2 KiB: not on the stack.
uint32_t out[EdgeStream::Capacity];
constexpr uint32_t Period=63492, Fast=10000; // A 3150 Hz tone at 200 MHz; a 20 kHz fast gap.
} // namespace

void setUp() { stream.arm(Fast); }
void tearDown() {}

void test_in_order_across_index_wrap() {
    uint32_t stamp=0xFFFF0000U, expected=stamp; // The timer wraps too.
    for (unsigned round=0;round<10;++round) {
        for (unsigned i=0;i<400;++i) TEST_ASSERT_TRUE(stream.push(stamp+=Period));
        TEST_ASSERT_EQUAL_UINT32(400,stream.pending());
        uint32_t got=0;
        while (got<400) {
            const uint32_t n=stream.drain(out,256);
            TEST_ASSERT_TRUE(n>0);
            for (uint32_t i=0;i<n;++i) TEST_ASSERT_EQUAL_UINT32(expected+=Period,out[i]);
            got+=n;
        }
        TEST_ASSERT_EQUAL_UINT32(0,stream.drain(out,256));
    }
    TEST_ASSERT_EQUAL_UINT32(4000,stream.total());
    TEST_ASSERT_EQUAL_UINT32(0,stream.dropped());
}

void test_full_drops_newest() {
    uint32_t stamp=0;
    for (uint32_t i=0;i<EdgeStream::Capacity+5;++i) TEST_ASSERT_TRUE(stream.push(stamp+=Period));
    TEST_ASSERT_EQUAL_UINT32(5,stream.dropped());
    TEST_ASSERT_EQUAL_UINT32(EdgeStream::Capacity,stream.drain(out,EdgeStream::Capacity));
    TEST_ASSERT_EQUAL_UINT32(Period,out[0]);
    TEST_ASSERT_EQUAL_UINT32(Period*EdgeStream::Capacity,out[EdgeStream::Capacity-1]);
    TEST_ASSERT_TRUE(stream.push(stamp+=Period)); // Room again: the gap shows as one long period.
    TEST_ASSERT_EQUAL_UINT32(1,stream.drain(out,8));
    TEST_ASSERT_EQUAL_UINT32(Period*(EdgeStream::Capacity+6),out[0]);
}

// Occasional fast gaps (noise edges inside a period) never trip it; a run of FastLimit does.
void test_storm_guard() {
    uint32_t stamp=0;
    for (unsigned i=0;i<5000;++i) {
        TEST_ASSERT_TRUE(stream.push(stamp+=Period/2));
        TEST_ASSERT_TRUE(stream.push(stamp+=Period/2));
        if (i%100==0) TEST_ASSERT_TRUE(stream.push(stamp+=Fast/2));
        stream.drain(out,EdgeStream::Capacity);
    }
    TEST_ASSERT_FALSE(stream.tripped());
    bool tripped=false;
    for (uint32_t i=0;i<EdgeStream::FastLimit && !tripped;++i) tripped=!stream.push(stamp+=100);
    TEST_ASSERT_TRUE(tripped);
    TEST_ASSERT_TRUE(stream.tripped());
    stream.rearm();
    TEST_ASSERT_FALSE(stream.tripped());
    TEST_ASSERT_EQUAL_UINT32(0,stream.pending());
    TEST_ASSERT_TRUE(stream.push(stamp+=100)); // The first edge after a re-arm has no gap.
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_in_order_across_index_wrap);
    RUN_TEST(test_full_drops_newest);
    RUN_TEST(test_storm_guard);
    return UNITY_END();
}
