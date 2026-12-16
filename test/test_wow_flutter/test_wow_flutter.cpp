// Wow and flutter (src/measurement/wow_flutter.cpp): the weighting against the IEC 60386 / AES6 table, and the
// readings of synthetic edge stamps of a tone frequency-modulated by a known sine, quantized to the timer.
#include "openosc/measurement/wow_flutter.hpp"
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include <unity.h>

using namespace openosc::flutter;

namespace {
constexpr double Pi=3.14159265358979323846;
constexpr uint32_t TimerHz=200000000; // The 200/100 profile's TIM2 clock (the coarsest).

struct Point { double hertz,decibels; };
// The weighting's tabulated response, relative to 4 Hz.
constexpr Point Table[]={
    {0.1,-48.0},{0.2,-30.6},{0.315,-19.7},{0.4,-15.0},{0.63,-8.4},{0.8,-6.0},{1.0,-4.2},{1.6,-1.8},
    {2.0,-0.9},{4.0,0.0},{6.3,-0.9},{10,-2.1},{20,-5.9},{40,-10.4},{63,-14.2},{100,-17.3},{200,-23.0}};

double decibels(double gain) { return 20*std::log10(gain); }

// The tone f(t) = f0 (1 + depth sin(2 pi fm t)) (depth a fraction), its rising edges where its phase
// passes whole cycles, stamped by the timer from `start` (wrapping at 32 bits).
struct Signal {
    double f0=3150,depth=0,fm=4;
    uint32_t start=0;
    uint64_t cycle=0;
    double cycles(double t) const {
        if (depth==0) return f0*t;
        return f0*t+f0*depth*(1-std::cos(2*Pi*fm*t))/(2*Pi*fm);
    }
    double rate(double t) const { return f0*(1+depth*std::sin(2*Pi*fm*t)); }
    // The time its phase passes `n` cycles.
    double at(double n) const {
        double t=n/f0;
        for (int i=0;i<6;++i) t-=(cycles(t)-n)/rate(t);
        return t;
    }
    double next() { return at(double(++cycle)); } // The time of the next rising edge.
    static uint32_t stamp(uint32_t start,double t) { return start+uint32_t(uint64_t(std::llround(t*TimerHz))); }
};

// Feeds `seconds` of the tone; every `glitchEvery` periods (0: never) an extra edge mid-period.
double run(Meter &m,Signal &tone,double seconds,unsigned glitchEvery=0) {
    double t=0, previous=0;
    while (t<seconds) {
        t=tone.next();
        if (glitchEvery && tone.cycle%glitchEvery==0) m.edge(Signal::stamp(tone.start,(previous+t)/2));
        m.edge(Signal::stamp(tone.start,t));
        previous=t;
    }
    m.idle(Signal::stamp(tone.start,t));
    return t;
}

Reading measure(double f0,double depth,double fm,Tone nominal=Tone::Hz3150,double seconds=6) {
    Meter m; m.configure(TimerHz,nominal);
    Signal tone; tone.f0=f0; tone.depth=depth; tone.fm=fm;
    run(m,tone,seconds);
    return m.reading();
}

void expectRelative(double expected,double actual,double tolerance,const char *what) {
    char message[96];
    std::snprintf(message,sizeof message,"%s: expected %.5f, got %.5f",what,expected,actual);
    TEST_ASSERT_TRUE_MESSAGE(std::fabs(actual-expected)<=tolerance*std::fabs(expected),message);
}
} // namespace

void setUp() {}
void tearDown() {}

// The fitted weighting within 1 dB of the table at both tones' rates, of rising edges alone and of both.
void test_weighting_matches_table() {
    for (double rate : {3000.0,3150.0,6000.0,6300.0})
        for (const auto &p : Table) {
            char message[64];
            const double db=decibels(Meter::weightedGain(p.hertz,rate));
            std::snprintf(message,sizeof message,"%.3f Hz at %.0f: %.2f dB",p.hertz,rate,db);
            TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(1.0,p.decibels,db,message);
        }
}

void test_unweighted_band() {
    TEST_ASSERT_DOUBLE_WITHIN(0.1,-3.01,decibels(Meter::unweightedGain(0.5,3150)));
    TEST_ASSERT_DOUBLE_WITHIN(0.3,-3.01,decibels(Meter::unweightedGain(200,3150)));
    TEST_ASSERT_DOUBLE_WITHIN(0.05,0,decibels(Meter::unweightedGain(4,3150)));
    TEST_ASSERT_DOUBLE_WITHIN(0.05,0,decibels(Meter::unweightedGain(20,3150)));
}

// An unmodulated tone: its frequency, and the meter's own residual (the timer's quantization) far below 0.001 %.
void test_pure_tone() {
    const Reading r=measure(3150,0,4);
    TEST_ASSERT_TRUE(r.tone);
    TEST_ASSERT_TRUE(r.settled);
    TEST_ASSERT_DOUBLE_WITHIN(0.001,3150,r.hertz);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f,0,r.driftPercent);
    for (unsigned w=0;w<2;++w) {
        TEST_ASSERT_LESS_THAN_FLOAT(0.001f,r.peakPercent[w]);
        TEST_ASSERT_LESS_THAN_FLOAT(0.0005f,r.rmsPercent[w]);
    }
}

void test_drift() {
    const Reading fast=measure(3150*1.01,0,4), slow=measure(3000*0.97,0,4,Tone::Hz3000);
    TEST_ASSERT_TRUE(fast.settled && slow.settled);
    TEST_ASSERT_FLOAT_WITHIN(0.001f,1.0f,fast.driftPercent);
    TEST_ASSERT_FLOAT_WITHIN(0.001f,-3.0f,slow.driftPercent);
    TEST_ASSERT_LESS_THAN_FLOAT(0.001f,fast.peakPercent[0]);
}

// 0.1 % at 4 Hz, the weighting's 0 dB point: both chains read the peak and peak / sqrt(2).
void test_modulation_at_4_hz() {
    const Reading r=measure(3150,0.001,4);
    TEST_ASSERT_TRUE(r.settled);
    expectRelative(0.1,r.peakPercent[0],0.01,"weighted peak");
    expectRelative(0.1/std::sqrt(2.0),r.rmsPercent[0],0.01,"weighted rms");
    expectRelative(0.1,r.peakPercent[1],0.01,"unweighted peak");
    expectRelative(0.1/std::sqrt(2.0),r.rmsPercent[1],0.01,"unweighted rms");
    TEST_ASSERT_FLOAT_WITHIN(0.001f,0,r.driftPercent);
}

// Away from 4 Hz the weighted readings follow the weighting's gain; the unweighted ones stay flat in band.
void test_modulation_follows_weighting() {
    for (double fm : {1.0,2.0,10.0,20.0,63.0}) {
        const Reading r=measure(3150,0.002,fm);
        char what[48];
        std::snprintf(what,sizeof what,"weighted peak at %.0f Hz",fm);
        expectRelative(0.2*Meter::weightedGain(fm,3150),r.peakPercent[0],0.02,what);
        std::snprintf(what,sizeof what,"unweighted rms at %.0f Hz",fm);
        expectRelative(0.2/std::sqrt(2.0)*Meter::unweightedGain(fm,3150),r.rmsPercent[1],0.02,what);
    }
}

void test_3000_hz_tone() {
    const Reading r=measure(3000,0.003,4,Tone::Hz3000);
    TEST_ASSERT_TRUE(r.settled);
    TEST_ASSERT_DOUBLE_WITHIN(0.01,3000,r.hertz);
    expectRelative(0.3,r.peakPercent[0],0.01,"weighted peak");
}

// Readings wait for the reference, the filters' settling and a full window.
void test_settling() {
    Meter m; m.configure(TimerHz,Tone::Hz3150);
    Signal tone;
    run(m,tone,0.1);
    TEST_ASSERT_FALSE(m.reading().tone);
    run(m,tone,1.0);
    TEST_ASSERT_TRUE(m.reading().tone);
    TEST_ASSERT_FALSE(m.reading().settled);
    run(m,tone,Meter::AcquireSeconds+Meter::SettleSeconds+Meter::Blocks*Meter::BlockSeconds+0.2);
    TEST_ASSERT_TRUE(m.reading().settled);
}

// A noise edge inside a period now and then: the period still ends at the real edge.
void test_extra_edges_ignored() {
    Meter m; m.configure(TimerHz,Tone::Hz3150);
    Signal tone; tone.depth=0.001;
    run(m,tone,6,500);
    const Reading r=m.reading();
    TEST_ASSERT_TRUE(r.settled);
    expectRelative(0.1,r.peakPercent[0],0.01,"weighted peak");
}

// Comparator chatter: each crossing a burst of edges over 3 us. The meter locks, ignores the burst's tail as
// chatter and reads the modulation as without it. With the burst's first edge up to +-1 us off the crossing
// too (jitter), the RMS stays within 3 %; the peak picks the jitter's noise up (about +8 % here).
Reading chattering(double jitterSeconds,Meter &m) {
    m.configure(TimerHz,Tone::Hz3150);
    Signal tone; tone.depth=0.001;
    uint32_t seed=7;
    const auto jitter=[&] { seed=seed*1664525U+1013904223U; return (double(seed>>8)/double(1U<<24)-.5)*2*jitterSeconds; };
    double t=0;
    while (t<6) {
        t=tone.next();
        const double first=t+jitter();
        for (unsigned k=0;k<4;++k) m.edge(Signal::stamp(tone.start,first+k*1e-6));
    }
    m.idle(Signal::stamp(tone.start,t));
    return m.reading();
}
void test_chatter_ignored() {
    Meter m;
    Reading r=chattering(0,m);
    TEST_ASSERT_TRUE(r.settled);
    expectRelative(0.1,r.peakPercent[0],0.01,"weighted peak");
    TEST_ASSERT_TRUE(m.chatter()>=3*3150*5);
    TEST_ASSERT_EQUAL_UINT32(0,m.restarts());
    r=chattering(1e-6,m);
    TEST_ASSERT_TRUE(r.settled);
    TEST_ASSERT_EQUAL_UINT32(0,m.restarts());
    expectRelative(0.1/std::sqrt(2.0),r.rmsPercent[0],0.03,"weighted rms with jitter");
    expectRelative(0.1,r.peakPercent[0],0.10,"weighted peak with jitter");
}

// Twice the nominal: every other edge would be skipped, which is no tone of ours. Half: periods too long.
void test_wrong_tone_not_locked() {
    TEST_ASSERT_FALSE(measure(6300,0,4).tone);
    TEST_ASSERT_FALSE(measure(1575,0,4).tone);
    TEST_ASSERT_FALSE(measure(3150*1.2,0,4).tone);
}

void test_tone_lost_and_found() {
    Meter m; m.configure(TimerHz,Tone::Hz3150);
    Signal tone;
    const double t=run(m,tone,6);
    TEST_ASSERT_TRUE(m.reading().settled);
    m.idle(Signal::stamp(tone.start,t+Meter::LostSeconds/2));
    TEST_ASSERT_TRUE(m.reading().tone);
    m.idle(Signal::stamp(tone.start,t+Meter::LostSeconds*1.5));
    TEST_ASSERT_FALSE(m.reading().tone);
    TEST_ASSERT_EQUAL_UINT(0,m.trendCount());
    Signal again; again.start=Signal::stamp(tone.start,t+1);
    run(m,again,6);
    TEST_ASSERT_TRUE(m.reading().settled);
}

// The 32-bit timer wraps every 21 s at 200 MHz: a run across the wrap reads as any other.
void test_timer_wrap() {
    Meter m; m.configure(TimerHz,Tone::Hz3150);
    Signal tone; tone.depth=0.001; tone.start=0xFFFFFFFFU-uint32_t(3*double(TimerHz));
    run(m,tone,6);
    expectRelative(0.1,m.reading().peakPercent[0],0.01,"weighted peak");
}

// The trend fills with the selected weighting's deviation; changing the weighting clears it.
void test_trend() {
    Meter m; m.configure(TimerHz,Tone::Hz3150);
    Signal tone; tone.depth=0.001;
    run(m,tone,6);
    TEST_ASSERT_EQUAL_UINT(Meter::TrendBuckets,m.trendCount());
    float low=0,high=0;
    for (unsigned i=0;i<m.trendCount();++i) {
        const auto b=m.trend(i);
        TEST_ASSERT_TRUE(b.low<=b.high);
        if (b.low<low) low=b.low;
        if (b.high>high) high=b.high;
    }
    TEST_ASSERT_FLOAT_WITHIN(0.002f,0.1f,high);
    TEST_ASSERT_FLOAT_WITHIN(0.002f,-0.1f,low);
    const uint32_t sequence=m.trendSequence();
    m.setWeighting(Weighting::Unweighted);
    TEST_ASSERT_EQUAL_UINT(0,m.trendCount());
    TEST_ASSERT_NOT_EQUAL(sequence,m.trendSequence());
}

// Both slopes: a falling edge half a cycle after each rising one, `fallDelay` later still (the comparator's
// threshold off the midpoint, its slower falling delay), each edge `jitterSeconds` of uniform noise.
Reading bothSlopes(Meter &m,double depth,double fallDelay,double jitterSeconds,bool both,uint32_t seed=11) {
    m.configure(TimerHz,Tone::Hz3150);
    Signal tone; tone.depth=depth;
    const auto jitter=[&] { seed=seed*1664525U+1013904223U; return (double(seed>>8)/double(1U<<24)-.5)*2*jitterSeconds; };
    double t=0;
    while (t<6) {
        t=tone.next();
        m.edge(Signal::stamp(tone.start,t+jitter()),true);
        const double fall=tone.at(double(tone.cycle)+.5)+fallDelay+jitter();
        if (both) m.edge(Signal::stamp(tone.start,fall),false);
    }
    m.idle(Signal::stamp(tone.start,t+1/tone.f0)); // The timer after the last edge.
    return m.reading();
}

// Both slopes read the modulation as rising edges alone, whatever the duty cycle: each sample is a whole
// period of its slope.
void test_both_slopes_read_alike() {
    Meter m;
    const Reading r=bothSlopes(m,0.001,20e-6,0,true);
    char state[96];
    std::snprintf(state,sizeof state,"tone %d edges %u chatter %u restarts %u",r.tone,(unsigned)m.edges(),(unsigned)m.chatter(),(unsigned)m.restarts());
    TEST_ASSERT_TRUE_MESSAGE(r.settled,state);
    TEST_ASSERT_EQUAL_UINT32(0,m.restarts());
    TEST_ASSERT_DOUBLE_WITHIN(0.001,3150,r.hertz);
    expectRelative(0.1,r.peakPercent[0],0.01,"weighted peak");
    expectRelative(0.1/std::sqrt(2.0),r.rmsPercent[0],0.01,"weighted rms");
    expectRelative(0.1/std::sqrt(2.0),r.rmsPercent[1],0.01,"unweighted rms");
    const Reading pure=bothSlopes(m,0,20e-6,0,true);
    TEST_ASSERT_LESS_THAN_FLOAT(0.001f,pure.peakPercent[0]);
}

// The comparator's timing noise: both slopes halve its variance, the RMS read on a pure tone down by
// about sqrt 2 (the mean square over several runs: one 2 s window scatters by some 15 %).
void test_both_slopes_lower_noise() {
    Meter m;
    double one[2]{},two[2]{};
    for (uint32_t seed=1;seed<=8;++seed) {
        const Reading a=bothSlopes(m,0,0,0.5e-6,false,seed), b=bothSlopes(m,0,0,0.5e-6,true,seed);
        TEST_ASSERT_TRUE(a.settled && b.settled);
        for (unsigned w=0;w<2;++w) { one[w]+=a.rmsPercent[w]*a.rmsPercent[w]; two[w]+=b.rmsPercent[w]*b.rmsPercent[w]; }
    }
    for (unsigned w=0;w<2;++w) {
        char message[64];
        const double ratio=std::sqrt(two[w]/one[w]);
        std::snprintf(message,sizeof message,"rms ratio %u: %.3f",w,ratio);
        TEST_ASSERT_TRUE_MESSAGE(ratio>0.66 && ratio<0.84,message);
    }
}

// The comparator's threshold far off the tone's middle: pulses a fifth of the period long (and four
// fifths) are real edges, read as any other, and duty() says how long they are.
void test_both_slopes_short_pulses() {
    for (double duty : {0.2,0.8}) {
        Meter m;
        const Reading r=bothSlopes(m,0.001,(duty-0.5)/3150,0,true);
        TEST_ASSERT_TRUE(r.settled);
        TEST_ASSERT_EQUAL_UINT32(0,m.restarts());
        TEST_ASSERT_EQUAL_UINT32(0,m.chatter());
        expectRelative(0.1,r.peakPercent[0],0.01,"weighted peak");
        TEST_ASSERT_DOUBLE_WITHIN(0.002,duty,m.duty());
        m.resetDuty();
        TEST_ASSERT_TRUE(m.duty()<0);
    }
}

// The threshold just under the tone's peak: pulses 3 % of the period long, their falling edges taken for
// chatter (no reading), still give the duty cycle.
void test_duty_of_needle_pulses() {
    Meter m;
    bothSlopes(m,0,(0.03-0.5)/3150,0,true);
    TEST_ASSERT_DOUBLE_WITHIN(0.002,0.03,m.duty());
}

// A falling edge just after the rising one (chatter on the comparator's output) is ignored.
void test_both_slopes_chatter() {
    Meter m; m.configure(TimerHz,Tone::Hz3150);
    Signal tone; tone.depth=0.001;
    double t=0;
    while (t<6) {
        t=tone.next();
        m.edge(Signal::stamp(tone.start,t),true);
        m.edge(Signal::stamp(tone.start,t+2e-6),false);
        m.edge(Signal::stamp(tone.start,tone.at(double(tone.cycle)+.5)),false);
    }
    const Reading r=m.reading();
    TEST_ASSERT_TRUE(r.settled);
    TEST_ASSERT_EQUAL_UINT32(0,m.restarts());
    expectRelative(0.1,r.peakPercent[0],0.01,"weighted peak");
}

// The 2-sigma peak: a steady sinusoidal modulation's peak (95 % of |sin| lies under 0.997 of it).
void test_two_sigma_of_sine() {
    for (double fm : {4.0,10.0}) {
        Meter m; m.configure(TimerHz,Tone::Hz3150);
        Signal tone; tone.depth=0.001; tone.fm=fm;
        run(m,tone,6);
        const Reading r=m.reading();
        TEST_ASSERT_TRUE(r.twoSigma);
        expectRelative(0.1*Meter::weightedGain(fm,3150),r.twoSigmaPercent,0.02,"2-sigma peak");
    }
}

// Random flutter (the comparator's jitter, near Gaussian after the weighting): 2-sigma about 1.96 x the
// RMS, under the largest deviation.
void test_two_sigma_of_noise() {
    Meter m;
    double ratio=0;
    for (uint32_t seed=1;seed<=4;++seed) {
        const Reading r=bothSlopes(m,0,0,2e-6,true,seed);
        TEST_ASSERT_TRUE(r.twoSigma);
        TEST_ASSERT_TRUE(r.twoSigmaPercent<r.peakPercent[0]);
        ratio+=r.twoSigmaPercent/r.rmsPercent[0]/4;
    }
    char message[48];
    std::snprintf(message,sizeof message,"2-sigma / RMS %.3f",ratio);
    TEST_ASSERT_TRUE_MESSAGE(ratio>1.8 && ratio<2.15,message);
}

// Changing the weighting starts the 2-sigma levels over: none until they are filled again.
void test_two_sigma_follows_weighting() {
    Meter m; m.configure(TimerHz,Tone::Hz3150);
    Signal tone; tone.depth=0.001;
    double t=run(m,tone,6);
    TEST_ASSERT_TRUE(m.reading().twoSigma);
    m.setWeighting(Weighting::Unweighted);
    TEST_ASSERT_FALSE(m.reading().twoSigma);
    Signal more=tone;
    while (t<9) { t=more.next(); m.edge(Signal::stamp(more.start,t)); }
    const Reading r=m.reading();
    TEST_ASSERT_TRUE(r.twoSigma);
    expectRelative(0.1,r.twoSigmaPercent,0.02,"unweighted 2-sigma peak");
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_weighting_matches_table);
    RUN_TEST(test_unweighted_band);
    RUN_TEST(test_pure_tone);
    RUN_TEST(test_drift);
    RUN_TEST(test_modulation_at_4_hz);
    RUN_TEST(test_modulation_follows_weighting);
    RUN_TEST(test_3000_hz_tone);
    RUN_TEST(test_settling);
    RUN_TEST(test_extra_edges_ignored);
    RUN_TEST(test_chatter_ignored);
    RUN_TEST(test_wrong_tone_not_locked);
    RUN_TEST(test_tone_lost_and_found);
    RUN_TEST(test_timer_wrap);
    RUN_TEST(test_trend);
    RUN_TEST(test_both_slopes_read_alike);
    RUN_TEST(test_both_slopes_lower_noise);
    RUN_TEST(test_both_slopes_short_pulses);
    RUN_TEST(test_duty_of_needle_pulses);
    RUN_TEST(test_both_slopes_chatter);
    RUN_TEST(test_two_sigma_of_sine);
    RUN_TEST(test_two_sigma_of_noise);
    RUN_TEST(test_two_sigma_follows_weighting);
    return UNITY_END();
}
