#pragma once
#include <cstdint>

namespace openosc::flutter {
// Wow and flutter of a test tone (3000 or 3150 Hz) from the timer stamps of its rising edges
// (src/measurement/wow_flutter.cpp). Hardware-independent: the instrument feeds the stamps of CH1's
// input capture, the host tests feed synthetic ones.
//
// An edge within a quarter of the nominal period after the last one is the comparator's chatter around
// the crossing and is ignored; one further into the period is an extra edge, and too many of those (more
// than a quarter of the periods) are no tone of ours (one near twice the nominal).
// Each period between two edges is one sample of the tone's frequency, its deviation from the
// reference (the mean of the first AcquireSeconds) a fraction. Two filter chains run on every sample:
// - Weighted: the IEC 60386 / DIN 45507 / AES6 weighting, 0 dB at 4 Hz. An analog prototype fitted to
//   the standard's table within 0.8 dB from 0.1 to 200 Hz: three zeros at the origin, high-pass poles
//   at WeightingHighPass, a low-pass pole at WeightingLowPass, bilinear at the tone's rate.
// - Unweighted: 2nd-order Butterworth band-pass, UnweightedLow to UnweightedHigh.
// Readings come from a sliding window of Blocks blocks of BlockSeconds: the peak is the largest
// |deviation| in the window (a steady sinusoidal modulation of peak p reads p; IEC's quasi-peak
// detector dynamics for bursts are not modelled), the RMS its root mean square.
enum class Tone : uint8_t { Hz3000, Hz3150, Count };
enum class Weighting : uint8_t { Weighted, Unweighted, Count };

constexpr double toneHertz(Tone t) { return t==Tone::Hz3000 ? 3000.0 : 3150.0; }

struct Reading {
    bool tone=false;      // Locked to a tone within ToneWindow of the nominal.
    bool settled=false;   // Peak and RMS below are valid (the window holds only settled samples).
    double hertz=0;       // The tone's mean frequency over the window (valid with `tone`).
    float driftPercent=0; // (hertz - nominal) / nominal.
    float peakPercent[2]{};  // By Weighting.
    float rmsPercent[2]{};
};

// Biquad in transposed direct form II, double precision (the Cortex-M7 FPU computes doubles).
struct Biquad {
    double b0=1,b1=0,b2=0,a1=0,a2=0;
    double z1=0,z2=0;
    double run(double x) { const double y=b0*x+z1; z1=b1*x-a1*y+z2; z2=b2*x-a2*y; return y; }
    void clear() { z1=z2=0; }
    // H(s) = (B0 s^2 + B1 s + B2) / (A0 s^2 + A1 s + A2) through the bilinear transform at `rate` Hz.
    static Biquad analog(double B0,double B1,double B2,double A0,double A1,double A2,double rate);
    // |H| of the digital section at `hertz` for samples at `rate` Hz.
    double gain(double hertz,double rate) const;
};

class Meter {
public:
    static constexpr double WeightingHighPass[3]={0.6014,0.7189,0.6048}, WeightingLowPass=11.7827;
    static constexpr double UnweightedLow=0.5, UnweightedHigh=200;
    static constexpr double ToneWindow=0.10;      // Periods more than 10 % off the nominal: not the tone.
    static constexpr double AcquireSeconds=0.25;  // The reference frequency's averaging time.
    static constexpr double SettleSeconds=2;      // Filter start-up transient left out of the readings.
    static constexpr double BlockSeconds=0.1;
    static constexpr unsigned Blocks=20;          // A 2 s reading window.
    static constexpr double LostSeconds=0.2;      // No edge for this long: the tone is lost.
    static constexpr unsigned TrendBuckets=160;   // The trend: low and high of each bucket, oldest first.
    static constexpr double BucketSeconds=0.02;   // 160 buckets: 3.2 s.
    struct Bucket { float low=0,high=0; };        // Percent.

    // timerHertz: the stamps' clock. Starts over (the tone is searched for again).
    void configure(uint32_t timerHertz,Tone tone);
    void setWeighting(Weighting w);               // Of the trend; clears it.
    Tone tone() const { return tone_; }
    Weighting weighting() const { return weighting_; }

    void edge(uint32_t stamp);                    // A rising edge, in time order.
    void idle(uint32_t now);                      // The timer now: notices a tone that stopped.
    Reading reading() const;
    unsigned trendCount() const { return trendCount_; }
    Bucket trend(unsigned index) const;           // index < trendCount(), 0 the oldest.
    uint32_t trendSequence() const { return trendSequence_; } // Changes with each new bucket.
    // Since configure() (diagnostics): every edge, those ignored as chatter (closer than a quarter of the
    // nominal period after the last one), and the restarts of the search (a period out of the window,
    // too many extra edges, the tone lost).
    uint32_t edges() const { return edges_; }
    uint32_t chatter() const { return chatter_; }
    uint32_t restarts() const { return restarts_; }

    // The filter chains' gain at `hertz` for samples at `rate` (the tests check them against the table).
    static double weightedGain(double hertz,double rate);
    static double unweightedGain(double hertz,double rate);
    static void weightedChain(Biquad (&chain)[2],double rate);
    static void unweightedChain(Biquad (&chain)[2],double rate);

private:
    enum class State : uint8_t { Search, Acquire, Run };
    struct Block {
        double sumSquares[2]{},peak[2]{};
        uint64_t ticks=0;
        uint32_t periods=0;
        bool settled=false;
    };
    void restart();
    void start();
    void sample(uint32_t ticks);
    void closeBlock();

    uint32_t timerHertz_=0;
    Tone tone_=Tone::Hz3150;
    Weighting weighting_=Weighting::Weighted;
    State state_=State::Search;
    bool haveEdge_=false;
    uint32_t last_=0,minimumTicks_=0,maximumTicks_=0;
    uint64_t acquireTicks_=0;
    uint32_t acquirePeriods_=0,acquireTarget_=0;
    uint32_t extra_=0;                    // Edges skipped inside a period since the block (or acquisition) began.
    uint32_t chatterTicks_=0;             // Closer than this to the last edge: chatter, not an extra edge.
    uint32_t edges_=0,chatter_=0,restarts_=0;
    double reference_=0;                  // Hz.
    Biquad weighted_[2],unweighted_[2];
    uint32_t samples_=0,settleSamples_=0,blockSamples_=0,bucketSamples_=0;
    Block current_{},blocks_[Blocks]{};
    unsigned blockHead_=0,blockCount_=0;
    Bucket bucket_{},trend_[TrendBuckets]{};
    uint32_t bucketFill_=0;
    unsigned trendHead_=0,trendCount_=0;
    uint32_t trendSequence_=0;
};
} // namespace openosc::flutter
