#include "openosc/measurement/wow_flutter.hpp"
#include <cmath>
#include <complex>

namespace openosc::flutter {
namespace {
constexpr double Pi=3.14159265358979323846;
constexpr double ReferenceHertz=4; // The weighting's 0 dB point.
double omega(double hertz) { return 2*Pi*hertz; }
uint32_t round32(double v) { return v<=0 ? 0 : uint32_t(v+.5); }
} // namespace

Biquad Biquad::analog(double B0,double B1,double B2,double A0,double A1,double A2,double rate) {
    // s = K (1 - z^-1) / (1 + z^-1), K = 2 rate.
    const double k=2*rate, kk=k*k;
    const double a0=A0*kk+A1*k+A2;
    Biquad q;
    q.b0=(B0*kk+B1*k+B2)/a0;
    q.b1=(2*B2-2*B0*kk)/a0;
    q.b2=(B0*kk-B1*k+B2)/a0;
    q.a1=(2*A2-2*A0*kk)/a0;
    q.a2=(A0*kk-A1*k+A2)/a0;
    return q;
}

double Biquad::gain(double hertz,double rate) const {
    const std::complex<double> z1=std::polar(1.0,-omega(hertz)/rate), z2=z1*z1;
    return std::abs((b0+b1*z1+b2*z2)/(1.0+a1*z1+a2*z2));
}

void Meter::weightedChain(Biquad (&chain)[3],double rate) {
    // Each pole pre-warped (its corner where the analog one has it, also at the tone's rate alone).
    const auto warped=[rate](double hertz) { return 2*rate*std::tan(Pi*hertz/rate); };
    const double w1=warped(WeightingHighPass[0]),w2=warped(WeightingHighPass[1]),w3=warped(WeightingHighPass[2]);
    const double w4=warped(WeightingLowPass),w5=warped(NoiseLowPass);
    // s^2 / ((s + w1)(s + w2)), s w4 / ((s + w3)(s + w4)) and the noise low-pass, then 0 dB at 4 Hz.
    chain[0]=Biquad::analog(1,0,0,1,w1+w2,w1*w2,rate);
    chain[1]=Biquad::analog(0,w4,0,1,w3+w4,w3*w4,rate);
    chain[2]=Biquad::analog(0,0,w5*w5,1,std::sqrt(2.0)*w5,w5*w5,rate);
    const double g=chain[0].gain(ReferenceHertz,rate)*chain[1].gain(ReferenceHertz,rate)*chain[2].gain(ReferenceHertz,rate);
    chain[1].b0/=g; chain[1].b1/=g; chain[1].b2/=g;
}

void Meter::unweightedChain(Biquad (&chain)[2],double rate) {
    const double low=omega(UnweightedLow),high=omega(UnweightedHigh),root2=std::sqrt(2.0);
    chain[0]=Biquad::analog(1,0,0,1,root2*low,low*low,rate);           // Butterworth high-pass.
    chain[1]=Biquad::analog(0,0,high*high,1,root2*high,high*high,rate); // Butterworth low-pass.
}

double Meter::weightedGain(double hertz,double rate) {
    Biquad c[3]; weightedChain(c,rate);
    return c[0].gain(hertz,rate)*c[1].gain(hertz,rate)*c[2].gain(hertz,rate);
}

double Meter::unweightedGain(double hertz,double rate) {
    Biquad c[2]; unweightedChain(c,rate);
    return c[0].gain(hertz,rate)*c[1].gain(hertz,rate);
}

void Meter::configure(uint32_t timerHertz,Tone tone) {
    timerHertz_=timerHertz; tone_=tone;
    const double nominal=toneHertz(tone);
    minimumTicks_=round32(timerHertz/(nominal*(1+ToneWindow)));
    maximumTicks_=round32(timerHertz/(nominal*(1-ToneWindow)));
    acquireTicksSpan_=round32(timerHertz*AcquireSeconds);
    chatterTicks_=round32(timerHertz/(nominal*4));
    crossTicks_=round32(timerHertz/(nominal*16));
    nominalTicks_=timerHertz/nominal;
    resetDuty(); haveRawRise_=false;
    haveEdge_=false; track_[0]={}; track_[1]={};
    restart();
    edges_=chatter_=restarts_=0;
}

void Meter::setWeighting(Weighting w) {
    weighting_=w;
    bucket_={}; bucketFill_=0; trendHead_=trendCount_=0; ++trendSequence_;
    clearLevels();
}

void Meter::clearLevels() { levelHead_=levelCount_=0; levelFill_=0; }

uint16_t Meter::levelCode(double magnitude) {
    const double code=magnitude/LevelUnit+.5;
    return code>=65535 ? uint16_t(65535) : uint16_t(code);
}

// The nearest-rank TwoSigmaShare quantile of the stored levels: the least code that at least that share of
// them does not exceed (a bisection over the codes, no copy of the levels).
double Meter::twoSigma() const {
    if (levelCount_<Levels) return -1;
    const uint32_t rank=uint32_t(std::ceil(TwoSigmaShare*Levels));
    uint32_t low=0,high=65535;
    while (low<high) {
        const uint32_t middle=(low+high)/2;
        uint32_t within=0;
        for (unsigned i=0;i<Levels;++i) within+=levels_[i]<=middle;
        if (within>=rank) high=middle; else low=middle+1;
    }
    return low*LevelUnit;
}

void Meter::restart() {
    ++restarts_;
    state_=State::Search;
    acquireTicks_=0; acquirePeriods_=0; extra_=0;
    samples_=0; current_={}; blockHead_=blockCount_=0;
    bucket_={}; bucketFill_=0; trendHead_=trendCount_=0; ++trendSequence_;
    clearLevels();
}

void Meter::start(uint32_t stamp) {
    reference_=acquirePeriods_*double(timerHertz_)/double(acquireTicks_);
    // The samples' rate as they came: the tone's with rising edges only, twice it with both.
    rate_=(acquirePeriods_-1)*double(timerHertz_)/double(stamp-acquireStart_);
    weightedChain(weighted_,rate_);
    unweightedChain(unweighted_,rate_);
    settleSamples_=round32(rate_*SettleSeconds);
    blockSamples_=round32(rate_*BlockSeconds);
    bucketSamples_=round32(rate_*BucketSeconds);
    levelSamples_=round32(rate_/LevelHertz);
    clearLevels();
    samples_=0; current_={}; blockHead_=blockCount_=0; extra_=0;
    state_=State::Run;
}

void Meter::edge(uint32_t stamp,bool rising) {
    if (!timerHertz_) return;
    ++edges_;
    // The duty cycle from every edge, before any is left out: rising to falling, a share of the nominal
    // period (pulses too short to pass for edges below still say where the threshold is).
    if (rising) { rawRise_=stamp; haveRawRise_=true; }
    else if (haveRawRise_) {
        const uint32_t high=stamp-rawRise_;
        if (high<nominalTicks_) { dutySum_+=high/nominalTicks_; ++dutyCount_; }
    }
    // The comparator's chatter at the crossing: within a sixteenth of the period of the last edge, of the
    // other slope (a threshold far off the tone's middle makes short pulses: real edges, a duty cycle
    // below a quarter), or within a quarter of the last of its own slope.
    if (haveEdge_ && rising!=lastRising_ && stamp-last_<crossTicks_) { ++chatter_; return; }
    Track &track=track_[rising ? 0 : 1];
    if (!track.have) { track.have=true; track.last=stamp; haveEdge_=true; last_=stamp; lastRising_=rising; return; }
    const uint32_t ticks=stamp-track.last;
    // An edge of this slope inside its period: an extra edge (noise); the period ends at the next real one.
    if (ticks<minimumTicks_) { if (ticks<chatterTicks_) ++chatter_; else ++extra_; return; }
    track.last=stamp; haveEdge_=true; last_=stamp; lastRising_=rising;
    if (ticks>maximumTicks_) { if (state_!=State::Search) restart(); return; }
    switch (state_) {
    case State::Search:
        state_=State::Acquire; acquireTicks_=ticks; acquirePeriods_=1; acquireStart_=stamp; extra_=0;
        break;
    case State::Acquire:
        acquireTicks_+=ticks; ++acquirePeriods_;
        if (stamp-acquireStart_>=acquireTicksSpan_) {
            // Every other edge skipped (a tone near twice the nominal) is no tone of ours.
            if (extra_*4>acquirePeriods_) restart(); else start(stamp);
        }
        break;
    case State::Run:
        sample(ticks);
        break;
    }
}

void Meter::sample(uint32_t ticks) {
    const double x=double(timerHertz_)/double(ticks)/reference_-1;
    const double y[2]={weighted_[2].run(weighted_[1].run(weighted_[0].run(x))),unweighted_[1].run(unweighted_[0].run(x))};
    ++samples_;
    if (samples_>settleSamples_)
        for (unsigned w=0;w<2;++w) {
            current_.sumSquares[w]+=y[w]*y[w];
            const double magnitude=std::fabs(y[w]);
            if (magnitude>current_.peak[w]) current_.peak[w]=magnitude;
        }
    current_.ticks+=ticks;
    ++current_.periods;

    // The selected weighting's |deviation|, LevelHertz times a second once settled: the 2-sigma peak's.
    if (samples_>settleSamples_ && ++levelFill_>=levelSamples_) {
        levelFill_=0;
        levels_[levelHead_]=levelCode(std::fabs(y[unsigned(weighting_)]));
        levelHead_=(levelHead_+1)%Levels;
        if (levelCount_<Levels) ++levelCount_;
    }
    const float percent=float(y[unsigned(weighting_)]*100);
    if (!bucketFill_++) bucket_={percent,percent};
    else if (percent<bucket_.low) bucket_.low=percent;
    else if (percent>bucket_.high) bucket_.high=percent;
    if (bucketFill_>=bucketSamples_) {
        trend_[trendHead_]=bucket_;
        trendHead_=(trendHead_+1)%TrendBuckets;
        if (trendCount_<TrendBuckets) ++trendCount_;
        bucketFill_=0; ++trendSequence_;
    }
    if (current_.periods>=blockSamples_) closeBlock();
}

void Meter::closeBlock() {
    if (extra_*4>current_.periods) { restart(); return; }
    current_.settled=samples_-current_.periods>=settleSamples_;
    blocks_[blockHead_]=current_;
    blockHead_=(blockHead_+1)%Blocks;
    if (blockCount_<Blocks) ++blockCount_;
    current_={}; extra_=0;
}

void Meter::idle(uint32_t now) {
    if (!haveEdge_ || !timerHertz_) return;
    if (double(now-last_)>LostSeconds*timerHertz_) { haveEdge_=false; track_[0]={}; track_[1]={}; restart(); }
}

Reading Meter::reading() const {
    Reading r;
    if (state_!=State::Run) return r;
    r.tone=true;
    const double nominal=toneHertz(tone_);
    uint64_t ticks=0; uint64_t periods=0;
    double sumSquares[2]{},peak[2]{}; uint64_t settledPeriods=0; unsigned settled=0;
    for (unsigned i=0;i<blockCount_;++i) {
        const Block &b=blocks_[i];
        ticks+=b.ticks; periods+=b.periods;
        if (!b.settled) continue;
        ++settled; settledPeriods+=b.periods;
        for (unsigned w=0;w<2;++w) {
            sumSquares[w]+=b.sumSquares[w];
            if (b.peak[w]>peak[w]) peak[w]=b.peak[w];
        }
    }
    r.hertz=ticks ? double(periods)*timerHertz_/double(ticks) : reference_;
    r.driftPercent=float((r.hertz/nominal-1)*100);
    r.settled=settled==Blocks;
    if (r.settled)
        for (unsigned w=0;w<2;++w) {
            r.peakPercent[w]=float(peak[w]*100);
            r.rmsPercent[w]=float(std::sqrt(sumSquares[w]/double(settledPeriods))*100);
        }
    const double sigma=twoSigma();
    r.twoSigma=r.settled && sigma>=0;
    if (r.twoSigma) r.twoSigmaPercent=float(sigma*100);
    return r;
}

Meter::Bucket Meter::trend(unsigned index) const {
    if (index>=trendCount_) return {};
    return trend_[(trendHead_+TrendBuckets-trendCount_+index)%TrendBuckets];
}
} // namespace openosc::flutter
