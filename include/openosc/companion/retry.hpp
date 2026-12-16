#pragma once
#include "openosc/companion/protocol.hpp"

namespace openosc::companion {
// The retries of one request until its reply. A transaction without the reply is followed by
// FetchReply alone at once, and after every FetchesBeforeResend fetches by the whole request again
// (its sequence and payload, which the module answers from its cached reply). The module's "not
// held" answer has the request sent again at once, at the speed it came at.
// At Baud "not held" proves a long frame never arrived: no copy can run later, as every copy went at
// an agreed speed and the module reads all it received there before anything at Baud. At an agreed
// speed it proves nothing (it may answer a fetch the module read late, before a copy that does run),
// so repeated ones (NotHeldLimit) have the request wait silently for the module's return to Baud
// (SpeedRevertMs and RevertMarginMs) and then ask there.
// Silent for FastGraceMs at an agreed speed: the transactions alternate it with Baud, where the
// module returns by itself (protocol.hpp); the deadline leaves room for that. Once the module answers
// at Baud, Baud stays.
// Link goes at the speed the link runs at and its reply may come at the asked one: it fetches there
// and sends again at the first. A long frame goes at an agreed speed only.
class Retry {
public:
    enum class Kind : uint8_t { Ordinary, Long, Link };
    // After "not held": send the request again, give up a long frame (it never arrived), or verify.
    enum class Refusal : uint8_t { Again, Park, Verify };
    static constexpr unsigned FetchesBeforeResend = 2, SpacingMs = 2;
    static constexpr unsigned FastGraceMs = 60, FastMisses = 6, RecoveryMs = 800;
    static constexpr unsigned NotHeldLimit = 3, RevertMarginMs = 50;
    // `speed`: the Speeds[] index the link runs at; `asked`: the one Link asks for.
    void start(Kind kind, unsigned speed, uint32_t now, uint32_t timeoutMs, unsigned asked = 0) {
        kind_ = kind;
        speed_ = from_ = speed;
        asked_ = asked;
        alternate_ = misses_ = refusals_ = 0;
        pinned_ = verifying_ = false;
        full_ = true;
        at_ = now;
        deadline_ = now + timeoutMs;
        fallbackAt_ = now + FastGraceMs;
    }
    // The module has had time to return to Baud. Keep the request and its sequence. A long
    // request can only fetch its cached reply here, then park its output if there is no reply.
    void revert(uint32_t now) {
        speed_ = from_ = alternate_ = misses_ = refusals_ = 0;
        pinned_ = verifying_ = false;
        full_ = sendable();
        at_ = now;
        if (int32_t(now + RecoveryMs - deadline_) > 0) deadline_ = now + RecoveryMs;
    }
    // The transaction just done (at speed()) brought no answer: plan the next one.
    void missed(uint32_t now) {
        ++misses_;
        if (kind_ == Kind::Link) speed_ = misses_ & 1 ? asked_ : from_;
        else if (!pinned_) {
            if (!alternate_ && speed_ && misses_ >= FastMisses && int32_t(now - fallbackAt_) >= 0) {
                alternate_ = speed_;
                if (int32_t(now + SpeedRevertMs + RecoveryMs - deadline_) > 0) deadline_ = now + SpeedRevertMs + RecoveryMs;
            }
            if (alternate_) speed_ = misses_ & 1 ? 0 : alternate_;
        }
        full_ = sendable() && (kind_ == Kind::Link || misses_ % (FetchesBeforeResend + 1) == 0);
        at_ = now + (misses_ == 1 ? 0u : SpacingMs);
    }
    // The module, at speed(), holds no reply for the request.
    Refusal notHeld(uint32_t now) {
        ++misses_;
        ++refusals_;
        if (kind_ == Kind::Link) speed_ = from_;
        else if (alternate_ && !speed_) pinned_ = true;
        if (kind_ == Kind::Long && !speed_) return Refusal::Park;
        if (kind_ == Kind::Long && refusals_ >= NotHeldLimit) {
            alternate_ = speed_;
            speed_ = 0;
            pinned_ = verifying_ = true;
            full_ = false;
            at_ = now + SpeedRevertMs + RevertMarginMs;
            if (int32_t(at_ + RecoveryMs - deadline_) > 0) deadline_ = at_ + RecoveryMs;
            return Refusal::Verify;
        }
        full_ = sendable();
        at_ = now;
        return Refusal::Again;
    }
    // Time the bus was lent to a capture: it does not count against the reply.
    void pause(uint32_t ms) { deadline_ += ms; fallbackAt_ += ms; }
    bool expired(uint32_t now) const { return int32_t(now - deadline_) >= 0; }
    bool due(uint32_t now) const { return int32_t(now - at_) >= 0; }
    unsigned speed() const { return speed_; }         // The next transaction's Speeds[] index.
    bool full() const { return full_; }               // It carries the request, its grant after it.
    unsigned alternate() const { return alternate_; } // The agreed speed in doubt (0: none).
    unsigned refusals() const { return refusals_; }   // "Not held" answers so far.
    // Waiting for, or asking at, Baud after repeated "not held": a reply there proves them stale.
    bool verifying() const { return verifying_; }
private:
    bool sendable() const {
        return kind_ == Kind::Long ? speed_ != 0 : kind_ != Kind::Link || speed_ == from_;
    }
    Kind kind_ = Kind::Ordinary;
    unsigned speed_ = 0, from_ = 0, asked_ = 0, alternate_ = 0, misses_ = 0, refusals_ = 0;
    bool full_ = false, pinned_ = false, verifying_ = false;
    uint32_t at_ = 0, deadline_ = 0, fallbackAt_ = 0;
};
}
