#include "openosc/application/analysis_slot.hpp"

namespace openosc {
namespace {
// ITCM (.bode): zeroed at reset in 64-bit ECC words, nothing of it in DTCM.
alignas(8) __attribute__((section(".bode"))) unsigned char storage[AnalysisSlot::Bytes];
AnalysisSlot::Owner current = AnalysisSlot::Owner::None;
void (*releaseCurrent)() = nullptr;
} // namespace

void *AnalysisSlot::take(Owner owner, void (*release)()) {
    if (owner != current) {
        if (releaseCurrent) releaseCurrent();
        current = owner;
    }
    releaseCurrent = release;
    return storage;
}

AnalysisSlot::Owner AnalysisSlot::owner() { return current; }
} // namespace openosc
