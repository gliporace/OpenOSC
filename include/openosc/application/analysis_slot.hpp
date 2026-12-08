#pragma once
#include <cstddef>

namespace openosc {
// The ITCM storage (.bode) the Bode session (bode.cpp) and the wow and flutter session (flutter.cpp) take
// turns in: one owner at a time, built in place by it. take() first has the previous owner release it
// (its `release` callback destroys its object and stops whatever writes into it, such as an interrupt),
// so the new owner always starts from a fresh object. Taking it from Bode drops Bode's last result.
class AnalysisSlot {
public:
    static constexpr size_t Bytes = 6176; // Bode's session (the larger); both static_assert they fit.
    enum class Owner : unsigned char { None, Bode, Flutter };
    // The storage for `owner`, the previous owner released; `release` is called when another owner takes it.
    static void *take(Owner owner, void (*release)());
    static Owner owner();
};
} // namespace openosc
