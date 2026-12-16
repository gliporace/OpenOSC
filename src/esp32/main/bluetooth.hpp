#pragma once
#include "ble_output.hpp"
#include "bridge.hpp"
#include "openosc/companion/signal_levels.hpp"
#include <atomic>
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "nimble/nimble_npl.h"

namespace openosc::companion {
class Bluetooth {
public:
    explicit Bluetooth(Bridge &bridge) : bridge_(bridge) {}
    bool enable(bool on, const char *name, uint32_t passkey, bool allowRepeatPairing = false);
    bool enabled() const { return enabled_.load(); }
    // A link that NimBLE announced, or one whose bonded central subscribed before that announcement.
    bool connected() const {
        return handle_.load() != BLE_HS_CONN_HANDLE_NONE || subscriber_.load() != BLE_HS_CONN_HANDLE_NONE;
    }
    // The connected central's RSSI in dBm, or SignalUnavailable.
    int8_t rssi() const { return enabled() && connected() ? rssi_.load() : SignalUnavailable; }
    void disconnect();
    void shutdown();
    void poll(uint32_t now);
private:
    static void synced();
    static void host(void *);
    static void sampleRssi(ble_npl_event *);
    static int event(ble_gap_event *, void *);
    static int access(uint16_t, uint16_t, ble_gatt_access_ctxt *, void *);
    void advertise();
    void queueAdvertising();
    void connectBridge(uint16_t handle);
    void unsubscribe(uint16_t handle);
    void connectionEnded(uint16_t handle);
    int repeatPairing(uint16_t handle);
    static constexpr uint32_t RepeatPairingWindowS = 60;
    inline static Bluetooth *current_ = nullptr;
    Bridge &bridge_;
    BleOutput output_;
    std::atomic<bool> enabled_{false}, synced_{false};
    // handle_ is the connection NimBLE announced with CONNECT; it drives the link lifecycle and RSSI.
    // subscriber_ is the connection subscribed to TX notifications. A bonded central restores its
    // subscription before CONNECT, so SCPI data follows subscriber_.
    std::atomic<uint16_t> handle_{BLE_HS_CONN_HANDLE_NONE}, subscriber_{BLE_HS_CONN_HANDLE_NONE};
    // Uptime second until which one repeat pairing may replace a bond; 0 when closed.
    std::atomic<uint32_t> repeatPairingUntil_{0};
    std::atomic<int8_t> rssi_{SignalUnavailable};
    static constexpr uint32_t RssiPeriodMs = 250;
    static constexpr uint32_t RssiValidMs = 1000; // Without a valid reading for this long, report none.
    SignalMedian<5> rssiReadings_; // On the NimBLE host task only.
    uint32_t lastRssiAt_ = 0;      // nowMs() of the last valid reading; on the NimBLE host task only.
    ble_npl_callout rssiTimer_{};
    ble_npl_event advertiseEvent_{};
    uint16_t notify_ = 0;
    uint8_t address_ = 0;
    uint32_t passkey_ = 0;
    bool initialized_ = false;
    bool rssiTimerReady_ = false;
};
}
