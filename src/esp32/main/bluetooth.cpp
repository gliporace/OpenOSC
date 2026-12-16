#include "bluetooth.hpp"
#include <algorithm>
#include <cstring>
#include "esp_log.h"
#include "esp_timer.h"
#include "host/ble_hs.h"
#include "host/ble_sm.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

extern "C" void ble_store_config_init(void);
namespace openosc::companion {
namespace {
// Nordic UART Service UUIDs, little-endian as required by NimBLE.
const ble_uuid128_t service = BLE_UUID128_INIT(0x9e,0xca,0xdc,0x24,0x0e,0xe5,0xa9,0xe0,0x93,0xf3,0xa3,0xb5,0x01,0x00,0x40,0x6e);
const ble_uuid128_t rx = BLE_UUID128_INIT(0x9e,0xca,0xdc,0x24,0x0e,0xe5,0xa9,0xe0,0x93,0xf3,0xa3,0xb5,0x02,0x00,0x40,0x6e);
const ble_uuid128_t tx = BLE_UUID128_INIT(0x9e,0xca,0xdc,0x24,0x0e,0xe5,0xa9,0xe0,0x93,0xf3,0xa3,0xb5,0x03,0x00,0x40,0x6e);
uint32_t nowMs() { return esp_timer_get_time() / 1000; }
// Uptime seconds: a 32-bit count wraps only after 136 years, so an expired window cannot reopen.
uint32_t nowS() { return esp_timer_get_time() / 1000000; }
const char *const Tag = "bluetooth";
}

bool Bluetooth::enable(bool on, const char *name, uint32_t pin, bool allowRepeatPairing) {
    if (on == enabled_) return true;
    if (!on) {
        enabled_ = false;
        repeatPairingUntil_ = 0;
        ble_gap_adv_stop();
        disconnect();
        return true;
    }
    repeatPairingUntil_ = allowRepeatPairing ? nowS() + RepeatPairingWindowS : 0;
    if (!initialized_) {
        if (nimble_port_init() != ESP_OK) return false;
        current_ = this;
        passkey_ = pin;
        ble_svc_gap_init(); ble_svc_gatt_init();
        ble_svc_gap_device_name_set(name);
        static ble_gatt_chr_def characteristics[3]{};
        characteristics[0].uuid = &rx.u;
        characteristics[0].access_cb = access;
        characteristics[0].arg = this;
        characteristics[0].flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_ENC | BLE_GATT_CHR_F_WRITE_AUTHEN;
        characteristics[1].uuid = &tx.u;
        characteristics[1].access_cb = access;
        characteristics[1].arg = this;
        characteristics[1].val_handle = &notify_;
        characteristics[1].flags = BLE_GATT_CHR_F_NOTIFY;
        static ble_gatt_svc_def services[2]{};
        services[0].type = BLE_GATT_SVC_TYPE_PRIMARY;
        services[0].uuid = &service.u;
        services[0].characteristics = characteristics;
        if (ble_gatts_count_cfg(services) || ble_gatts_add_svcs(services)) {
            nimble_port_deinit();
            current_ = nullptr;
            return false;
        }
        ble_hs_cfg.sync_cb = synced;
        ble_hs_cfg.sm_io_cap = BLE_HS_IO_DISPLAY_ONLY;
        ble_hs_cfg.sm_bonding = 1;
        ble_hs_cfg.sm_mitm = 1;
        ble_hs_cfg.sm_sc = 1;
        ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
        ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
        ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
        ble_store_config_init();
        ble_npl_event_init(&advertiseEvent_, [](ble_npl_event *event) {
            static_cast<Bluetooth *>(ble_npl_event_get_arg(event))->advertise();
        }, this);
        rssiTimerReady_ = ble_npl_callout_init(&rssiTimer_, nimble_port_get_dflt_eventq(), sampleRssi, this) == 0;
        initialized_ = true;
        enabled_ = true;
        nimble_port_freertos_init(host);
    } else {
        enabled_ = true;
        advertise();
    }
    return true;
}
void Bluetooth::disconnect() {
    auto handle = handle_.load();
    if (handle == BLE_HS_CONN_HANDLE_NONE) handle = subscriber_.load(); // Before its CONNECT.
    if (handle != BLE_HS_CONN_HANDLE_NONE) ble_gap_terminate(handle, BLE_ERR_REM_USER_CONN_TERM);
    bridge_.close(Bridge::Owner::Ble);
}
void Bluetooth::sampleRssi(ble_npl_event *event) {
    auto &self = *static_cast<Bluetooth *>(ble_npl_event_get_arg(event));
    const auto handle = self.handle_.load();
    if (!self.enabled() || handle == BLE_HS_CONN_HANDLE_NONE) return;
    // Read RSSI on the NimBLE host task so a controller timeout cannot stall the GPIO link. Single
    // readings swing with fading, so report the median of recent ones. Brief errors keep that level;
    // without a valid reading for RssiValidMs, the level becomes unavailable.
    int8_t value = SignalUnavailable;
    const bool valid = !ble_gap_conn_rssi(handle, &value) && signalValid(value);
    const auto now = nowMs(); // After the call, which may have waited for a controller timeout.
    if (!self.enabled() || self.handle_.load() != handle) return; // Ended or turned off meanwhile.
    if (valid) {
        self.lastRssiAt_ = now;
        self.rssi_ = self.rssiReadings_.add(value);
    } else if (now - self.lastRssiAt_ >= RssiValidMs) {
        self.rssiReadings_.clear();
        self.rssi_ = SignalUnavailable;
    }
    ble_npl_callout_reset(&self.rssiTimer_, ble_npl_time_ms_to_ticks32(RssiPeriodMs));
}
void Bluetooth::shutdown() {
    if (!initialized_) return;
    enable(false, nullptr, 0);
    if (rssiTimerReady_) ble_npl_callout_stop(&rssiTimer_);
    if (!nimble_port_stop()) {
        if (rssiTimerReady_) ble_npl_callout_deinit(&rssiTimer_);
        ble_npl_eventq_remove(nimble_port_get_dflt_eventq(), &advertiseEvent_);
        ble_npl_event_deinit(&advertiseEvent_);
        nimble_port_deinit();
    }
    // A host stop that timed out posts no DISCONNECT or TERM for the last link.
    handle_ = BLE_HS_CONN_HANDLE_NONE;
    subscriber_ = BLE_HS_CONN_HANDLE_NONE;
    rssi_ = SignalUnavailable;
    current_ = nullptr;
    initialized_ = false;
}
void Bluetooth::synced() {
    auto &self = *current_;
    self.synced_ = ble_hs_id_infer_auto(0, &self.address_) == 0;
    self.advertise();
}
void Bluetooth::host(void *) {
    nimble_port_run();
    nimble_port_freertos_deinit();
}
void Bluetooth::queueAdvertising() {
    // TERM and failed CONNECT can arrive before NimBLE releases the only connection slot.
    ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &advertiseEvent_);
}
void Bluetooth::advertise() {
    if (!synced_ || !enabled_ || handle_ != BLE_HS_CONN_HANDLE_NONE || subscriber_ != BLE_HS_CONN_HANDLE_NONE ||
        ble_gap_adv_active()) return;
    ble_hs_adv_fields fields{};
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.uuids128 = &service; fields.num_uuids128 = 1; fields.uuids128_is_complete = 1;
    if (ble_gap_adv_set_fields(&fields)) return;
    ble_hs_adv_fields scan{};
    scan.name = reinterpret_cast<const uint8_t *>(ble_svc_gap_device_name());
    scan.name_len = std::strlen(ble_svc_gap_device_name()); scan.name_is_complete = 1;
    ble_gap_adv_rsp_set_fields(&scan);
    ble_gap_adv_params params{};
    params.conn_mode = BLE_GAP_CONN_MODE_UND; params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    ble_gap_adv_start(address_, nullptr, BLE_HS_FOREVER, &params, event, this);
}
void Bluetooth::connectBridge(uint16_t handle) {
    ble_gap_conn_desc info{};
    if (!enabled_ || subscriber_ != handle || ble_gap_conn_find(handle, &info) || !info.sec_state.encrypted ||
        !info.sec_state.authenticated) return;
    if (bridge_.active(Bridge::Owner::Ble)) return;
    if (!bridge_.open(Bridge::Owner::Ble, nowMs())) {
        ble_gap_terminate(handle, BLE_ERR_REM_USER_CONN_TERM);
        return;
    }

    // Shorter connection intervals reduce the cost of acknowledged SCPI writes.
    constexpr auto interval = BLE_GAP_CONN_ITVL_MS(15);
    if (info.conn_itvl > interval || info.conn_latency) {
        ble_gap_upd_params params{};
        params.itvl_min = params.itvl_max = std::min<uint16_t>(info.conn_itvl, interval);
        params.supervision_timeout = info.supervision_timeout;
        ble_gap_update_params(handle, &params); // The central may keep its original settings.
    }
}
void Bluetooth::unsubscribe(uint16_t handle) {
    if (subscriber_.compare_exchange_strong(handle, BLE_HS_CONN_HANDLE_NONE)) bridge_.close(Bridge::Owner::Ble);
}
void Bluetooth::connectionEnded(uint16_t handle) {
    unsubscribe(handle);
    if (handle_.compare_exchange_strong(handle, BLE_HS_CONN_HANDLE_NONE)) {
        rssi_ = SignalUnavailable;
        if (rssiTimerReady_) ble_npl_callout_stop(&rssiTimer_);
    }
}
int Bluetooth::repeatPairing(uint16_t handle) {
    // The central still has a bond here and pairs again, usually because its user removed the device.
    // The request is not authenticated yet, so the old bond may go only within the window that an
    // explicit Bluetooth Off -> On on the instrument opened. Each window allows one attempt. The new
    // pairing still needs the passkey shown on the instrument.
    const auto until = repeatPairingUntil_.exchange(0);
    ble_gap_conn_desc peer{};
    if (!enabled_ || !until || nowS() >= until || ble_gap_conn_find(handle, &peer))
        return BLE_GAP_REPEAT_PAIRING_IGNORE;
    if (ble_store_util_delete_peer(&peer.peer_id_addr)) return BLE_GAP_REPEAT_PAIRING_IGNORE;
    // NimBLE asks again if the bond is still there; the closed window then ignores it.
    return BLE_GAP_REPEAT_PAIRING_RETRY;
}
int Bluetooth::event(ble_gap_event *e, void *context) {
    auto &self = *static_cast<Bluetooth *>(context);
    switch (e->type) {
    case BLE_GAP_EVENT_CONNECT:
        // NimBLE reports CONNECT only after reading the central's version and features. A bonded central's
        // encryption and restored subscription (BLE_GAP_SUBSCRIBE_REASON_RESTORE) can arrive first.
        if (!e->connect.status) {
            const auto handle = e->connect.conn_handle;
            if (!self.enabled_) { ble_gap_terminate(handle, BLE_ERR_REM_USER_CONN_TERM); break; }
            self.rssi_ = SignalUnavailable;
            self.rssiReadings_.clear();
            self.lastRssiAt_ = nowMs();
            self.handle_ = handle;
            if (self.rssiTimerReady_) ble_npl_callout_reset(&self.rssiTimer_, 1);
            ble_gap_conn_desc info{};
            if (!ble_gap_conn_find(handle, &info) && !info.sec_state.encrypted) ble_gap_security_initiate(handle);
        } else self.queueAdvertising();
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        self.connectionEnded(e->disconnect.conn.conn_handle);
        self.advertise();
        break;
    case BLE_GAP_EVENT_ADV_COMPLETE: self.advertise(); break;
    case BLE_GAP_EVENT_SUBSCRIBE: {
        const auto handle = e->subscribe.conn_handle;
        if (e->subscribe.reason == BLE_GAP_SUBSCRIBE_REASON_TERM) {
            self.connectionEnded(handle);
            if (!self.connected()) self.queueAdvertising();
        } else if (e->subscribe.attr_handle == self.notify_) {
            if (e->subscribe.cur_notify && self.enabled_) {
                self.subscriber_ = handle;
                self.connectBridge(handle);
            } else self.unsubscribe(handle);
        }
        break;
    }
    case BLE_GAP_EVENT_ENC_CHANGE: self.connectBridge(e->enc_change.conn_handle); break;
    case BLE_GAP_EVENT_REPEAT_PAIRING: return self.repeatPairing(e->repeat_pairing.conn_handle);
    case BLE_GAP_EVENT_PASSKEY_ACTION:
        if (e->passkey.params.action == BLE_SM_IOACT_DISP) {
            ble_sm_io io{};
            io.action = BLE_SM_IOACT_DISP; io.passkey = self.passkey_;
            ble_sm_inject_io(e->passkey.conn_handle, &io);
        }
        break;
    default: break;
    }
    return 0;
}
int Bluetooth::access(uint16_t handle, uint16_t, ble_gatt_access_ctxt *ctxt, void *context) {
    auto &self = *static_cast<Bluetooth *>(context);
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR || handle != self.subscriber_ || !self.enabled_)
        return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
    uint8_t bytes[512];
    uint16_t count = 0;
    if (ble_hs_mbuf_to_flat(ctxt->om, bytes, sizeof bytes, &count) || self.bridge_.space(Bridge::Owner::Ble) < count)
        return BLE_ATT_ERR_INSUFFICIENT_RES;
    return self.bridge_.input(Bridge::Owner::Ble, bytes, count, nowMs()) == count ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}
void Bluetooth::poll(uint32_t now) {
    const auto handle = subscriber_.load();
    if (!enabled_ || handle == BLE_HS_CONN_HANDLE_NONE) return;
    if (!bridge_.hasOutput(Bridge::Owner::Ble)) return;
    const auto mtu = ble_att_mtu(handle);
    const auto result = output_.poll(bridge_, mtu > 3 ? mtu - 3 : 1, now, [&](const uint8_t *bytes, size_t count) {
        // Without an ATT channel, or once the host has replaced the connection, nothing is sent.
        if (mtu < 4 || subscriber_.load() != handle) return BLE_HS_ENOTCONN;
        auto *packet = ble_hs_mbuf_from_flat(bytes, count);
        return packet ? ble_gatts_notify_custom(handle, notify_, packet) : BLE_HS_ENOMEM; // Takes the packet.
    });
    if (result != BleOutput::Result::Stalled) return;
    const auto failure = output_.failure();
    if (!bridge_.close(Bridge::Owner::Ble, failure.session)) return; // Replaced meanwhile.
    ESP_LOGW(Tag, "Notifications stalled for %lu ms (%lu attempts, error %d); disconnecting",
             (unsigned long)BleOutput::StallMs, (unsigned long)failure.attempts, failure.code);
    if (subscriber_.load() == handle) ble_gap_terminate(handle, BLE_ERR_REM_USER_CONN_TERM);
}
}
