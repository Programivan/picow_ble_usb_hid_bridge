/*
 * Copyright (C) 2020 BlueKitchen GmbH
 * Dual-device BLE-to-USB HID bridge modification (2 concurrent HOGP peripherals).
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name of the copyright holders nor the names of
 *    contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 * 4. Any redistribution, use, or modification is done solely for
 *    personal benefit and not for any commercial purpose or for
 *    monetary gain.
 *
 * THIS SOFTWARE IS PROVIDED BY BLUEKITCHEN GMBH AND CONTRIBUTORS
 * ``AS IS'' AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL BLUEKITCHEN
 * GMBH OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#define BTSTACK_FILE__ "hog_host_demo.c"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include <btstack_tlv.h>

#include "btstack_config.h"
#include "btstack.h"

#include "hog_host_demo.h"
#include "bt_example_common.h"
#include "hardware/gpio.h"
#include "pico/cyw43_arch.h"
#include "Common.h"

//--------------------------------------------------------------------+
// CONSTANTS & TYPES
//--------------------------------------------------------------------+
#define CONNECTION_TIMEOUT_MS    3000  // 3 seconds for LE connection creation
#define HANDSHAKE_TIMEOUT_MS     15000 // 15 seconds for pairing/encryption + HIDS discovery
#define SCAN_TIMEOUT_MS          5000  // 5 seconds for scan refresh
#define RECONNECT_DELAY_MS       300   // 300 ms recovery delay after disconnection
#define LED_TIMER_INTERVAL_MS    200   // 200 ms base tick for LED & bond-reset button

// Optional bond-reset pin: hold GP15 (physical pin 20) to GND (pin 18) for ~1 second
// to wipe all saved pairings and connect a fresh pair of BLE devices.
#define BOND_RESET_GPIO          15
#define BOND_RESET_HOLD_TICKS    5     // 5 * 200 ms = 1.0 s

// Connection parameters requested once each link is encrypted (12.5-15 ms interval)
#define CONN_INTERVAL_MIN_UNITS  10    // x 1.25 ms = 12.5 ms
#define CONN_INTERVAL_MAX_UNITS  12    // x 1.25 ms = 15 ms
#define CONN_LATENCY_EVENTS      0     // no skipped connection events
#define CONN_TIMEOUT_UNITS       300   // x 10 ms = 3 s supervision timeout

// TLV tag storing the array of bonded_device_t[MAX_BLE_DEVICES]
#define TLV_TAG_HOGD_V2 ((((uint32_t) 'H') << 24) | (((uint32_t) 'O') << 16) | (((uint32_t) 'G') << 8) | '2')

#define MAX_PENDING_RPA_LOOKUPS  8

typedef struct {
    bd_addr_t addr;
    bool has_hid_service;
    bool in_use;
} pending_rpa_lookup_t;

typedef struct {
    bd_addr_t addr;
    bd_addr_type_t addr_type;
} le_device_addr_t;

typedef struct {
    uint8_t valid;
    bd_addr_type_t addr_type;
    bd_addr_t addr;
} bonded_device_t;

typedef enum {
    SLOT_IDLE = 0,
    SLOT_W4_CONNECTED,
    SLOT_W4_ENCRYPTED,
    SLOT_W4_HID_CLIENT_CONNECTED,
    SLOT_READY,
} slot_state_t;

typedef struct {
    bool active;
    slot_state_t state;
    hci_con_handle_t con_handle;
    uint16_t hids_cid;
    le_device_addr_t target;
    le_device_addr_t identity;
    bool has_identity;
    uint8_t desc_buf[MAX_HID_DESC_SIZE];
    uint16_t desc_len;
    bool desc_ready;
} hid_slot_t;

//--------------------------------------------------------------------+
// GLOBAL & STATIC VARIABLES
//--------------------------------------------------------------------+
static hid_slot_t slots[MAX_BLE_DEVICES];
static bonded_device_t bonded_devices[MAX_BLE_DEVICES];
static hid_protocol_mode_t protocol_mode = HID_PROTOCOL_MODE_REPORT;

static int connecting_slot = -1; // -1 if no gap_connect() is currently pending
static bool is_scanning = false;
static bool btstack_working = false;

static pending_rpa_lookup_t pending_rpa_lookups[MAX_PENDING_RPA_LOOKUPS];
static uint8_t pending_rpa_lookup_index = 0;

// Shared pool for BTstack hids_client (2 KB per device).
// Once a slot reaches READY, its descriptor is copied into slots[slot].desc_buf
// under CMN spinlock so Core 0 never races with BTstack internal memmove().
static uint8_t hid_descriptor_storage[MAX_BLE_DEVICES * MAX_HID_DESC_SIZE];

static btstack_timer_source_t scan_connect_timer;
static btstack_timer_source_t reconnect_timer;
static btstack_timer_source_t led_timer;

static btstack_packet_callback_registration_t hci_event_callback_registration;
static btstack_packet_callback_registration_t sm_event_callback_registration;

static const btstack_tlv_t *btstack_tlv_singleton_impl;
static void *btstack_tlv_singleton_context;

extern volatile bool g_usb_reinit_request;
extern volatile bool g_ble_cmd_status;
extern volatile bool g_ble_cmd_clear_bonds;

static uint32_t dbg_adv_total = 0;
static uint32_t dbg_adv_hid = 0;

//--------------------------------------------------------------------+
// FUNCTION PROTOTYPES
//--------------------------------------------------------------------+
void ble_host_main(void);
bool copy_ble_hid_report_descriptor(uint8_t slot, uint8_t *dst_buf, uint16_t dst_max, uint16_t *out_len);
void ble_get_status_snapshot(ST_BLE_STATUS_SNAP *out_snap);

int btstack_main(int argc, const char *argv[]);

static void packet_handler(uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size);
static void sm_packet_handler(uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size);
static void handle_gatt_client_event(uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size);

static void load_bonded_devices(void);
static void save_bonded_devices(void);
static void clear_bond_for_slot(int slot, bool delete_gap_bond);
static void clear_all_bonds(void);

static void reset_slot(int slot);
static int find_slot_by_con_handle(hci_con_handle_t con_handle);
static int find_slot_by_hids_cid(uint16_t hids_cid);
static int find_active_slot_by_addr(const bd_addr_t addr);
static int find_bonded_slot_by_addr(const bd_addr_t addr);
static int find_free_unbonded_slot(void);
static bool has_free_slot(void);
static bool has_free_bonded_slot(void);
static bool any_slot_handshaking(void);
static int count_ready_slots(void);
static bool snapshot_descriptor_for_slot(int slot);

static void update_scanning(void);
static void stop_scanning(void);
static void start_connect_slot(int slot, const bd_addr_t addr, bd_addr_type_t addr_type);
static void hog_scan_timeout(btstack_timer_source_t *ts);
static void hog_connection_timeout(btstack_timer_source_t *ts);
static void hog_handshake_timeout(btstack_timer_source_t *ts);
static void start_handshake_timer(int slot);
static void start_hids_discovery(int slot);
static void hog_reconnect_timeout(btstack_timer_source_t *ts);
static void schedule_reconnect_check(void);
static void disconnect_slot(int slot);
static void request_hid_connection_parameters(hci_con_handle_t con_handle);

static bool is_resolvable_private_address(bd_addr_type_t addr_type, const bd_addr_t addr);
static bool adv_event_contains_hid_service(const uint8_t *packet);
static bool is_rpa_lookup_pending(const bd_addr_t addr);
static void clear_all_pending_rpa_lookups(void);
static void clear_pending_rpa_lookup(const bd_addr_t addr);
static void track_pending_rpa_lookup(const bd_addr_t addr, bool has_hid_service);
static bool get_and_clear_pending_rpa_has_hid_service(const bd_addr_t addr);

static void hid_handle_input_report(int slot, uint8_t service_index, uint8_t report_id, const uint8_t *report, uint16_t report_len);
static void led_timer_handler(btstack_timer_source_t *ts);

//--------------------------------------------------------------------+
// PUBLIC APIs & ENTRY POINTS
//--------------------------------------------------------------------+
void ble_host_main(void)
{
    (void)ble_bridge_bt_example_init();
    ble_bridge_bt_example_main();
    btstack_run_loop_execute();
}

// Safely copy a slot's cached HID Report Descriptor for Core 0 USB enumeration.
bool copy_ble_hid_report_descriptor(uint8_t slot, uint8_t *dst_buf, uint16_t dst_max, uint16_t *out_len)
{
    if (slot >= MAX_BLE_DEVICES || dst_buf == NULL || out_len == NULL) {
        return false;
    }

    bool ok = false;
    CMN_EntrySpinLock();
    if (slots[slot].desc_ready && slots[slot].desc_len > 0 && slots[slot].desc_len <= dst_max) {
        memcpy(dst_buf, slots[slot].desc_buf, slots[slot].desc_len);
        *out_len = slots[slot].desc_len;
        ok = true;
    }
    CMN_ExitSpinLock();
    return ok;
}

void ble_get_status_snapshot(ST_BLE_STATUS_SNAP *out_snap)
{
    if (out_snap == NULL) return;

    CMN_EntrySpinLock();
    out_snap->bt_ready = btstack_working;
    out_snap->scanning = is_scanning;
    out_snap->connecting_slot = (int8_t)connecting_slot;
    out_snap->ready_count = (uint8_t)count_ready_slots();
    out_snap->adv_total = dbg_adv_total;
    out_snap->adv_hid = dbg_adv_hid;
    for (int i = 0; i < MAX_BLE_DEVICES; i++) {
        ST_BLE_SLOT_INFO *dst = &out_snap->slots[i];
        dst->active = slots[i].active;
        dst->state = (uint8_t)slots[i].state;
        dst->con_handle = slots[i].con_handle;
        dst->hids_cid = slots[i].hids_cid;
        dst->desc_len = slots[i].desc_len;
        dst->has_bond = (bonded_devices[i].valid != 0);
        dst->addr_type = slots[i].active ? (uint8_t)slots[i].target.addr_type : (uint8_t)bonded_devices[i].addr_type;
        memcpy(dst->addr, slots[i].has_identity ? slots[i].identity.addr : slots[i].target.addr, 6);
        memcpy(dst->bond_addr, bonded_devices[i].addr, 6);
    }
    CMN_ExitSpinLock();
}

//--------------------------------------------------------------------+
// INITIALIZATION
//--------------------------------------------------------------------+
int btstack_main(int argc, const char *argv[])
{
    (void)argc;
    (void)argv;

    for (int i = 0; i < MAX_BLE_DEVICES; i++) {
        reset_slot(i);
        memset(&bonded_devices[i], 0, sizeof(bonded_devices[i]));
    }

    // NOTE: GP15 is KEY_A on Waveshare Pico-LCD-1.3; bond reset is handled on
    // Core 0 via holding KEY_Y (GP21) for ~1.2s (or sending 'c' over USB CDC).

    l2cap_init();

    // Setup SM: No Input No Output (Just Works + Secure Connections + Bonding)
    sm_init();
    sm_set_io_capabilities(IO_CAPABILITY_NO_INPUT_NO_OUTPUT);
    sm_set_authentication_requirements(SM_AUTHREQ_SECURE_CONNECTION | SM_AUTHREQ_BONDING);

    gatt_client_init();

    // Setup ATT server - needed if LE Peripheral does ATT queries on its own
    att_server_init(profile_data, NULL, NULL);

    hids_client_init(hid_descriptor_storage, sizeof(hid_descriptor_storage));

    hci_event_callback_registration.callback = &packet_handler;
    hci_add_event_handler(&hci_event_callback_registration);

    sm_event_callback_registration.callback = &sm_packet_handler;
    sm_add_event_handler(&sm_event_callback_registration);

    btstack_working = false;

    btstack_run_loop_set_timer_handler(&led_timer, &led_timer_handler);
    btstack_run_loop_set_timer(&led_timer, LED_TIMER_INTERVAL_MS);
    btstack_run_loop_add_timer(&led_timer);

    hci_power_control(HCI_POWER_ON);
    return 0;
}

//--------------------------------------------------------------------+
// BONDING STORAGE (TLV)
//--------------------------------------------------------------------+
static void load_bonded_devices(void)
{
    btstack_tlv_get_instance(&btstack_tlv_singleton_impl, &btstack_tlv_singleton_context);
    if (!btstack_tlv_singleton_impl) {
        return;
    }

    int len = btstack_tlv_singleton_impl->get_tag(btstack_tlv_singleton_context,
                                                  TLV_TAG_HOGD_V2,
                                                  (uint8_t *)bonded_devices,
                                                  sizeof(bonded_devices));
    if (len == (int)sizeof(bonded_devices)) {
        for (int i = 0; i < MAX_BLE_DEVICES; i++) {
            if (bonded_devices[i].valid) {
                BLE_LOG("Loaded bond slot %d: %s (type %u)\n",
                        i, bd_addr_to_str(bonded_devices[i].addr), bonded_devices[i].addr_type);
            }
        }
    } else {
        memset(bonded_devices, 0, sizeof(bonded_devices));
        BLE_LOG("No saved dual-slot bonds found (fresh pairing mode)\n");
    }
}

static void save_bonded_devices(void)
{
    btstack_tlv_get_instance(&btstack_tlv_singleton_impl, &btstack_tlv_singleton_context);
    if (!btstack_tlv_singleton_impl) {
        return;
    }
    btstack_tlv_singleton_impl->store_tag(btstack_tlv_singleton_context,
                                          TLV_TAG_HOGD_V2,
                                          (const uint8_t *)bonded_devices,
                                          sizeof(bonded_devices));
}

static void clear_bond_for_slot(int slot, bool delete_gap_bond)
{
    if (slot < 0 || slot >= MAX_BLE_DEVICES) return;

    if (delete_gap_bond) {
        if (bonded_devices[slot].valid) {
            gap_delete_bonding(bonded_devices[slot].addr_type, bonded_devices[slot].addr);
        }
        if (slots[slot].active) {
            gap_delete_bonding(slots[slot].target.addr_type, slots[slot].target.addr);
            if (slots[slot].has_identity) {
                gap_delete_bonding(slots[slot].identity.addr_type, slots[slot].identity.addr);
            }
        }
    }

    memset(&bonded_devices[slot], 0, sizeof(bonded_devices[slot]));
    save_bonded_devices();
    BLE_LOG("Slot %d bond cleared\n", slot);
}

static void clear_all_bonds(void)
{
    BLE_LOG("Clearing ALL saved bonds and disconnecting active slots...\n");

    for (int i = 0; i < MAX_BLE_DEVICES; i++) {
        if (bonded_devices[i].valid) {
            gap_delete_bonding(bonded_devices[i].addr_type, bonded_devices[i].addr);
            memset(&bonded_devices[i], 0, sizeof(bonded_devices[i]));
        }
        if (slots[i].active) {
            gap_delete_bonding(slots[i].target.addr_type, slots[i].target.addr);
            if (slots[i].has_identity) {
                gap_delete_bonding(slots[i].identity.addr_type, slots[i].identity.addr);
            }
        }
    }

    btstack_tlv_get_instance(&btstack_tlv_singleton_impl, &btstack_tlv_singleton_context);
    if (btstack_tlv_singleton_impl) {
        btstack_tlv_singleton_impl->delete_tag(btstack_tlv_singleton_context, TLV_TAG_HOGD_V2);
    }

    if (connecting_slot >= 0) {
        btstack_run_loop_remove_timer(&scan_connect_timer);
        gap_connect_cancel();
        reset_slot(connecting_slot);
        connecting_slot = -1;
    }

    for (int i = 0; i < MAX_BLE_DEVICES; i++) {
        if (slots[i].active && slots[i].con_handle != HCI_CON_HANDLE_INVALID) {
            gap_disconnect(slots[i].con_handle);
        }
    }

    clear_all_pending_rpa_lookups();
    schedule_reconnect_check();
}

//--------------------------------------------------------------------+
// SLOT HELPERS
//--------------------------------------------------------------------+
static void reset_slot(int slot)
{
    if (slot < 0 || slot >= MAX_BLE_DEVICES) return;

    CMN_EntrySpinLock();
    slots[slot].active = false;
    slots[slot].state = SLOT_IDLE;
    slots[slot].con_handle = HCI_CON_HANDLE_INVALID;
    slots[slot].hids_cid = 0;
    memset(&slots[slot].target, 0, sizeof(slots[slot].target));
    memset(&slots[slot].identity, 0, sizeof(slots[slot].identity));
    slots[slot].has_identity = false;
    slots[slot].desc_len = 0;
    slots[slot].desc_ready = false;
    CMN_ExitSpinLock();
}

static int find_slot_by_con_handle(hci_con_handle_t con_handle)
{
    if (con_handle == HCI_CON_HANDLE_INVALID) return -1;
    for (int i = 0; i < MAX_BLE_DEVICES; i++) {
        if (slots[i].active && slots[i].con_handle == con_handle) {
            return i;
        }
    }
    return -1;
}

static int find_slot_by_hids_cid(uint16_t hids_cid)
{
    if (hids_cid == 0) return -1;
    for (int i = 0; i < MAX_BLE_DEVICES; i++) {
        if (slots[i].active && slots[i].hids_cid == hids_cid) {
            return i;
        }
    }
    return -1;
}

static int find_active_slot_by_addr(const bd_addr_t addr)
{
    for (int i = 0; i < MAX_BLE_DEVICES; i++) {
        if (!slots[i].active) continue;
        if (memcmp(slots[i].target.addr, addr, 6) == 0) return i;
        if (slots[i].has_identity && memcmp(slots[i].identity.addr, addr, 6) == 0) return i;
    }
    return -1;
}

static int find_bonded_slot_by_addr(const bd_addr_t addr)
{
    for (int i = 0; i < MAX_BLE_DEVICES; i++) {
        if (bonded_devices[i].valid && memcmp(bonded_devices[i].addr, addr, 6) == 0) {
            return i;
        }
    }
    return -1;
}

static int find_free_unbonded_slot(void)
{
    for (int i = 0; i < MAX_BLE_DEVICES; i++) {
        if (!slots[i].active && !bonded_devices[i].valid) {
            return i;
        }
    }
    return -1;
}

static bool has_free_slot(void)
{
    for (int i = 0; i < MAX_BLE_DEVICES; i++) {
        if (!slots[i].active) return true;
    }
    return false;
}

static bool has_free_bonded_slot(void)
{
    for (int i = 0; i < MAX_BLE_DEVICES; i++) {
        if (!slots[i].active && bonded_devices[i].valid) return true;
    }
    return false;
}

static bool any_slot_handshaking(void)
{
    for (int i = 0; i < MAX_BLE_DEVICES; i++) {
        if (slots[i].active && slots[i].state != SLOT_READY) {
            return true;
        }
    }
    return false;
}

static int count_ready_slots(void)
{
    int count = 0;
    for (int i = 0; i < MAX_BLE_DEVICES; i++) {
        if (slots[i].active && slots[i].state == SLOT_READY) {
            count++;
        }
    }
    return count;
}

static bool snapshot_descriptor_for_slot(int slot)
{
    if (slot < 0 || slot >= MAX_BLE_DEVICES) return false;
    uint16_t len = hids_client_descriptor_storage_get_descriptor_len(slots[slot].hids_cid, 0);
    const uint8_t *data = hids_client_descriptor_storage_get_descriptor_data(slots[slot].hids_cid, 0);
    if (data == NULL || len == 0) {
        return false;
    }
    if (len > MAX_HID_DESC_SIZE) {
        BLE_LOG("Slot %d HID descriptor too large (%u > %u), truncating!\n", slot, len, MAX_HID_DESC_SIZE);
        len = MAX_HID_DESC_SIZE;
    }

    CMN_EntrySpinLock();
    memcpy(slots[slot].desc_buf, data, len);
    slots[slot].desc_len = len;
    slots[slot].desc_ready = true;
    CMN_ExitSpinLock();

    BLE_LOG("Slot %d cached HID descriptor (%u bytes)\n", slot, len);
    return true;
}

//--------------------------------------------------------------------+
// EVENT HANDLERS
//--------------------------------------------------------------------+
static void packet_handler(uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size)
{
    UNUSED(channel);
    UNUSED(size);

    if (packet_type != HCI_EVENT_PACKET) return;

    uint8_t event = hci_event_packet_get_type(packet);
    switch (event) {
        case BTSTACK_EVENT_STATE:
            if (btstack_event_state_get_state(packet) != HCI_STATE_WORKING) break;
            btstack_working = true;
            load_bonded_devices();
            update_scanning();
            break;

        case GAP_EVENT_ADVERTISING_REPORT:
        {
            dbg_adv_total++;
            if (connecting_slot >= 0 || any_slot_handshaking() || !has_free_slot()) break;

            uint8_t adv_event_type = gap_event_advertising_report_get_advertising_event_type(packet);
            if (adv_event_type == 0x02 || adv_event_type == 0x03) break;

            bd_addr_t adv_addr;
            gap_event_advertising_report_get_address(packet, adv_addr);
            bd_addr_type_t raw_addr_type = gap_event_advertising_report_get_address_type(packet);
            bd_addr_type_t adv_addr_type = (bd_addr_type_t)(raw_addr_type & 1);
            bool has_hid_service = adv_event_contains_hid_service(packet);
            if (has_hid_service) dbg_adv_hid++;

            // Ignore devices already connected in any slot
            if (find_active_slot_by_addr(adv_addr) >= 0) break;

            // 1. If RPA and we have at least one disconnected bonded slot, try IRK resolution first
            if (has_free_bonded_slot() && is_resolvable_private_address(adv_addr_type, adv_addr)) {
                if (!is_rpa_lookup_pending(adv_addr)) {
                    track_pending_rpa_lookup(adv_addr, has_hid_service);
                    sm_address_resolution_lookup(adv_addr_type, adv_addr);
                }
                break;
            }

            // 2. Direct match with a bonded identity address (Public / Static Random)
            int bonded_slot = find_bonded_slot_by_addr(adv_addr);
            if (bonded_slot >= 0) {
                if (!slots[bonded_slot].active) {
                    BLE_LOG("Found bonded slot %d device %s (evt=%u), connecting...\n",
                            bonded_slot, bd_addr_to_str(adv_addr), adv_event_type);
                    start_connect_slot(bonded_slot, adv_addr, adv_addr_type);
                }
                break;
            }

            // 3. New HID device advertisement -> assign to a free unbonded slot
            if (has_hid_service) {
                int free_slot = find_free_unbonded_slot();
                if (free_slot >= 0) {
                    BLE_LOG("Found new HID device %s (type=%u evt=%u) -> slot %d\n",
                            bd_addr_to_str(adv_addr), adv_addr_type, adv_event_type, free_slot);
                    start_connect_slot(free_slot, adv_addr, adv_addr_type);
                } else {
                    static uint32_t last_full_log_ms = 0;
                    uint32_t now = btstack_run_loop_get_time_ms();
                    if (now - last_full_log_ms > 2000) {
                        last_full_log_ms = now;
                        BLE_LOG("HID adv %s (type=%u evt=%u) ignored: all free slots are bonded (send 'c' or hold Y to clear)\n",
                                bd_addr_to_str(adv_addr), adv_addr_type, adv_event_type);
                    }
                }
            }
            break;
        }

        case HCI_EVENT_DISCONNECTION_COMPLETE:
        {
            hci_con_handle_t handle = hci_event_disconnection_complete_get_connection_handle(packet);
            uint8_t reason = hci_event_disconnection_complete_get_reason(packet);
            int slot = find_slot_by_con_handle(handle);

            BLE_LOG("Disconnected (handle=0x%04x, slot=%d, reason=0x%02x). Ready slots left: %d\n",
                    handle, slot, reason, (slot >= 0 && slots[slot].state == SLOT_READY) ? count_ready_slots() - 1 : count_ready_slots());

            if (slot >= 0) {
                if (connecting_slot == slot) {
                    connecting_slot = -1;
                    btstack_run_loop_remove_timer(&scan_connect_timer);
                } else if (slots[slot].state != SLOT_READY) {
                    btstack_run_loop_remove_timer(&scan_connect_timer);
                }
                CMN_ClearQueue(CMN_QUE_KIND_HID_RPT_0 + slot);
                reset_slot(slot);
            }

            clear_all_pending_rpa_lookups();
            schedule_reconnect_check();
            break;
        }

        case HCI_EVENT_META_GAP:
        {
            if (hci_event_gap_meta_get_subevent_code(packet) != GAP_SUBEVENT_LE_CONNECTION_COMPLETE) break;
            if (connecting_slot < 0) break;

            int slot = connecting_slot;
            connecting_slot = -1;
            btstack_run_loop_remove_timer(&scan_connect_timer);

            uint8_t status = gap_subevent_le_connection_complete_get_status(packet);
            if (status != ERROR_CODE_SUCCESS) {
                BLE_LOG("Slot %d LE connection failed (status 0x%02x)\n", slot, status);
                reset_slot(slot);
                update_scanning();
                break;
            }

            slots[slot].con_handle = gap_subevent_le_connection_complete_get_connection_handle(packet);
            slots[slot].state = SLOT_W4_ENCRYPTED;
            start_handshake_timer(slot);
            BLE_LOG("Slot %d connected (handle=0x%04x), requesting pairing/encryption...\n",
                    slot, slots[slot].con_handle);
            sm_request_pairing(slots[slot].con_handle);
            break;
        }

        default:
            break;
    }
}

static void sm_packet_handler(uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size)
{
    UNUSED(channel);
    UNUSED(size);

    if (packet_type != HCI_EVENT_PACKET) return;

    switch (hci_event_packet_get_type(packet)) {
        case SM_EVENT_JUST_WORKS_REQUEST:
            BLE_LOG("Just works requested\n");
            sm_just_works_confirm(sm_event_just_works_request_get_handle(packet));
            break;

        case SM_EVENT_NUMERIC_COMPARISON_REQUEST:
            BLE_LOG("Confirming numeric comparison: %06" PRIu32 "\n",
                    sm_event_numeric_comparison_request_get_passkey(packet));
            sm_numeric_comparison_confirm(sm_event_numeric_comparison_request_get_handle(packet));
            break;

        case SM_EVENT_PASSKEY_DISPLAY_NUMBER:
            BLE_LOG("Display Passkey: %06" PRIu32 "\n",
                    sm_event_passkey_display_number_get_passkey(packet));
            break;

        case SM_EVENT_IDENTITY_RESOLVING_SUCCEEDED:
        {
            bd_addr_t resolved_identity_addr;
            bd_addr_t rpa_addr;
            sm_event_identity_resolving_succeeded_get_identity_address(packet, resolved_identity_addr);
            bd_addr_type_t resolved_identity_type = sm_event_identity_resolving_succeeded_get_identity_addr_type(packet);
            sm_event_identity_resolving_succeeded_get_address(packet, rpa_addr);
            bd_addr_type_t rpa_addr_type = (bd_addr_type_t)(sm_event_identity_resolving_succeeded_get_addr_type(packet) & 1);

            clear_pending_rpa_lookup(rpa_addr);

            BLE_LOG("SM: RPA %s resolved to identity %s (type %u)\n",
                    bd_addr_to_str(rpa_addr), bd_addr_to_str(resolved_identity_addr), resolved_identity_type);

            if (connecting_slot >= 0 || any_slot_handshaking()) break;
            if (find_active_slot_by_addr(resolved_identity_addr) >= 0) break;

            int bonded_slot = find_bonded_slot_by_addr(resolved_identity_addr);
            if (bonded_slot >= 0 && !slots[bonded_slot].active) {
                BLE_LOG("Resolved RPA matches bonded slot %d! Connecting...\n", bonded_slot);
                start_connect_slot(bonded_slot, rpa_addr, rpa_addr_type);
            }
            break;
        }

        case SM_EVENT_IDENTITY_RESOLVING_FAILED:
        {
            bd_addr_t rpa_addr;
            sm_event_identity_resolving_failed_get_address(packet, rpa_addr);
            bd_addr_type_t rpa_addr_type = (bd_addr_type_t)(sm_event_identity_resolving_failed_get_addr_type(packet) & 1);
            bool adv_had_hid = get_and_clear_pending_rpa_has_hid_service(rpa_addr);

            if (adv_had_hid && connecting_slot < 0 && !any_slot_handshaking()) {
                int free_slot = find_free_unbonded_slot();
                if (free_slot >= 0) {
                    BLE_LOG("SM: Unresolved RPA %s has HID service -> new device on slot %d\n",
                            bd_addr_to_str(rpa_addr), free_slot);
                    start_connect_slot(free_slot, rpa_addr, rpa_addr_type);
                }
            }
            break;
        }

        case SM_EVENT_IDENTITY_CREATED:
        {
            hci_con_handle_t handle = sm_event_identity_created_get_handle(packet);
            int slot = find_slot_by_con_handle(handle);
            bd_addr_t identity_addr;
            sm_event_identity_created_get_identity_address(packet, identity_addr);
            bd_addr_type_t identity_addr_type = (bd_addr_type_t)(sm_event_identity_created_get_identity_addr_type(packet) & 1);

            BLE_LOG("SM: Identity created for slot %d: %s (type %u)\n",
                    slot, bd_addr_to_str(identity_addr), identity_addr_type);

            if (slot >= 0) {
                memcpy(slots[slot].identity.addr, identity_addr, 6);
                slots[slot].identity.addr_type = identity_addr_type;
                slots[slot].has_identity = true;
            }
            break;
        }

        case SM_EVENT_PAIRING_COMPLETE:
        {
            hci_con_handle_t handle = sm_event_pairing_complete_get_handle(packet);
            uint8_t status = sm_event_pairing_complete_get_status(packet);
            int slot = find_slot_by_con_handle(handle);
            if (slot < 0) break;

            switch (status) {
                case ERROR_CODE_SUCCESS:
                    BLE_LOG("Slot %d pairing complete, searching HID service...\n", slot);
                    request_hid_connection_parameters(handle);
                    start_hids_discovery(slot);
                    break;

                case ERROR_CODE_PIN_OR_KEY_MISSING:
                case ERROR_CODE_AUTHENTICATION_FAILURE:
                    BLE_LOG("Slot %d pairing failed (status 0x%02x). Clearing slot bond...\n", slot, status);
                    clear_bond_for_slot(slot, true);
                    disconnect_slot(slot);
                    break;

                default:
                    BLE_LOG("Slot %d pairing failed (status 0x%02x)\n", slot, status);
                    disconnect_slot(slot);
                    break;
            }
            break;
        }

        case SM_EVENT_REENCRYPTION_COMPLETE:
        {
            hci_con_handle_t handle = sm_event_reencryption_complete_get_handle(packet);
            uint8_t status = sm_event_reencryption_complete_get_status(packet);
            int slot = find_slot_by_con_handle(handle);
            if (slot < 0) break;

            if (status == ERROR_CODE_SUCCESS) {
                BLE_LOG("Slot %d re-encryption complete, searching HID service...\n", slot);
                request_hid_connection_parameters(handle);
                start_hids_discovery(slot);
            } else {
                BLE_LOG("Slot %d re-encryption failed (status 0x%02x). Clearing slot bond...\n", slot, status);
                clear_bond_for_slot(slot, true);
                disconnect_slot(slot);
            }
            break;
        }

        default:
            break;
    }
}

static void handle_gatt_client_event(uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size)
{
    UNUSED(packet_type);
    UNUSED(channel);
    UNUSED(size);

    if (hci_event_packet_get_type(packet) != HCI_EVENT_GATTSERVICE_META) {
        return;
    }

    switch (hci_event_gattservice_meta_get_subevent_code(packet)) {
        case GATTSERVICE_SUBEVENT_HID_SERVICE_CONNECTED:
        {
            uint16_t cid = gattservice_subevent_hid_service_connected_get_hids_cid(packet);
            uint8_t status = gattservice_subevent_hid_service_connected_get_status(packet);
            int slot = find_slot_by_hids_cid(cid);
            if (slot < 0) break;

            if (status == ERROR_CODE_SUCCESS) {
                BLE_LOG("Slot %d HID service connected (%d services)\n",
                        slot, gattservice_subevent_hid_service_connected_get_num_instances(packet));

                // Save snapshot of HID descriptor safely before Core 0 reads it
                (void)snapshot_descriptor_for_slot(slot);

                // Persist bonded identity address for this slot
                if (slots[slot].has_identity) {
                    bonded_devices[slot].valid = 1;
                    bonded_devices[slot].addr_type = (bd_addr_type_t)(slots[slot].identity.addr_type & 1);
                    memcpy(bonded_devices[slot].addr, slots[slot].identity.addr, 6);
                    save_bonded_devices();
                } else if (!is_resolvable_private_address(slots[slot].target.addr_type, slots[slot].target.addr)) {
                    bonded_devices[slot].valid = 1;
                    bonded_devices[slot].addr_type = (bd_addr_type_t)(slots[slot].target.addr_type & 1);
                    memcpy(bonded_devices[slot].addr, slots[slot].target.addr, 6);
                    save_bonded_devices();
                }

                btstack_run_loop_remove_timer(&scan_connect_timer);
                slots[slot].state = SLOT_READY;
                g_usb_reinit_request = true;
                BLE_LOG("Slot %d READY (%d/%d active)\n", slot, count_ready_slots(), MAX_BLE_DEVICES);

                // Continue scanning if the other slot is still free
                update_scanning();
            } else {
                BLE_LOG("Slot %d HID service connection failed (status 0x%02x)\n", slot, status);
                disconnect_slot(slot);
            }
            break;
        }

        case GATTSERVICE_SUBEVENT_HID_SERVICE_DISCONNECTED:
        {
            uint16_t cid = gattservice_subevent_hid_service_disconnected_get_hids_cid(packet);
            int slot = find_slot_by_hids_cid(cid);
            BLE_LOG("Slot %d HID service client disconnected (cid=%u)\n", slot, cid);
            break;
        }

        case GATTSERVICE_SUBEVENT_HID_REPORT:
        {
            uint16_t cid = gattservice_subevent_hid_report_get_hids_cid(packet);
            int slot = find_slot_by_hids_cid(cid);
            if (slot < 0) break;

            hid_handle_input_report(
                slot,
                gattservice_subevent_hid_report_get_service_index(packet),
                gattservice_subevent_hid_report_get_report_id(packet),
                gattservice_subevent_hid_report_get_report(packet),
                gattservice_subevent_hid_report_get_report_len(packet));
            break;
        }

        default:
            break;
    }
}

//--------------------------------------------------------------------+
// SCANNING & CONNECTION CONTROL
//--------------------------------------------------------------------+
static void stop_scanning(void)
{
    btstack_run_loop_remove_timer(&scan_connect_timer);
    if (is_scanning) {
        gap_stop_scan();
        is_scanning = false;
    }
}

static void update_scanning(void)
{
    if (!btstack_working) return;

    if (connecting_slot >= 0 || any_slot_handshaking()) {
        return;
    }

    if (!has_free_slot()) {
        stop_scanning();
        return;
    }

    if (is_scanning) {
        return;
    }

    BLE_LOG("Scanning for LE HID devices (%d/%d slots ready)...\n", count_ready_slots(), MAX_BLE_DEVICES);

    btstack_run_loop_remove_timer(&scan_connect_timer);
    btstack_run_loop_set_timer(&scan_connect_timer, SCAN_TIMEOUT_MS);
    btstack_run_loop_set_timer_handler(&scan_connect_timer, &hog_scan_timeout);
    btstack_run_loop_add_timer(&scan_connect_timer);

    // Active scanning (50% duty cycle) so peripherals that put HID UUID (0x1812)
    // or their name in SCAN_RSP (e.g. Rapoo BT4.0 KB) are discovered without
    // starving an already-connected BLE mouse on the other slot.
    gap_set_scan_parameters(1, 96, 48);
    gap_start_scan();
    is_scanning = true;
}

static void start_connect_slot(int slot, const bd_addr_t addr, bd_addr_type_t addr_type)
{
    if (slot < 0 || slot >= MAX_BLE_DEVICES || slots[slot].active || connecting_slot >= 0) {
        return;
    }

    stop_scanning();

    reset_slot(slot);
    slots[slot].active = true;
    slots[slot].state = SLOT_W4_CONNECTED;
    memcpy(slots[slot].target.addr, addr, 6);
    slots[slot].target.addr_type = addr_type;
    connecting_slot = slot;

    BLE_LOG("Slot %d connecting to %s (type %u, timeout %dms)...\n",
            slot, bd_addr_to_str(addr), addr_type, CONNECTION_TIMEOUT_MS);

    btstack_run_loop_set_timer(&scan_connect_timer, CONNECTION_TIMEOUT_MS);
    btstack_run_loop_set_timer_handler(&scan_connect_timer, &hog_connection_timeout);
    btstack_run_loop_add_timer(&scan_connect_timer);

    uint8_t err = gap_connect(slots[slot].target.addr, slots[slot].target.addr_type);
    BLE_LOG("Slot %d gap_connect() -> 0x%02x\n", slot, err);
    if (err != ERROR_CODE_SUCCESS) {
        btstack_run_loop_remove_timer(&scan_connect_timer);
        connecting_slot = -1;
        reset_slot(slot);
        schedule_reconnect_check();
    }
}

static void hog_scan_timeout(btstack_timer_source_t *ts)
{
    UNUSED(ts);
    if (connecting_slot >= 0 || any_slot_handshaking() || !has_free_slot()) return;
    if (!is_scanning) {
        update_scanning();
    } else {
        btstack_run_loop_set_timer(&scan_connect_timer, SCAN_TIMEOUT_MS);
        btstack_run_loop_add_timer(&scan_connect_timer);
    }
}

static void hog_connection_timeout(btstack_timer_source_t *ts)
{
    UNUSED(ts);
    if (connecting_slot < 0) return;

    int slot = connecting_slot;
    connecting_slot = -1;
    BLE_LOG("Slot %d connection timeout. Resuming scan...\n", slot);
    gap_connect_cancel();
    reset_slot(slot);
    update_scanning();
}

static void start_handshake_timer(int slot)
{
    btstack_run_loop_remove_timer(&scan_connect_timer);
    btstack_run_loop_set_timer(&scan_connect_timer, HANDSHAKE_TIMEOUT_MS);
    btstack_run_loop_set_timer_handler(&scan_connect_timer, &hog_handshake_timeout);
    btstack_run_loop_set_timer_context(&scan_connect_timer, (void *)(uintptr_t)slot);
    btstack_run_loop_add_timer(&scan_connect_timer);
}

static void hog_handshake_timeout(btstack_timer_source_t *ts)
{
    int slot = (int)(uintptr_t)btstack_run_loop_get_timer_context(ts);
    if (slot < 0 || slot >= MAX_BLE_DEVICES) return;
    if (!slots[slot].active || slots[slot].state == SLOT_READY) return;

    BLE_LOG("Slot %d handshake timeout in state %d. Disconnecting...\n", slot, slots[slot].state);
    disconnect_slot(slot);
}

static void start_hids_discovery(int slot)
{
    if (slot < 0 || slot >= MAX_BLE_DEVICES) return;
    if (!slots[slot].active || slots[slot].state != SLOT_W4_ENCRYPTED) return;

    slots[slot].state = SLOT_W4_HID_CLIENT_CONNECTED;
    start_handshake_timer(slot);

    uint8_t err = hids_client_connect(slots[slot].con_handle,
                                      handle_gatt_client_event,
                                      protocol_mode,
                                      &slots[slot].hids_cid);
    if (err != ERROR_CODE_SUCCESS) {
        BLE_LOG("Slot %d hids_client_connect failed (status 0x%02x). Disconnecting...\n", slot, err);
        disconnect_slot(slot);
    }
}

static void schedule_reconnect_check(void)
{
    btstack_run_loop_remove_timer(&reconnect_timer);
    btstack_run_loop_set_timer(&reconnect_timer, RECONNECT_DELAY_MS);
    btstack_run_loop_set_timer_handler(&reconnect_timer, &hog_reconnect_timeout);
    btstack_run_loop_add_timer(&reconnect_timer);
}

static void hog_reconnect_timeout(btstack_timer_source_t *ts)
{
    UNUSED(ts);
    update_scanning();
}

static void disconnect_slot(int slot)
{
    if (slot < 0 || slot >= MAX_BLE_DEVICES) return;

    if (slots[slot].active && slots[slot].con_handle != HCI_CON_HANDLE_INVALID) {
        gap_disconnect(slots[slot].con_handle);
    } else {
        reset_slot(slot);
        update_scanning();
    }
}

static void request_hid_connection_parameters(hci_con_handle_t con_handle)
{
    if (con_handle == HCI_CON_HANDLE_INVALID) return;
    gap_request_connection_parameter_update(con_handle,
                                            CONN_INTERVAL_MIN_UNITS,
                                            CONN_INTERVAL_MAX_UNITS,
                                            CONN_LATENCY_EVENTS,
                                            CONN_TIMEOUT_UNITS);
}

//--------------------------------------------------------------------+
// ADVERTISING & RPA HELPERS
//--------------------------------------------------------------------+
static bool is_resolvable_private_address(bd_addr_type_t addr_type, const bd_addr_t addr)
{
    return (addr_type == BD_ADDR_TYPE_LE_RANDOM) && ((addr[0] & 0xC0) == 0x40);
}

static bool adv_event_contains_hid_service(const uint8_t *packet)
{
    const uint8_t *ad_data = gap_event_advertising_report_get_data(packet);
    uint8_t ad_len = gap_event_advertising_report_get_data_length(packet);
    if (ad_data_contains_uuid16(ad_len, ad_data, ORG_BLUETOOTH_SERVICE_HUMAN_INTERFACE_DEVICE)) {
        return true;
    }

    for (int i = 0; i + 2 <= ad_len;) {
        uint8_t len = ad_data[i];
        if (len == 0) break;
        if (i + 1 + len > ad_len) break;
        uint8_t type = ad_data[i + 1];
        uint8_t field_len = (uint8_t)(len - 1);
        const uint8_t *field = &ad_data[i + 2];

        // Appearance AD structure (AD Type 0x19) for HID Categories (0x03C0 - 0x03CF)
        if (type == 0x19 && field_len >= 2) {
            uint16_t appearance = (uint16_t)field[0] | ((uint16_t)field[1] << 8);
            if (appearance >= 0x03C0 && appearance <= 0x03CF) {
                return true;
            }
        }

        // 16-bit Service Solicitation UUID list (AD Type 0x14)
        if (type == 0x14 && field_len >= 2) {
            for (int j = 0; j + 2 <= field_len; j += 2) {
                uint16_t uuid16 = (uint16_t)field[j] | ((uint16_t)field[j + 1] << 8);
                if (uuid16 == ORG_BLUETOOTH_SERVICE_HUMAN_INTERFACE_DEVICE) {
                    return true;
                }
            }
        }

        // Complete / Shortened Local Name fallback (e.g. "RAPOO BT4.0 KB")
        if ((type == 0x08 || type == 0x09) && field_len >= 5) {
            static const char needle[] = "rapoo";
            for (int j = 0; j + 5 <= field_len; j++) {
                bool match = true;
                for (int k = 0; k < 5; k++) {
                    char c = (char)field[j + k];
                    if (c >= 'A' && c <= 'Z') c = (char)(c - 'A' + 'a');
                    if (c != needle[k]) {
                        match = false;
                        break;
                    }
                }
                if (match) return true;
            }
        }

        i += 1 + len;
    }
    return false;
}

static bool is_rpa_lookup_pending(const bd_addr_t addr)
{
    for (int i = 0; i < MAX_PENDING_RPA_LOOKUPS; i++) {
        if (pending_rpa_lookups[i].in_use && memcmp(pending_rpa_lookups[i].addr, addr, 6) == 0) {
            return true;
        }
    }
    return false;
}

static void clear_all_pending_rpa_lookups(void)
{
    for (int i = 0; i < MAX_PENDING_RPA_LOOKUPS; i++) {
        pending_rpa_lookups[i].in_use = false;
    }
}

static void clear_pending_rpa_lookup(const bd_addr_t addr)
{
    for (int i = 0; i < MAX_PENDING_RPA_LOOKUPS; i++) {
        if (pending_rpa_lookups[i].in_use && memcmp(pending_rpa_lookups[i].addr, addr, 6) == 0) {
            pending_rpa_lookups[i].in_use = false;
        }
    }
}

static void track_pending_rpa_lookup(const bd_addr_t addr, bool has_hid_service)
{
    for (int i = 0; i < MAX_PENDING_RPA_LOOKUPS; i++) {
        if (pending_rpa_lookups[i].in_use && memcmp(pending_rpa_lookups[i].addr, addr, 6) == 0) {
            pending_rpa_lookups[i].has_hid_service = has_hid_service;
            return;
        }
    }

    memcpy(pending_rpa_lookups[pending_rpa_lookup_index].addr, addr, 6);
    pending_rpa_lookups[pending_rpa_lookup_index].has_hid_service = has_hid_service;
    pending_rpa_lookups[pending_rpa_lookup_index].in_use = true;
    pending_rpa_lookup_index = (pending_rpa_lookup_index + 1) % MAX_PENDING_RPA_LOOKUPS;
}

static bool get_and_clear_pending_rpa_has_hid_service(const bd_addr_t addr)
{
    for (int i = 0; i < MAX_PENDING_RPA_LOOKUPS; i++) {
        if (pending_rpa_lookups[i].in_use && memcmp(pending_rpa_lookups[i].addr, addr, 6) == 0) {
            pending_rpa_lookups[i].in_use = false;
            return pending_rpa_lookups[i].has_hid_service;
        }
    }
    return false;
}

//--------------------------------------------------------------------+
// HID REPORT HANDLING
//--------------------------------------------------------------------+
static void hid_handle_input_report(int slot, uint8_t service_index, uint8_t report_id, const uint8_t *report, uint16_t report_len)
{
    UNUSED(service_index);
    if (slot < 0 || slot >= MAX_BLE_DEVICES) return;

    if (slots[slot].state != SLOT_READY) {
        BLE_LOG("Slot %d HID report received in state %d, forcing READY\n", slot, slots[slot].state);
        if (!slots[slot].desc_ready) {
            (void)snapshot_descriptor_for_slot(slot);
        }
        slots[slot].state = SLOT_READY;
        g_usb_reinit_request = true;
        update_scanning();
    }

    static ST_HID_RPT stHidRpt;
    stHidRpt.slot = (uint8_t)slot;
    stHidRpt.report_id = report_id;
    stHidRpt.report_len = (report_len > CMN_HID_RPT_DATA_SIZE) ? CMN_HID_RPT_DATA_SIZE : report_len;
    memcpy(stHidRpt.report, report, stHidRpt.report_len);

    (void)CMN_Enqueue(CMN_QUE_KIND_HID_RPT_0 + slot, &stHidRpt);
}

//--------------------------------------------------------------------+
// LED STATUS & OPTIONAL BOND-RESET BUTTON (GP15 -> GND)
//--------------------------------------------------------------------+
static void print_ble_status(void)
{
    BLE_LOG("--- STATUS: scan=%d conn_slot=%d adv_total=%" PRIu32 " adv_hid=%" PRIu32 " ---\n",
            is_scanning ? 1 : 0, connecting_slot, dbg_adv_total, dbg_adv_hid);
    for (int i = 0; i < MAX_BLE_DEVICES; i++) {
        BLE_LOG("Slot %d: act=%d st=%d h=0x%04x cid=%u desc=%u bond=%d(%s,t=%u)\n",
                i,
                slots[i].active ? 1 : 0,
                (int)slots[i].state,
                slots[i].con_handle,
                slots[i].hids_cid,
                slots[i].desc_len,
                bonded_devices[i].valid ? 1 : 0,
                bonded_devices[i].valid ? bd_addr_to_str(bonded_devices[i].addr) : "-",
                bonded_devices[i].valid ? bonded_devices[i].addr_type : 0);
    }
    BLE_LOG("Commands: 's'=status, 'c'=clear all bonds\n");
}

static void led_timer_handler(btstack_timer_source_t *ts)
{
    static bool led_state = false;
    static uint8_t tick_count = 0;

    if (g_ble_cmd_clear_bonds) {
        g_ble_cmd_clear_bonds = false;
        clear_all_bonds();
    }
    if (g_ble_cmd_status) {
        g_ble_cmd_status = false;
        print_ble_status();
    }

    int ready = count_ready_slots();
    if (ready >= MAX_BLE_DEVICES) {
        // 2/2 connected: steady ON
        led_state = true;
    } else if (ready == 1) {
        // 1/2 connected: mostly ON with a brief 200ms blink-off every 1.2s
        tick_count = (tick_count + 1) % 6;
        led_state = (tick_count != 0);
    } else {
        // 0/2 connected: fast blink every 200ms
        led_state = !led_state;
    }
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, led_state);

    btstack_run_loop_set_timer(ts, LED_TIMER_INTERVAL_MS);
    btstack_run_loop_add_timer(ts);
}
