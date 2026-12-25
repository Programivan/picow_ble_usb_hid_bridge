/*
 * The MIT License (MIT)
 *
 * Copyright (c) 2019 Ha Thach (tinyusb.org)
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 *
 */

#include "bsp/board_api.h"
#include "tusb.h"
#include "Common.h"
#include "lcd_st7789.h"

//--------------------------------------------------------------------+
// MACROS
//--------------------------------------------------------------------+
#define USB_REINIT_STABILIZATION_DELAY 100 // ms
#define HEARTBEAT_INTERVAL 5000 // ms

//--------------------------------------------------------------------+
// GLOBAL VARIABLES
//--------------------------------------------------------------------+
volatile bool g_usb_reinit_request = false; // Flag set by Core 1 when a slot connects with a HID descriptor
volatile bool g_ble_cmd_status = false;     // Flag set by Core 0 CDC command 's'
volatile bool g_ble_cmd_clear_bonds = false;// Flag set by Core 0 CDC command 'c'

//--------------------------------------------------------------------+
// FUNCTION PROTOTYPES
//--------------------------------------------------------------------+
void usb_dev_main(void);
void hid_task(void);
void cdc_log_task(void);
bool send_hid_report_for_slot(uint8_t slot);

extern void ble_host_main(void);
extern bool usb_desc_snapshot_from_ble(void);

static void clear_all_hid_queues(void)
{
    for (uint8_t slot = 0; slot < MAX_BLE_DEVICES; slot++) {
        CMN_ClearQueue(CMN_QUE_KIND_HID_RPT_0 + slot);
    }
}

/*------------- MAIN -------------*/
int main(void)
{
    board_init();

    // init device stack on configured roothub port
    tud_init(BOARD_TUD_RHPORT);

    if (board_init_after_tusb) {
        board_init_after_tusb();
    }

    stdio_init_all();
    CMN_Init();
    lcd_ui_init();

    SYS_LOG("Dual BLE to USB HID bridge starting (%d slots)\n", MAX_BLE_DEVICES);

    // Initialize to lock out CPU Core 0 when btstack writes to flash memory on CPU Core 1
    flash_safe_execute_core_init();

    SYS_LOG("Launching the dual BLE host on Core 1\n");
    multicore_launch_core1(ble_host_main);

    usb_dev_main();

    return 0;
}

//--------------------------------------------------------------------+
// Main loop for the USB device (runs on Core 0).
//--------------------------------------------------------------------+
void usb_dev_main(void)
{
    SYS_LOG("Entering the USB device main loop on Core 0\n");

    while (1)
    {
#ifdef ENABLE_HEARTBEAT_LOGS
        static uint32_t last_heartbeat = 0;
        if (board_millis() - last_heartbeat >= HEARTBEAT_INTERVAL) {
            last_heartbeat = board_millis();
            SYS_LOG("Heartbeat (Core 0 running)\n");
        }
#endif

        static enum {
            USB_REINIT_IDLE = 0,
            USB_REINIT_WAIT_STABILIZATION
        } usb_reinit_state = USB_REINIT_IDLE;
        static uint32_t usb_reinit_start_ms = 0;

        if (g_usb_reinit_request) {
            g_usb_reinit_request = false;
            USB_LOG("Re-initialization requested by the BLE host\n");

            if (usb_reinit_state == USB_REINIT_IDLE) {
                bool desc_changed = usb_desc_snapshot_from_ble();
                if (desc_changed) {
                    if (tud_mounted()) {
                        tud_disconnect();
                        usb_reinit_start_ms = board_millis();
                        usb_reinit_state = USB_REINIT_WAIT_STABILIZATION;
                    } else {
                        clear_all_hid_queues();
                        tud_connect();
                    }
                } else {
                    USB_LOG("Descriptors unchanged, skipping USB re-enumeration\n");
                }
            }
        }

        if (usb_reinit_state == USB_REINIT_WAIT_STABILIZATION) {
            if (board_millis() - usb_reinit_start_ms >= USB_REINIT_STABILIZATION_DELAY) {
                usb_reinit_state = USB_REINIT_IDLE;
                // Snapshot again in case the second device also finished during the delay
                (void)usb_desc_snapshot_from_ble();
                clear_all_hid_queues();
                tud_connect();
            }
        }

        tud_task();
        hid_task();
        cdc_log_task();
        lcd_ui_task(tud_mounted());
    }
}

//--------------------------------------------------------------------+
// Device callbacks
//--------------------------------------------------------------------+
void tud_mount_cb(void)
{
    USB_LOG("Device mounted\n");
}

void tud_umount_cb(void)
{
    USB_LOG("Device unmounted\n");
}

void tud_suspend_cb(bool remote_wakeup_en)
{
    USB_LOG("Bus suspended (remote wakeup %s)\n", remote_wakeup_en ? "allowed" : "denied");
    (void) remote_wakeup_en;
}

void tud_resume_cb(void)
{
    USB_LOG("Bus resumed\n");
}

//--------------------------------------------------------------------+
// USB HID (per-slot composite interfaces)
//--------------------------------------------------------------------+
bool send_hid_report_for_slot(uint8_t slot)
{
    static ST_HID_RPT stHidRpt;
    bool bRet = false;
    ULONG que_kind = CMN_QUE_KIND_HID_RPT_0 + slot;

    if (CMN_PeekQueue(que_kind, &stHidRpt)) {
        if (tud_suspended()) {
            tud_remote_wakeup();
            return bRet;
        }
        if (stHidRpt.report_len == 0 || stHidRpt.report_len > CFG_TUD_HID_EP_BUFSIZE) {
            USB_LOG("Slot %u dropping invalid report len (%u)\n", slot, stHidRpt.report_len);
            CMN_AdvanceQueue(que_kind);
            return bRet;
        }
        if (tud_hid_n_ready(slot)) {
            // The report ID, if the BLE device uses one, is already byte 0 of stHidRpt.report.
            // Passing report_id=0 tells TinyUSB to send the buffer verbatim.
            if (tud_hid_n_report(slot, 0, stHidRpt.report, stHidRpt.report_len)) {
                USB_LOG("Slot %u HID report sent (%u bytes)\n", slot, stHidRpt.report_len);
                CMN_AdvanceQueue(que_kind);
                bRet = true;
            }
        }
    }

    return bRet;
}

void hid_task(void)
{
    for (uint8_t slot = 0; slot < MAX_BLE_DEVICES; slot++) {
        (void)send_hid_report_for_slot(slot);
    }
}

void tud_hid_report_complete_cb(uint8_t instance, uint8_t const* report, uint16_t len)
{
    (void) instance;
    (void) len;
    (void) report;
}

uint16_t tud_hid_get_report_cb(uint8_t instance, uint8_t report_id, hid_report_type_t report_type, uint8_t* buffer, uint16_t reqlen)
{
    (void) instance;
    (void) report_id;
    (void) report_type;
    (void) buffer;
    (void) reqlen;

    return 0;
}

void tud_hid_set_report_cb(uint8_t instance, uint8_t report_id, hid_report_type_t report_type, uint8_t const* buffer, uint16_t bufsize)
{
    USB_LOG("HID SET_REPORT (itf=%u id=%u type=%u size=%u)\n", instance, report_id, report_type, bufsize);
    (void) instance;
    (void) report_id;
    (void) report_type;
    (void) buffer;
    (void) bufsize;
}

//--------------------------------------------------------------------+
// USB CDC DEBUG CONSOLE (zero-wiring live logs + 's' status / 'c' clear bonds)
//--------------------------------------------------------------------+
void cdc_log_task(void)
{
    static bool was_connected = false;
    static uint8_t tx_buf[64];

    bool connected = tud_cdc_connected();
    if (connected && !was_connected) {
        g_ble_cmd_status = true;
    }
    was_connected = connected;

    // Handle single-character commands from serial terminal
    while (tud_cdc_available()) {
        int ch = tud_cdc_read_char();
        if (ch == 's' || ch == 'S') {
            g_ble_cmd_status = true;
        } else if (ch == 'c' || ch == 'C') {
            g_ble_cmd_clear_bonds = true;
        }
    }

    if (!connected) return;

    uint32_t avail = tud_cdc_write_available();
    if (avail == 0) return;

    uint16_t max_len = (avail > sizeof(tx_buf)) ? sizeof(tx_buf) : (uint16_t)avail;
    uint16_t n = CMN_LogReadChunk(tx_buf, max_len);
    if (n > 0) {
        tud_cdc_write(tx_buf, n);
        tud_cdc_write_flush();
    }
}