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
#include "usb_descriptors.h"
#include "Common.h"

/* A combination of interfaces must have a unique product id, since PC will save device driver after the first plug.
 * Same VID/PID with different interface e.g MSC (first), then CDC (later) will possibly cause system error on PC.
 *
 * Auto ProductID layout's Bitmap:
 * [MSB]         HID | MSC | CDC         [LSB]
 */
#define _PID_MAP(itf, n)    ( (CFG_TUD_##itf) << (n) )
#define USB_PID             (0x4000 | _PID_MAP(CDC, 0) | _PID_MAP(MSC, 1) | _PID_MAP(HID, 2) | \
                             _PID_MAP(MIDI, 3) | _PID_MAP(VENDOR, 4) )

#define USB_VID     0xCafe
#define USB_BCD     0x0200

// Implemented in hog_host_demo.c (copies descriptor safely under spinlock)
extern bool copy_ble_hid_report_descriptor(uint8_t slot, uint8_t *dst_buf, uint16_t dst_max, uint16_t *out_len);

//--------------------------------------------------------------------+
// Core-0 private descriptor snapshots (never mutated while USB is up)
//--------------------------------------------------------------------+
static uint8_t  usb_desc_buf[MAX_BLE_DEVICES][MAX_HID_DESC_SIZE];
static uint16_t usb_desc_len[MAX_BLE_DEVICES];
static bool     usb_desc_ready[MAX_BLE_DEVICES];

//--------------------------------------------------------------------+
// Device Descriptors
//--------------------------------------------------------------------+
tusb_desc_device_t const desc_device =
{
    .bLength                = sizeof(tusb_desc_device_t),
    .bDescriptorType        = TUSB_DESC_DEVICE,
    .bcdUSB                 = USB_BCD,
    .bDeviceClass           = TUSB_CLASS_MISC,
    .bDeviceSubClass        = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol        = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0        = CFG_TUD_ENDPOINT0_SIZE,

    .idVendor               = USB_VID,
    .idProduct              = USB_PID,
    .bcdDevice              = 0x0100,

    .iManufacturer          = 0x01,
    .iProduct               = 0x02,
    .iSerialNumber          = 0x03,

    .bNumConfigurations     = 0x01
};

uint8_t const * tud_descriptor_device_cb(void)
{
    return (uint8_t const *) &desc_device;
}

//--------------------------------------------------------------------+
// Fallback HID Report Descriptors (used while a slot has never connected)
//--------------------------------------------------------------------+
static uint8_t const desc_hid_report_fallback_0[] =
{
    TUD_HID_REPORT_DESC_MOUSE(HID_REPORT_ID(REPORT_ID_MOUSE))
};

static uint8_t const desc_hid_report_fallback_1[] =
{
    TUD_HID_REPORT_DESC_KEYBOARD(HID_REPORT_ID(REPORT_ID_KEYBOARD))
};

static uint8_t const * get_fallback_desc(uint8_t instance, uint16_t *out_len)
{
    if (instance == 0) {
        *out_len = sizeof(desc_hid_report_fallback_0);
        return desc_hid_report_fallback_0;
    } else {
        *out_len = sizeof(desc_hid_report_fallback_1);
        return desc_hid_report_fallback_1;
    }
}

// Snapshot BLE report descriptors into Core-0-private buffers.
// Returns true if any slot's USB descriptor changed (requiring re-enumeration).
// NOTE: Only overwrites a slot when a new non-empty descriptor is available,
// so a sleeping/disconnected device keeps its descriptor until replaced.
bool usb_desc_snapshot_from_ble(void)
{
    static uint8_t tmp_buf[MAX_HID_DESC_SIZE];
    bool changed = false;

    for (uint8_t slot = 0; slot < MAX_BLE_DEVICES; slot++) {
        uint16_t new_len = 0;
        if (!copy_ble_hid_report_descriptor(slot, tmp_buf, sizeof(tmp_buf), &new_len)) {
            continue;
        }
        if (new_len == 0) {
            continue;
        }

        if (!usb_desc_ready[slot] ||
            usb_desc_len[slot] != new_len ||
            memcmp(usb_desc_buf[slot], tmp_buf, new_len) != 0) {
            memcpy(usb_desc_buf[slot], tmp_buf, new_len);
            usb_desc_len[slot] = new_len;
            usb_desc_ready[slot] = true;
            changed = true;
            USB_LOG("Slot %u descriptor updated (%u bytes)\n", slot, new_len);
        }
    }

    return changed;
}

uint8_t const * tud_hid_descriptor_report_cb(uint8_t instance)
{
    if (instance < MAX_BLE_DEVICES && usb_desc_ready[instance] && usb_desc_len[instance] > 0) {
        return usb_desc_buf[instance];
    }
    uint16_t len = 0;
    return get_fallback_desc(instance, &len);
}

//--------------------------------------------------------------------+
// Configuration Descriptor (2 independent HID interfaces)
//--------------------------------------------------------------------+
enum
{
    ITF_NUM_HID_0 = 0,
    ITF_NUM_HID_1,
    ITF_NUM_CDC,
    ITF_NUM_CDC_DATA,
    ITF_NUM_TOTAL
};

#define EPNUM_HID_0     0x81
#define EPNUM_HID_1     0x82
#define EPNUM_CDC_NOTIF 0x83
#define EPNUM_CDC_OUT   0x04
#define EPNUM_CDC_IN    0x84

#define DYNAMIC_CONFIG_BUF_SIZE (TUD_CONFIG_DESC_LEN + MAX_BLE_DEVICES * TUD_HID_DESC_LEN + TUD_CDC_DESC_LEN)
static uint8_t desc_configuration[DYNAMIC_CONFIG_BUF_SIZE] __attribute__((aligned(4)));

uint8_t const * tud_descriptor_configuration_cb(uint8_t index)
{
    (void) index;

    uint8_t *p_desc = desc_configuration;
    uint8_t const * const desc_end = p_desc + DYNAMIC_CONFIG_BUF_SIZE;

    // 1. Configuration Descriptor
    tusb_desc_configuration_t *config_desc = (tusb_desc_configuration_t*) p_desc;
    config_desc->bLength = sizeof(tusb_desc_configuration_t);
    config_desc->bDescriptorType = TUSB_DESC_CONFIGURATION;
    config_desc->wTotalLength = 0; // Filled in below
    config_desc->bNumInterfaces = ITF_NUM_TOTAL;
    config_desc->bConfigurationValue = 1;
    config_desc->iConfiguration = 0;
    config_desc->bmAttributes = TUSB_DESC_CONFIG_ATT_REMOTE_WAKEUP;
    // Request 500mA (250 * 2mA) to ensure sufficient power for Pico 2 W
    config_desc->bMaxPower = 250;
    p_desc += sizeof(tusb_desc_configuration_t);

    // 2. Build one HID interface + HID descriptor + IN endpoint per slot
    for (uint8_t slot = 0; slot < MAX_BLE_DEVICES; slot++) {
        uint16_t report_desc_len = 0;
        if (usb_desc_ready[slot] && usb_desc_len[slot] > 0) {
            report_desc_len = usb_desc_len[slot];
        } else {
            (void)get_fallback_desc(slot, &report_desc_len);
        }

        // Interface Descriptor
        tusb_desc_interface_t *if_desc = (tusb_desc_interface_t*) p_desc;
        if_desc->bLength = sizeof(tusb_desc_interface_t);
        if_desc->bDescriptorType = TUSB_DESC_INTERFACE;
        if_desc->bInterfaceNumber = (slot == 0) ? ITF_NUM_HID_0 : ITF_NUM_HID_1;
        if_desc->bAlternateSetting = 0;
        if_desc->bNumEndpoints = 1;
        if_desc->bInterfaceClass = TUSB_CLASS_HID;
        if_desc->bInterfaceSubClass = HID_SUBCLASS_NONE;
        if_desc->bInterfaceProtocol = HID_ITF_PROTOCOL_NONE;
        if_desc->iInterface = 0;
        p_desc += sizeof(tusb_desc_interface_t);

        // HID Descriptor
        *p_desc++ = 9; // bLength
        *p_desc++ = HID_DESC_TYPE_HID; // bDescriptorType
        tu_unaligned_write16(p_desc, 0x0111); p_desc += 2; // bcdHID
        *p_desc++ = 0; // bCountryCode
        *p_desc++ = 1; // bNumDescriptors
        *p_desc++ = HID_DESC_TYPE_REPORT; // bDescriptorType
        tu_unaligned_write16(p_desc, report_desc_len); p_desc += 2; // wDescriptorLength

        // Endpoint Descriptor
        tusb_desc_endpoint_t *ep_desc = (tusb_desc_endpoint_t*) p_desc;
        ep_desc->bLength = sizeof(tusb_desc_endpoint_t);
        ep_desc->bDescriptorType = TUSB_DESC_ENDPOINT;
        ep_desc->bEndpointAddress = (slot == 0) ? EPNUM_HID_0 : EPNUM_HID_1;
        ep_desc->bmAttributes.xfer = TUSB_XFER_INTERRUPT;
        ep_desc->wMaxPacketSize = CFG_TUD_HID_EP_BUFSIZE;
        ep_desc->bInterval = 1;
        p_desc += sizeof(tusb_desc_endpoint_t);
    }

    // 3. Append CDC ACM debug console descriptor
    static uint8_t const cdc_desc[] = {
        TUD_CDC_DESCRIPTOR(ITF_NUM_CDC, 0, EPNUM_CDC_NOTIF, 8, EPNUM_CDC_OUT, EPNUM_CDC_IN, CFG_TUD_CDC_EP_BUFSIZE)
    };
    memcpy(p_desc, cdc_desc, sizeof(cdc_desc));
    p_desc += sizeof(cdc_desc);

    config_desc->wTotalLength = tu_htole16((uint16_t)(p_desc - desc_configuration));
    TU_ASSERT(p_desc <= desc_end, NULL);

    return desc_configuration;
}

//--------------------------------------------------------------------+
// String Descriptors
//--------------------------------------------------------------------+
enum {
    STRID_LANGID = 0,
    STRID_MANUFACTURER,
    STRID_PRODUCT,
    STRID_SERIAL,
};

char const *string_desc_arr[] =
{
    (const char[]) { 0x09, 0x04 },     // 0: English (0x0409)
    "Shiomachi Software (Dual Mod)",   // 1: Manufacturer
    "Dual BLE to USB HID Bridge",      // 2: Product
    NULL,                              // 3: Serials will use unique ID if possible
};

static uint16_t _desc_str[32 + 1];

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid) {
    (void) langid;
    size_t chr_count;

    switch ( index ) {
        case STRID_LANGID:
            memcpy(&_desc_str[1], string_desc_arr[0], 2);
            chr_count = 1;
            break;

        case STRID_SERIAL:
            chr_count = board_usb_get_serial(_desc_str + 1, 32);
            break;

        default:
            if ( !(index < sizeof(string_desc_arr) / sizeof(string_desc_arr[0])) ) return NULL;

            const char *str = string_desc_arr[index];
            chr_count = strlen(str);
            size_t const max_count = sizeof(_desc_str) / sizeof(_desc_str[0]) - 1;
            if ( chr_count > max_count ) chr_count = max_count;

            for ( size_t i = 0; i < chr_count; i++ ) {
                _desc_str[1 + i] = str[i];
            }
            break;
    }

    _desc_str[0] = (uint16_t) ((TUSB_DESC_STRING << 8) | (2 * chr_count + 2));

    return _desc_str;
}
