// Copyright © 2025 Shiomachi Software. All rights reserved.
#ifndef COMMON_H
#define COMMON_H

#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <stddef.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/flash.h"
#include "pico/cyw43_arch.h"
#include "Type.h"

// [Logging]
// Both cores write into a spinlock-protected ring buffer; Core 0 drains it to
// both UART0 and the USB CDC debug COM port (so logs work with zero extra wiring).
void CMN_LogPrintf(const char *fmt, ...);
uint16_t CMN_LogReadChunk(uint8_t *dst, uint16_t max_len);

#define SYS_LOG(...) CMN_LogPrintf("[SYS] " __VA_ARGS__)
#define BLE_LOG(...) CMN_LogPrintf("[BLE] " __VA_ARGS__)

#ifdef ENABLE_USB_LOGGING
#define USB_LOG(...) CMN_LogPrintf("[USB] " __VA_ARGS__)
#else
#define USB_LOG(...) ((void)0)
#endif

// [Definitions]
// Number of concurrent BLE HID devices / USB HID interfaces
#define MAX_BLE_DEVICES 2

// Maximum size of a cached BLE HID report descriptor per device
#define MAX_HID_DESC_SIZE 2048

// Maximum number of queued HID reports per slot
#define CMN_QUE_DATA_MAX_HID_RPT 16

// Maximum size of a single HID report payload
#define CMN_HID_RPT_DATA_SIZE 512

// [Enumerations]
// Queue types (one isolated queue per BLE/USB HID slot to avoid head-of-line blocking)
typedef enum _E_CMN_QUE_KIND {
    CMN_QUE_KIND_HID_RPT_0 = 0, // HID Report Queue for Slot 0
    CMN_QUE_KIND_HID_RPT_1,     // HID Report Queue for Slot 1
    CMN_QUE_KIND_NUM            // Number of queue types
} E_CMN_QUE_KIND;

#pragma pack(1)

// [Structures]
// Queue control structure
typedef struct _ST_QUE {
    ULONG head; // Head index (Read position)
    ULONG tail; // Tail index (Write position)
    ULONG max;  // Maximum capacity of the queue
    PVOID pBuf; // Pointer to the data buffer
} ST_QUE;

// HID Report structure
typedef struct _ST_HID_RPT {
    uint8_t slot;
    uint8_t report_id;
    uint8_t report[CMN_HID_RPT_DATA_SIZE];
    uint16_t report_len;
} ST_HID_RPT;

#pragma pack()

// [Function Prototypes]
bool CMN_Enqueue(ULONG iQue, PVOID pData);
bool CMN_Dequeue(ULONG iQue, PVOID pData);
bool CMN_PeekQueue(ULONG iQue, PVOID pData);
void CMN_AdvanceQueue(ULONG iQue);
void CMN_ClearQueue(ULONG iQue);
void CMN_EntrySpinLock(void);
void CMN_ExitSpinLock(void);
void CMN_Init(void);

#endif
