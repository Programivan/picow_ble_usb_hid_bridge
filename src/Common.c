// Copyright © 2025 Shiomachi Software. All rights reserved.
#include <stdarg.h>
#include "Common.h"

// [File Scope Variables]
static ST_QUE f_astQue[CMN_QUE_KIND_NUM] = {0}; // Array of queue control structures
static ST_HID_RPT f_astQueData_hid[MAX_BLE_DEVICES][CMN_QUE_DATA_MAX_HID_RPT] = {0}; // Per-slot HID report buffers
static critical_section_t f_stSpinLock = {0}; // Spinlock structure

#define CMN_LOG_BUF_SIZE 4096
static uint8_t  f_log_buf[CMN_LOG_BUF_SIZE];
static uint16_t f_log_head = 0;
static uint16_t f_log_tail = 0;
static bool     f_cmn_ready = false;

static char     f_lcd_lines[CMN_LCD_LOG_LINES][CMN_LCD_LOG_COLS + 1];
static uint8_t  f_lcd_line_write = 0;
static uint8_t  f_lcd_line_count = 0;
static uint32_t f_lcd_log_seq = 0;

// Enqueues data into the specified queue
bool CMN_Enqueue(ULONG iQue, PVOID pData)
{
    bool bRet = false;
    if (iQue >= CMN_QUE_KIND_NUM) return false;
    ST_QUE *pstQue = &f_astQue[iQue];
    ST_HID_RPT *pstHidRpt;

    CMN_EntrySpinLock(); // Acquire spinlock

    if ((pstQue->head == (pstQue->tail + 1) % pstQue->max)) {
        // Queue is full
    }
    else {
        switch (iQue) {
        case CMN_QUE_KIND_HID_RPT_0:
        case CMN_QUE_KIND_HID_RPT_1:
            pstHidRpt = (ST_HID_RPT *)pstQue->pBuf;
            memcpy(&pstHidRpt[pstQue->tail], pData, sizeof(ST_HID_RPT));
            break;
        default:
            break;
        }
        pstQue->tail = (pstQue->tail + 1) % pstQue->max;
        bRet = true;
    }

    CMN_ExitSpinLock(); // Release spinlock

    return bRet;
}

// Dequeues data from the specified queue
bool CMN_Dequeue(ULONG iQue, PVOID pData)
{
    bool bRet = false;
    if (iQue >= CMN_QUE_KIND_NUM) return false;
    ST_QUE *pstQue = &f_astQue[iQue];
    ST_HID_RPT *pstHidRpt;

    CMN_EntrySpinLock(); // Acquire spinlock

    if (pstQue->head == pstQue->tail) {
        // Queue is empty
    }
    else {
        switch (iQue) {
        case CMN_QUE_KIND_HID_RPT_0:
        case CMN_QUE_KIND_HID_RPT_1:
            pstHidRpt = (ST_HID_RPT *)pstQue->pBuf;
            memcpy(pData, &pstHidRpt[pstQue->head], sizeof(ST_HID_RPT));
            break;
        default:
            break;
        }
        pstQue->head = (pstQue->head + 1) % pstQue->max;
        bRet = true;
    }

    CMN_ExitSpinLock(); // Release spinlock

    return bRet;
}

// Peeks at the data from the specified queue without removing it
bool CMN_PeekQueue(ULONG iQue, PVOID pData)
{
    bool bRet = false;
    if (iQue >= CMN_QUE_KIND_NUM) return false;
    ST_QUE *pstQue = &f_astQue[iQue];
    ST_HID_RPT *pstHidRpt;

    CMN_EntrySpinLock(); // Acquire spinlock

    if (pstQue->head == pstQue->tail) {
        // Queue is empty
    }
    else {
        switch (iQue) {
        case CMN_QUE_KIND_HID_RPT_0:
        case CMN_QUE_KIND_HID_RPT_1:
            pstHidRpt = (ST_HID_RPT *)pstQue->pBuf;
            memcpy(pData, &pstHidRpt[pstQue->head], sizeof(ST_HID_RPT));
            break;
        default:
            break;
        }
        bRet = true;
    }

    CMN_ExitSpinLock(); // Release spinlock

    return bRet;
}

// Advances the queue's read pointer (head)
void CMN_AdvanceQueue(ULONG iQue)
{
    if (iQue >= CMN_QUE_KIND_NUM) return;
    ST_QUE *pstQue = &f_astQue[iQue];

    CMN_EntrySpinLock(); // Acquire spinlock

    if (pstQue->head != pstQue->tail) {
        pstQue->head = (pstQue->head + 1) % pstQue->max;
    }

    CMN_ExitSpinLock(); // Release spinlock
}

// Clears all data from the specified queue.
void CMN_ClearQueue(ULONG iQue)
{
    if (iQue >= CMN_QUE_KIND_NUM) return;
    ST_QUE *pstQue = &f_astQue[iQue];

    CMN_EntrySpinLock(); // Acquire spinlock

    pstQue->head = 0;
    pstQue->tail = 0;

    CMN_ExitSpinLock(); // Release spinlock
}

// Enters a critical section (spinlock).
void CMN_EntrySpinLock(void)
{
    critical_section_enter_blocking(&f_stSpinLock);
}

// Exits the critical section (spinlock)
void CMN_ExitSpinLock(void)
{
    critical_section_exit(&f_stSpinLock);
}

// Initializes the common library
void CMN_Init(void)
{
    critical_section_init(&f_stSpinLock);
    for (int i = 0; i < MAX_BLE_DEVICES; i++) {
        f_astQue[CMN_QUE_KIND_HID_RPT_0 + i].pBuf = (PVOID)f_astQueData_hid[i];
        f_astQue[CMN_QUE_KIND_HID_RPT_0 + i].max  = CMN_QUE_DATA_MAX_HID_RPT;
    }
    f_log_head = 0;
    f_log_tail = 0;
    f_cmn_ready = true;
}

void CMN_LogPrintf(const char *fmt, ...)
{
    char line[256];
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(line, sizeof(line), fmt, args);
    va_end(args);
    if (n <= 0) return;
    if (n >= (int)sizeof(line)) n = (int)sizeof(line) - 1;

    // Mirror to UART0 immediately
    fwrite(line, 1, (size_t)n, stdout);

    if (!f_cmn_ready) return;

    CMN_EntrySpinLock();
    for (int i = 0; i < n; i++) {
        uint16_t next = (uint16_t)((f_log_tail + 1) % CMN_LOG_BUF_SIZE);
        if (next == f_log_head) {
            // Drop oldest byte if buffer is full
            f_log_head = (uint16_t)((f_log_head + 1) % CMN_LOG_BUF_SIZE);
        }
        f_log_buf[f_log_tail] = (uint8_t)line[i];
        f_log_tail = next;
    }

    // Store compact copy for LCD log view (split on '\n', drop '\r')
    char *dst = f_lcd_lines[f_lcd_line_write];
    int col = 0;
    for (int i = 0; i < n; i++) {
        char c = line[i];
        if (c == '\r') continue;
        if (c == '\n') break;
        if (col < CMN_LCD_LOG_COLS) {
            dst[col++] = (c >= 32 && c <= 126) ? c : '.';
        }
    }
    dst[col] = '\0';
    if (col > 0) {
        f_lcd_line_write = (uint8_t)((f_lcd_line_write + 1) % CMN_LCD_LOG_LINES);
        if (f_lcd_line_count < CMN_LCD_LOG_LINES) {
            f_lcd_line_count++;
        }
        f_lcd_log_seq++;
    }
    CMN_ExitSpinLock();
}

uint16_t CMN_LogReadChunk(uint8_t *dst, uint16_t max_len)
{
    if (!f_cmn_ready || dst == NULL || max_len == 0) return 0;

    uint16_t count = 0;
    CMN_EntrySpinLock();
    while (count < max_len && f_log_head != f_log_tail) {
        dst[count++] = f_log_buf[f_log_head];
        f_log_head = (uint16_t)((f_log_head + 1) % CMN_LOG_BUF_SIZE);
    }
    CMN_ExitSpinLock();
    return count;
}

uint32_t CMN_LogGetSeq(void)
{
    if (!f_cmn_ready) return 0;
    CMN_EntrySpinLock();
    uint32_t seq = f_lcd_log_seq;
    CMN_ExitSpinLock();
    return seq;
}

uint8_t CMN_LogCopyRecentLines(char out_lines[CMN_LCD_LOG_LINES][CMN_LCD_LOG_COLS + 1], uint8_t max_lines, uint8_t scroll_back)
{
    if (!f_cmn_ready || max_lines == 0) return 0;
    if (max_lines > CMN_LCD_LOG_LINES) max_lines = CMN_LCD_LOG_LINES;

    CMN_EntrySpinLock();
    uint8_t total = f_lcd_line_count;
    if (scroll_back >= total) {
        scroll_back = (total > 0) ? (uint8_t)(total - 1) : 0;
    }
    uint8_t available = (uint8_t)(total - scroll_back);
    uint8_t to_copy = (available < max_lines) ? available : max_lines;

    // Oldest line to copy sits `to_copy + scroll_back` entries behind write pointer
    int start = (int)f_lcd_line_write - (int)(to_copy + scroll_back);
    while (start < 0) start += CMN_LCD_LOG_LINES;

    for (uint8_t i = 0; i < to_copy; i++) {
        uint8_t idx = (uint8_t)((start + i) % CMN_LCD_LOG_LINES);
        memcpy(out_lines[i], f_lcd_lines[idx], CMN_LCD_LOG_COLS + 1);
    }
    CMN_ExitSpinLock();
    return to_copy;
}