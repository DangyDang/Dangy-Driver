/**
 * @file    rtt.c
 * @brief   Minimal RTT channel (SEGGER RTT compatible layout) to communicate over ST-Link
 *          when no USB-UART is available. OpenOCD reads/writes this RAM area over SWD:
 *              rtt setup 0x20000000 0xC000 "SEGGER RTT"; rtt start; rtt server start 9090 0
 *          Channel 0 up (MCU -> PC) and down (PC -> MCU) carry the same protocol as UART
 *          (text + binary frames), so the GUI can connect over TCP localhost:9090.
 */
#include "rtt.h"
#include <string.h>

#define RTT_UP_SIZE    2048u
#define RTT_DOWN_SIZE  512u

typedef struct {
    const char       *sName;
    char             *pBuffer;
    unsigned          SizeOfBuffer;
    volatile unsigned WrOff;
    volatile unsigned RdOff;
    unsigned          Flags;
} rtt_buf_t;

typedef struct {
    char      acID[16];
    int       MaxNumUpBuffers;
    int       MaxNumDownBuffers;
    rtt_buf_t aUp[1];
    rtt_buf_t aDown[1];
} rtt_cb_t;

/* Named _SEGGER_RTT so Cortex-Debug can find the address itself ("address": "auto") */
rtt_cb_t _SEGGER_RTT __attribute__((aligned(4), used));
static char s_up[RTT_UP_SIZE];
static char s_down[RTT_DOWN_SIZE];

#define MB() __asm volatile ("" ::: "memory")

void rtt_init(void)
{
    rtt_cb_t *cb = &_SEGGER_RTT;
    memset(cb, 0, sizeof *cb);
    cb->MaxNumUpBuffers = 1;
    cb->MaxNumDownBuffers = 1;
    cb->aUp[0]   = (rtt_buf_t){ "DangyDrv", s_up,   RTT_UP_SIZE,   0, 0, 0 };
    cb->aDown[0] = (rtt_buf_t){ "DangyDrv", s_down, RTT_DOWN_SIZE, 0, 0, 0 };
    /* Write the ID string last, backwards, so the host never finds a half-initialised block
     * (and does not mistake a constant string in flash/stack for it). */
    static const char id[] = "SEGGER RTT";
    MB();
    for (int i = (int)sizeof(id) - 1; i >= 0; i--) { cb->acID[i] = id[i]; MB(); }
}

size_t rtt_tx_free(void)
{
    const rtt_buf_t *b = &_SEGGER_RTT.aUp[0];
    unsigned rd = b->RdOff, wr = b->WrOff;
    return (rd > wr) ? (rd - wr - 1u) : (b->SizeOfBuffer - (wr - rd) - 1u);
}

size_t rtt_write(const uint8_t *data, size_t len)
{
    rtt_buf_t *b = &_SEGGER_RTT.aUp[0];
    if (rtt_tx_free() < len) return 0;                  /* all or nothing (same as UART)     */
    unsigned wr = b->WrOff;
    for (size_t i = 0; i < len; i++) {
        b->pBuffer[wr] = (char)data[i];
        if (++wr >= b->SizeOfBuffer) wr = 0;
    }
    MB();
    b->WrOff = wr;
    return len;
}

int rtt_getc(void)
{
    rtt_buf_t *b = &_SEGGER_RTT.aDown[0];
    unsigned rd = b->RdOff;
    if (rd == b->WrOff) return -1;
    uint8_t c = (uint8_t)b->pBuffer[rd];
    if (++rd >= b->SizeOfBuffer) rd = 0;
    MB();
    b->RdOff = rd;
    return c;
}

/* ---- simulator / test helpers: act as the host ---- */
void rtt_host_put(const uint8_t *d, size_t n)
{
    rtt_buf_t *b = &_SEGGER_RTT.aDown[0];
    for (size_t i = 0; i < n; i++) {
        unsigned nw = b->WrOff + 1u;
        if (nw >= b->SizeOfBuffer) nw = 0;
        if (nw == b->RdOff) return;
        b->pBuffer[b->WrOff] = (char)d[i];
        b->WrOff = nw;
    }
}

size_t rtt_host_get(uint8_t *d, size_t max)
{
    rtt_buf_t *b = &_SEGGER_RTT.aUp[0];
    size_t n = 0;
    while (n < max && b->RdOff != b->WrOff) {
        d[n++] = (uint8_t)b->pBuffer[b->RdOff];
        b->RdOff = (b->RdOff + 1u >= b->SizeOfBuffer) ? 0 : b->RdOff + 1u;
    }
    return n;
}
