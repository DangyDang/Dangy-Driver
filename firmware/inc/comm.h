/**
 * @file    comm.h
 * @brief   Communication routing: UART (auto-detects binary/text) and CAN (separate IDs).
 */
#ifndef COMM_H
#define COMM_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "app.h"

typedef enum {
    PORT_UART = 0,     /* USART2: both binary frames (GUI) and text         */
    PORT_CAN_BIN,      /* CAN 0x180+node: binary replies                    */
    PORT_CAN_TXT,      /* CAN 0x300+node: text replies                      */
    PORT_CAN_TEL,      /* CAN 0x200+node: binary telemetry                  */
    PORT_RTT,          /* RTT over ST-Link/SWD: same as UART (binary + text) */
    PORT_COUNT
} port_t;

void   comm_init(void);
void   comm_poll(void);
size_t port_write(port_t p, const void *data, size_t len);
size_t port_free(port_t p);
void   port_printf(port_t p, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
void   comm_set_stream(port_t p, uint16_t hz, bool text);

/* ---------------- Binary protocol (GUI) ----------------
 * Frame: AA 55 | LEN | CMD | SEQ | PAYLOAD[LEN] | CRC16 (lo, hi)
 * CRC16-CCITT-FALSE computed over LEN, CMD, SEQ, PAYLOAD.
 * Reply: CMD | 0x80, same SEQ, PAYLOAD[0] = error code (err_t).
 */
#define PB_SYNC1        0xAA
#define PB_SYNC2        0x55
#define PB_MAX_PAYLOAD  240

enum {
    BC_PING            = 0x01,
    BC_GET_STATUS      = 0x02,
    BC_ENABLE          = 0x03,
    BC_DISABLE         = 0x04,
    BC_BRAKE           = 0x05,
    BC_CLEAR           = 0x06,
    BC_SET_MODE        = 0x07,   /* u8 mode                                  */
    BC_SET_TARGET      = 0x08,   /* f32 (%, A, rpm, deg depending on mode)    */
    BC_SET_MODE_TARGET = 0x09,   /* u8 mode, f32 target                       */
    BC_STREAM          = 0x0A,   /* u16 Hz (0 = off)                          */
    BC_HEARTBEAT       = 0x0B,
    BC_ZERO            = 0x0C,
    BC_PARAM_GET       = 0x10,   /* u8 id                -> u8 id, f32        */
    BC_PARAM_SET       = 0x11,   /* u8 id, f32           -> u8 id, f32        */
    BC_PARAM_COUNT     = 0x12,   /*                      -> u8 n              */
    BC_PARAM_INFO      = 0x13,   /* u8 id -> u8 id, f32 val, f32 min, f32 max, char name[] */
    BC_SAVE            = 0x14,
    BC_DEFAULTS        = 0x15,
    BC_REBOOT          = 0x16,
    BC_CAL_BEGIN       = 0x20,
    BC_CAL_END         = 0x21,   /* u8: 0 abort, 1 success (save), 2 failure  */
    BC_CAL_STEP        = 0x22,   /* f32 duty(-1..1), u16 dur_ms, u8 sample_ms, u8 flags(bit0 append) */
    BC_CAL_MOVE        = 0x23,   /* f32 deg, u16 dur_ms, u8 sample_ms, u8 flags */
    BC_CAL_STATUS      = 0x24,   /* -> u8 busy, u16 n, u8 sample_ms, f32 pos_deg, i32 pos_counts */
    BC_CAL_READ        = 0x25,   /* u16 start, u8 count(<=20) -> u16 start, u8 count, cal_sample_t[] */
    BC_TELEMETRY       = 0x7F,   /* sent automatically (SEQ = 0), payload = telemetry_t */
};

typedef struct {
    uint8_t  st;
    uint8_t  len, cmd, seq;
    uint8_t  idx;
    uint16_t crc;
    uint8_t  crc_lo;
    uint8_t  buf[PB_MAX_PAYLOAD];
} pb_parser_t;

void pb_reset(pb_parser_t *p);
bool pb_idle(const pb_parser_t *p);
void pb_feed(pb_parser_t *p, uint8_t b, port_t port);
bool pb_send(port_t port, uint8_t cmd, uint8_t seq, const void *data, uint8_t len);

/* ---------------- Text protocol ----------------  */
#define PT_LINE_MAX     96

typedef struct {
    char    line[PT_LINE_MAX];
    uint8_t n;
    bool    overflow;
} pt_parser_t;

void pt_reset(pt_parser_t *p);
void pt_feed(pt_parser_t *p, uint8_t b, port_t port);

#endif
