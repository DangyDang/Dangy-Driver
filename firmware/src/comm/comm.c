/**
 * @file    comm.c
 * @brief   Byte routing between UART/CAN and the two parsers (binary + text),
 *          CAN transmit queues, telemetry stream, CAN heartbeat.
 *
 *  UART: byte 0xAA while the binary parser is idle -> start of a binary frame,
 *        anything else is text (terminated by '\n').
 *  CAN : one ID per data type (see board_config.h). Long data is split into
 *        consecutive 8-byte frames (a byte stream, reassembled by the parser).
 */
#include "comm.h"
#include "hal.h"
#include "params.h"
#include "ringbuf.h"
#include "rtt.h"
#include "board_config.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

#define CAN_Q_SIZE   1024u

static pb_parser_t s_pb_uart, s_pb_can, s_pb_rtt;
static pt_parser_t s_pt_uart, s_pt_can, s_pt_rtt;

static uint8_t   s_canq_mem[3][CAN_Q_SIZE];
static ringbuf_t s_canq[3];                 /* PORT_CAN_BIN, PORT_CAN_TXT, PORT_CAN_TEL */
static uint16_t  s_can_node;
static uint8_t   s_can_rr;

typedef struct { uint16_t hz; bool text; uint32_t next_ms; } stream_t;
static stream_t s_stream[PORT_COUNT];
static uint32_t s_hb_next;

static ringbuf_t *canq(port_t p) { return &s_canq[p - PORT_CAN_BIN]; }

static uint16_t can_tx_id(port_t p)
{
    switch (p) {
    case PORT_CAN_BIN: return (uint16_t)(CANID_BIN_TX_BASE + s_can_node);
    case PORT_CAN_TXT: return (uint16_t)(CANID_TXT_TX_BASE + s_can_node);
    default:           return (uint16_t)(CANID_TELEM_BASE + s_can_node);
    }
}

void comm_init(void)
{
    pb_reset(&s_pb_uart);
    pb_reset(&s_pb_can);
    pt_reset(&s_pt_uart);
    pt_reset(&s_pt_can);
    pb_reset(&s_pb_rtt);
    pt_reset(&s_pt_rtt);
    for (int i = 0; i < 3; i++) rb_init(&s_canq[i], s_canq_mem[i], CAN_Q_SIZE);
    s_can_node = (uint16_t)PRM(P_CAN_NODE);
    memset(s_stream, 0, sizeof s_stream);
    s_hb_next = hal_millis();
}

size_t port_free(port_t p)
{
    if (p == PORT_UART) return hal_uart_tx_free();
    if (p == PORT_RTT)  return rtt_tx_free();
    if (p < PORT_COUNT) return rb_free(canq(p));
    return 0;
}

size_t port_write(port_t p, const void *data, size_t len)
{
    const uint8_t *d = (const uint8_t *)data;
    if (p == PORT_UART) return hal_uart_write(d, len);
    if (p == PORT_RTT)  return rtt_write(d, len);
    if (p >= PORT_COUNT) return 0;
    ringbuf_t *q = canq(p);
    if (rb_free(q) < len) return 0;           /* never send half a frame */
    for (size_t i = 0; i < len; i++) rb_put(q, d[i]);
    return len;
}

void port_printf(port_t p, const char *fmt, ...)
{
    char buf[160];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    if (n >= (int)sizeof buf) n = (int)sizeof buf - 1;
    port_write(p, buf, (size_t)n);
}

void comm_set_stream(port_t p, uint16_t hz, bool text)
{
    if (p >= PORT_COUNT) return;
    if (hz > 500) hz = 500;
    s_stream[p].hz = hz;
    s_stream[p].text = text;
    s_stream[p].next_ms = hal_millis();
}

/* ------------------------------------------------------------------ */
static void can_flush(void)
{
    /* round-robin between 3 queues, up to 8 bytes per frame */
    for (int tries = 0; tries < 6; tries++) {
        ringbuf_t *q = &s_canq[s_can_rr];
        port_t p = (port_t)(PORT_CAN_BIN + s_can_rr);
        size_t n = rb_used(q);
        if (n) {
            uint8_t d[8];
            uint8_t len = (uint8_t)(n > 8 ? 8 : n);
            for (uint8_t i = 0; i < len; i++) d[i] = q->buf[(q->tail + i) & (q->size - 1)];
            if (!hal_can_send(can_tx_id(p), d, len)) return;     /* mailbox full */
            q->tail += len;
        }
        s_can_rr = (uint8_t)((s_can_rr + 1) % 3);
    }
}

static void stream_poll(uint32_t now)
{
    for (int p = 0; p < PORT_COUNT; p++) {
        stream_t *s = &s_stream[p];
        if (!s->hz) continue;
        if ((int32_t)(now - s->next_ms) < 0) continue;
        s->next_ms = now + 1000u / s->hz;

        telemetry_t t;
        telemetry_fill(&t);
        if (s->text) {
            if (port_free((port_t)p) < 120) continue;
            port_printf((port_t)p, "T,%lu,%s,%u,%.3f,%.2f,%.3f,%.4f,%.3f,%.3f,%04X,%u\r\n",
                        (unsigned long)t.ms, fsm_state_str((drv_state_t)t.state), t.mode,
                        (double)t.pos_deg, (double)t.vel_rpm, (double)t.current_a,
                        (double)t.duty, (double)t.target, (double)t.pos_ref_deg,
                        t.faults, t.flags);
        } else {
            port_t out = (p == PORT_CAN_BIN) ? PORT_CAN_TEL : (port_t)p;
            if (port_free(out) < sizeof t + 7) continue;
            pb_send(out, BC_TELEMETRY, 0, &t, sizeof t);
        }
    }
}

static void heartbeat_poll(uint32_t now)
{
    if ((int32_t)(now - s_hb_next) < 0) return;
    s_hb_next = now + CAN_HEARTBEAT_MS;
    uint16_t f = fsm_faults();
    uint8_t d[4] = { (uint8_t)fsm_state(), (uint8_t)control_mode(), (uint8_t)f, (uint8_t)(f >> 8) };
    (void)hal_can_send((uint16_t)(CANID_HEARTBEAT_BASE + s_can_node), d, 4);
}

void comm_poll(void)
{
    /* UART input */
    int c;
    int budget = 256;
    while (budget-- > 0 && (c = hal_uart_getc()) >= 0) {
        uint8_t b = (uint8_t)c;
        if (!pb_idle(&s_pb_uart) || b == PB_SYNC1) pb_feed(&s_pb_uart, b, PORT_UART);
        else pt_feed(&s_pt_uart, b, PORT_UART);
    }

    /* RTT input (ST-Link) */
    budget = 256;
    while (budget-- > 0 && (c = rtt_getc()) >= 0) {
        uint8_t b = (uint8_t)c;
        if (!pb_idle(&s_pb_rtt) || b == PB_SYNC1) pb_feed(&s_pb_rtt, b, PORT_RTT);
        else pt_feed(&s_pt_rtt, b, PORT_RTT);
    }

    /* CAN input */
    uint16_t id;
    uint8_t d[8], len;
    budget = 32;
    while (budget-- > 0 && hal_can_recv(&id, d, &len)) {
        if (id == CANID_BIN_RX_BASE + s_can_node) {
            for (uint8_t i = 0; i < len; i++) pb_feed(&s_pb_can, d[i], PORT_CAN_BIN);
        } else if (id == CANID_TXT_RX_BASE + s_can_node) {
            for (uint8_t i = 0; i < len; i++) pt_feed(&s_pt_can, d[i], PORT_CAN_TXT);
        }
    }

    uint32_t now = hal_millis();
    stream_poll(now);
    heartbeat_poll(now);
    can_flush();
}
