/**
 * @file    hal_sim.c
 * @brief   PC simulation HAL: JGB37-555 24V 1:131 motor model + 11 PPR encoder,
 *          current sensing (shunt + MCP6002 G=16 + 3V3 clamp), virtual UART/CAN/flash.
 *          Motor parameters are ESTIMATES for logic testing, not real measurements.
 */
#include "hal.h"
#include "board_config.h"
#include "sim.h"
#include "app.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

/* ----------------- model -----------------   */
sim_plant_t g_plant = {
    .vbus = 24.0, .R = 8.0, .L = 2.0e-3, .ke = 0.038, .J = 1.2e-5, .b = 2.0e-6,
    .tf = 0.0045, .gear = 131.0, .ppr = 11.0, .shunt = 0.010, .amp_gain = 16.0,
    .offset_fwd_v = 0.012, .offset_rev_v = 0.008,
};

static double   s_t;                 /* s */
static bool     s_en_a, s_en_b;
static float    s_duty_a, s_duty_b;
static int32_t  s_count, s_edge_cnt;
static uint32_t s_edge_cyc;
static bool     s_buzz;
static bool     s_led[LED_COUNT];

#define CYC_HZ 144000000.0

/* UART */
static uint8_t s_rx[65536]; static size_t s_rx_h, s_rx_t;
uint8_t g_uart_out[1 << 20]; size_t g_uart_out_n;

/* CAN */
typedef struct { uint16_t id; uint8_t len; uint8_t d[8]; } fr_t;
static fr_t s_can_in[4096]; static size_t s_can_in_h, s_can_in_t;
fr_t_out g_can_out[16384]; size_t g_can_out_n;

/* flash */
static uint8_t s_flash[PARAM_FLASH_SIZE];

void sim_reset_hw(bool erase_flash)
{
    s_t = 0; s_en_a = s_en_b = false; s_duty_a = s_duty_b = 0;
    s_count = s_edge_cnt = 0; s_edge_cyc = 0;
    g_plant.i = g_plant.w = g_plant.theta = 0;
    s_rx_h = s_rx_t = 0; g_uart_out_n = 0;
    s_can_in_h = s_can_in_t = 0; g_can_out_n = 0;
    if (erase_flash) memset(s_flash, 0xFF, sizeof s_flash);
}

double sim_time(void) { return s_t; }
bool   sim_led(led_id_t l) { return s_led[l]; }
bool   sim_buzz(void) { return s_buzz; }
bool   sim_bridge_en(void) { return s_en_a && s_en_b; }

void sim_uart_inject(const void *d, size_t n)
{
    const uint8_t *p = d;
    for (size_t i = 0; i < n; i++) s_rx[(s_rx_h++) & 0xFFFF] = p[i];
}

void sim_can_inject(uint16_t id, const uint8_t *d, uint8_t len)
{
    fr_t *f = &s_can_in[(s_can_in_h++) & 4095];
    f->id = id; f->len = len; memcpy(f->d, d, len);
}

/* 10 us simulation step, averaged model (sign-magnitude, continuous current) */
static void plant_step(double dt)
{
    sim_plant_t *p = &g_plant;
    double v = 0.0;
    bool driven = s_en_a && s_en_b;
    if (driven) v = ((double)s_duty_a - (double)s_duty_b) * p->vbus;

    if (driven || (s_en_a != s_en_b)) {
        double di = (v - p->R * p->i - p->ke * p->w) / p->L;
        p->i += di * dt;
    } else {
        /* both legs off: current decays through the body diodes (approximated as a fast decay to 0) */
        double emf = p->ke * fabs(p->w);
        if (emf > p->vbus + 1.4) { /* rare     */ }
        p->i *= exp(-dt / (p->L / (p->R + 50.0)));
    }
    double kt = p->ke;
    double tm = kt * p->i - p->b * p->w;
    double tf = p->tf;
    if (fabs(p->w) < 1e-3 && fabs(tm) <= tf) {
        p->w = 0.0;                                  /* held by static friction */
    } else {
        double sgn = (fabs(p->w) > 1e-3) ? (p->w > 0 ? 1.0 : -1.0) : (tm > 0 ? 1.0 : -1.0);
        double dw = (tm - tf * sgn) / p->J * dt;
        double w_new = p->w + dw;
        if (fabs(p->w) > 1e-3 && (w_new * p->w) < 0.0) w_new = 0.0;
        p->w = w_new;
    }
    p->theta += p->w * dt;

    int32_t c = (int32_t)floor(p->theta / (2.0 * M_PI) * p->ppr * 4.0);
    if (c != s_count) {
        s_count = c;
        s_edge_cnt = c;
        s_edge_cyc = (uint32_t)(uint64_t)(s_t * CYC_HZ);
    }
    s_t += dt;
}

void sim_run_ticks(uint32_t n)
{
    for (uint32_t k = 0; k < n; k++) {
        for (int s = 0; s < 10; s++) plant_step(10e-6);
        app_ctrl_isr();
        app_poll();
    }
}

/* ----------------- HAL ----------------- */
void hal_init(uint32_t uart_baud, uint32_t can_baud) { (void)uart_baud; (void)can_baud; }
void hal_start_control_tick(void) {}
uint32_t hal_millis(void) { return (uint32_t)(s_t * 1000.0); }
uint32_t hal_cycles(void) { return (uint32_t)(uint64_t)(s_t * CYC_HZ); }
uint32_t hal_cycles_per_sec(void) { return (uint32_t)CYC_HZ; }
uint32_t hal_irq_save(void) { return 0; }
void hal_irq_restore(uint32_t s) { (void)s; }

void hal_bridge_enable(bool a, bool b) { s_en_a = a; s_en_b = b; }
void hal_bridge_duty(float a, float b) { s_duty_a = a; s_duty_b = b; }

void hal_adc_get(float *raw_fwd, float *raw_rev)
{
    sim_plant_t *p = &g_plant;
    double i = p->i;
    double i_shunt2, i_shunt1;          /* R21 (Current1), R20 (Current2) */
    if (s_en_a && s_en_b) {
        if (s_duty_a >= s_duty_b) { i_shunt2 = i; i_shunt1 = -i * (1.0 - s_duty_a); }
        else                      { i_shunt1 = -i; i_shunt2 = i * (1.0 - s_duty_b); }
    } else { i_shunt1 = i_shunt2 = 0.0; }
    double vf = p->offset_fwd_v + i_shunt2 * p->shunt * p->amp_gain;
    double vr = p->offset_rev_v + i_shunt1 * p->shunt * p->amp_gain;
    if (vf < 0) vf = 0;
    if (vf > 3.3) vf = 3.3;
    if (vr < 0) vr = 0;
    if (vr > 3.3) vr = 3.3;
    *raw_fwd = (float)floor(vf / 3.3 * 4095.0);
    *raw_rev = (float)floor(vr / 3.3 * 4095.0);
}

void hal_enc_snapshot(int32_t *now, int32_t *ec, uint32_t *ecyc)
{
    *now = s_count; *ec = s_edge_cnt; *ecyc = s_edge_cyc;
}

void hal_led(led_id_t l, bool on) { s_led[l] = on; }
void hal_buzzer(bool on) { s_buzz = on; }

int hal_uart_getc(void)
{
    if (s_rx_t == s_rx_h) return -1;
    return s_rx[(s_rx_t++) & 0xFFFF];
}
size_t hal_uart_tx_free(void) { return 4096; }
size_t hal_uart_write(const uint8_t *d, size_t n)
{
    if (g_uart_out_n + n > sizeof g_uart_out) return 0;
    memcpy(&g_uart_out[g_uart_out_n], d, n);
    g_uart_out_n += n;
    return n;
}

bool hal_can_send(uint16_t id, const uint8_t *d, uint8_t len)
{
    if (g_can_out_n >= 16384) return false;
    fr_t_out *f = &g_can_out[g_can_out_n++];
    f->id = id; f->len = len; memcpy(f->d, d, len);
    return true;
}
bool hal_can_recv(uint16_t *id, uint8_t *d, uint8_t *len)
{
    if (s_can_in_t == s_can_in_h) return false;
    fr_t *f = &s_can_in[(s_can_in_t++) & 4095];
    *id = f->id; *len = f->len; memcpy(d, f->d, f->len);
    return true;
}
bool hal_can_set_baud(uint32_t b) { (void)b; return true; }

const void *hal_param_flash_ptr(void) { return s_flash; }
bool hal_param_flash_write(const void *d, size_t n)
{
    if (n > sizeof s_flash) return false;
    memset(s_flash, 0xFF, sizeof s_flash);
    memcpy(s_flash, d, n);
    return true;
}
void hal_wdt_kick(void) {}
void hal_reboot(void) { printf("[sim] REBOOT requested\n"); }
