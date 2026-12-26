/**
 * @file    encoder.c
 * @brief   Position + velocity from the encoder (OUTPUT shaft, CPR = 11 PPR x4 x 131 = 5764).
 *
 * M/T velocity measurement: the number of counts between the two latest edges divided by
 * the real time between them (CYCCNT captured in the EXINT ISR). Without new edges, velocity
 * decays along the bound "1 count / time since last edge" and becomes 0 after ENC_STOP_S.
 * Much smoother than just counting pulses every 1 ms (~4 counts/ms at top speed).
 */
#include "app.h"
#include "hal.h"
#include "params.h"
#include "board_config.h"

#define ENC_STOP_S      0.2f     /* no edge for 0.2 s -> treated as stopped   */

static int32_t  s_zero;           /* zero position (raw counts)                */
static int32_t  s_counts;         /* logical position (counts)                 */
static int32_t  s_prev_edge_cnt;
static uint32_t s_prev_edge_cyc;
static float    s_vel_cps;        /* counts/s, unfiltered                      */
static float    s_vel_f_dps;      /* deg/s, filtered                           */
static bool     s_first = true;

void encoder_init(void)
{
    s_zero = 0;
    s_counts = 0;
    s_vel_cps = 0.0f;
    s_vel_f_dps = 0.0f;
    s_first = true;
}

float encoder_counts_to_deg(float c) { return c * 360.0f / PRM(P_CPR); }

void encoder_update_1k(void)
{
    int32_t now_cnt, edge_cnt;
    uint32_t edge_cyc;

    uint32_t irq = hal_irq_save();
    hal_enc_snapshot(&now_cnt, &edge_cnt, &edge_cyc);
    uint32_t now_cyc = hal_cycles();
    hal_irq_restore(irq);

    const int32_t sign = (PRM(P_ENC_INV) > 0.5f) ? -1 : 1;
    s_counts = sign * (now_cnt - s_zero);

    if (s_first) {
        s_prev_edge_cnt = edge_cnt;
        s_prev_edge_cyc = edge_cyc;
        s_first = false;
        return;
    }

    const float fs = (float)hal_cycles_per_sec();
    if (edge_cnt != s_prev_edge_cnt) {
        /* new edge: M/T    */
        float dt = (float)(uint32_t)(edge_cyc - s_prev_edge_cyc) / fs;
        float dn = (float)(int32_t)(edge_cnt - s_prev_edge_cnt);
        if (dt < 1.0e-6f) dt = 1.0e-6f;
        s_vel_cps = (float)sign * (dn / dt);
        s_prev_edge_cnt = edge_cnt;
        s_prev_edge_cyc = edge_cyc;
    } else {
        /* no edge: velocity cannot exceed 1 count / elapsed time                  */
        float el = (float)(uint32_t)(now_cyc - s_prev_edge_cyc) / fs;
        if (el > ENC_STOP_S) {
            s_vel_cps = 0.0f;
        } else if (el > 0.0f) {
            float vmax = 1.0f / el;
            if (s_vel_cps > vmax)  s_vel_cps = vmax;
            if (s_vel_cps < -vmax) s_vel_cps = -vmax;
        }
    }

    /* first-order low-pass filter */
    const float wc = 2.0f * 3.14159265f * PRM(P_VEL_LPF);
    const float a = (wc * OUTER_DT) / (1.0f + wc * OUTER_DT);
    float v_dps = encoder_counts_to_deg(s_vel_cps);
    s_vel_f_dps += a * (v_dps - s_vel_f_dps);
    /* the IIR filter decays towards ~1e-34 at standstill -> snap to 0 (it broke GUI plot scaling) */
    if (s_vel_f_dps < 1.0e-3f && s_vel_f_dps > -1.0e-3f) s_vel_f_dps = 0.0f;
}

int32_t encoder_counts(void)  { return s_counts; }
float   encoder_pos_deg(void) { return encoder_counts_to_deg((float)s_counts); }
float   encoder_vel_dps(void) { return s_vel_f_dps; }
float   encoder_vel_cps(void) { return s_vel_cps; }

void encoder_zero(void)
{
    int32_t now_cnt, edge_cnt;
    uint32_t edge_cyc;
    uint32_t irq = hal_irq_save();
    hal_enc_snapshot(&now_cnt, &edge_cnt, &edge_cyc);
    s_zero = now_cnt;
    s_counts = 0;
    hal_irq_restore(irq);
}
