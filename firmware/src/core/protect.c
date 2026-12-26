/**
 * @file    protect.c
 * @brief   Protection: instantaneous overcurrent, I^2t, stall, reversed encoder.
 *          (Command loss / timeout is handled in fsm.c)
 */
#include "app.h"
#include "params.h"
#include "board_config.h"
#include <math.h>

#define OC_COUNT_TRIP     5u        /* consecutive 10 kHz samples above OC_PEAK (0.5 ms) */
#define I_SANE_MAX        100.0f    /* A, larger readings are treated as measurement errors */
#define ENC_DIR_DUTY      0.30f     /* minimum duty for the direction check     */
#define ENC_DIR_CPS       100.0f    /* minimum counts/s for the direction check */
#define ENC_DIR_MS        500u
#define STALL_CPS         20.0f     /* below this it counts as standstill (counts/s) */

static uint32_t s_oc_cnt;
static float    s_i2t;              /* A^2*s accumulated above I_CONT^2         */
static uint32_t s_stall_ms;
static uint32_t s_dir_ms;

void protect_reset(void)
{
    s_oc_cnt = 0;
    s_i2t = 0.0f;
    s_stall_ms = 0;
    s_dir_ms = 0;
}

void protect_fast(float i)
{
    /* NaN/inf: skip this sample so it cannot corrupt the counter */
    if (!isfinite(i)) return;
    /* bridge off (BOOT/IDLE/FAULT): no real current, ignore ADC noise.
     * BRAKE is still checked because braking a spinning motor can produce large currents. */
    const drv_state_t st = fsm_state();
    if (st != ST_RUN && st != ST_CALIB && st != ST_BRAKE) { s_oc_cnt = 0; return; }
    if (fabsf(i) > PRM(P_OC_PEAK)) {
        if (++s_oc_cnt >= OC_COUNT_TRIP) fsm_fault(F_OC_PEAK);
    } else {
        s_oc_cnt = 0;
    }
}

void protect_slow(float i, float u, float vel_cps)
{
    /* I^2t: accumulate only above I_CONT, decay when below       */
    const float ic = PRM(P_I_CONT);
    const float i2t_max = PRM(P_I2T_MAX);
    if (!isfinite(i)) i = 0.0f;                      /* bad sample: do not accumulate */
    {   /* bridge off: no real current -> only let the counter decay (avoids BOOT noise) */
        const drv_state_t st = fsm_state();
        if (st != ST_RUN && st != ST_CALIB && st != ST_BRAKE) i = 0.0f;
    }
    if (i >  I_SANE_MAX) i =  I_SANE_MAX;
    if (i < -I_SANE_MAX) i = -I_SANE_MAX;
    s_i2t += (i * i - ic * ic) * OUTER_DT;
    if (!isfinite(s_i2t) || s_i2t < 0.0f) s_i2t = 0.0f;
    if (s_i2t > i2t_max) fsm_fault(F_I2T);
    /* upper bound: after a FAULT the counter stops growing, so CLEAR works after a few seconds */
    if (s_i2t > 2.0f * i2t_max) s_i2t = 2.0f * i2t_max;

    /* check stall / wrong direction only while the bridge is driven */
    if (!fsm_bridge_active()) { s_stall_ms = 0; s_dir_ms = 0; return; }

    if (fabsf(u) >= PRM(P_STALL_DUTY) && fabsf(vel_cps) < STALL_CPS) {
        if (++s_stall_ms >= (uint32_t)PRM(P_STALL_MS)) fsm_fault(F_STALL);
    } else {
        s_stall_ms = 0;
    }

    if (fabsf(u) >= ENC_DIR_DUTY && fabsf(vel_cps) >= ENC_DIR_CPS && (u * vel_cps) < 0.0f) {
        if (++s_dir_ms >= ENC_DIR_MS) fsm_fault(F_ENC_DIR);
    } else {
        s_dir_ms = 0;
    }
}

bool protect_can_clear(void)
{
    /* allow clearing only once I^2t has decayed below 50% */
    return s_i2t < 0.5f * PRM(P_I2T_MAX);
}
