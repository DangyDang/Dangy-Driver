/**
 * @file    calib.c
 * @brief   Primitive operations for auto-PID (GUI orchestrates, MCU executes).
 *
 *  CAL_STEP : apply a fixed duty for dur_ms, log every sample_ms.
 *             When time is up -> duty = 0 (both low sides on = brake), stay in CALIB.
 *  CAL_MOVE : run the position loop to a target angle (deg) with the current gains, and log.
 *             When time is up -> keep holding position (to run the 45/90/135/180 sequence).
 *  Log: up to CAL_LOG_MAX samples x 10 bytes in RAM, read by the GUI with CAL_READ.
 */
#include "app.h"
#include "hal.h"
#include "params.h"
#include "board_config.h"
#include <math.h>

typedef enum { CAL_NONE = 0, CAL_STEP, CAL_MOVE } cal_action_t;

static cal_sample_t s_log[CAL_LOG_MAX];
static volatile uint16_t s_n;
static volatile cal_action_t s_action;
static volatile uint32_t s_remaining_ms;
static volatile uint8_t  s_sample_ms = 1;
static uint8_t s_div;

void calib_reset(void)
{
    uint32_t irq = hal_irq_save();
    s_action = CAL_NONE;
    s_remaining_ms = 0;
    s_n = 0;
    s_div = 0;
    hal_irq_restore(irq);
}

bool     calib_busy(void)      { return s_action != CAL_NONE; }
uint16_t calib_count(void)     { return s_n; }
uint8_t  calib_sample_ms(void) { return s_sample_ms; }
const cal_sample_t *calib_sample(uint16_t idx) { return (idx < s_n) ? &s_log[idx] : 0; }

static err_t check_common(uint16_t dur_ms, uint8_t sample_ms)
{
    if (fsm_state() != ST_CALIB) return E_BAD_STATE;
    if (s_action != CAL_NONE)    return E_BUSY;
    if (dur_ms == 0 || sample_ms == 0) return E_BAD_ARG;
    return E_OK;
}

err_t calib_step(float duty, uint16_t dur_ms, uint8_t sample_ms, bool append)
{
    err_t e = check_common(dur_ms, sample_ms);
    if (e != E_OK) return e;
    if (!(fabsf(duty) <= PRM(P_CAL_DUTY_MAX))) return E_RANGE;

    uint32_t irq = hal_irq_save();
    if (!append) s_n = 0;
    control_set_mode(MODE_OPEN);
    control_set_target(duty);
    s_sample_ms = sample_ms;
    s_div = 0;
    s_remaining_ms = dur_ms;
    s_action = CAL_STEP;
    hal_irq_restore(irq);
    return E_OK;
}

err_t calib_move(float deg, uint16_t dur_ms, uint8_t sample_ms, bool append)
{
    err_t e = check_common(dur_ms, sample_ms);
    if (e != E_OK) return e;
    if (!control_gains_ok(MODE_POS)) return E_NO_GAINS;
    if (!(fabsf(deg) < 1.0e6f)) return E_RANGE;

    uint32_t irq = hal_irq_save();
    if (!append) s_n = 0;
    if (control_mode() != MODE_POS) control_set_mode(MODE_POS);
    control_set_target(deg);
    s_sample_ms = sample_ms;
    s_div = 0;
    s_remaining_ms = dur_ms;
    s_action = CAL_MOVE;
    hal_irq_restore(irq);
    return E_OK;
}

static int16_t sat16(float x)
{
    if (x > 32767.0f) return 32767;
    if (x < -32768.0f) return -32768;
    return (int16_t)lrintf(x);
}

/* called from the 1 kHz interrupt in the CALIB state (before control_outer_1k) */
void calib_outer_1k(void)
{
    if (s_action == CAL_NONE) return;

    if (s_div == 0 && s_n < CAL_LOG_MAX) {
        cal_sample_t *p = &s_log[s_n];
        p->pos    = encoder_counts();
        p->vel    = sat16(encoder_vel_cps());
        p->cur_ma = sat16(motor_current() * 1000.0f);
        p->duty   = sat16(motor_duty() * 10000.0f);
        s_n = (uint16_t)(s_n + 1);
    }
    if (++s_div >= s_sample_ms) s_div = 0;

    if (s_remaining_ms > 0) s_remaining_ms--;
    if (s_remaining_ms == 0) {
        if (s_action == CAL_STEP) control_set_target(0.0f);   /* brake, wait for next command */
        s_action = CAL_NONE;                                  /* MOVE: keep holding position */
    }
}
