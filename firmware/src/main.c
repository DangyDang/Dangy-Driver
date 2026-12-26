/**
 * @file    main.c
 * @brief   DangyDrv V1 firmware - DC motor driver (AT32F423CBT7, 2x IR2104 H-bridge).
 *
 *  Timing:
 *    TMR6 10 kHz  -> app_ctrl_isr(): current sensing, fast protection, inner loop;
 *                    every 10th tick: encoder, outer loop, CALIB, slow protection
 *    main loop    -> communication (UART/CAN), FSM, LEDs/buzzer, telemetry, watchdog
 */
#include "app.h"
#include "hal.h"
#include "params.h"
#include "comm.h"
#include "rtt.h"
#include "board_config.h"

static uint8_t s_div;

/* ======================= 10 kHz control interrupt ======================= */
void app_ctrl_isr(void)
{
    const float i = motor_measure_current();
    protect_fast(i);

    drv_state_t st = fsm_state();

    if (++s_div >= OUTER_DIV) {
        s_div = 0;
        encoder_update_1k();
        if (st == ST_CALIB) calib_outer_1k();
        if (st == ST_RUN || st == ST_CALIB) control_outer_1k();
        protect_slow(i, motor_duty(), encoder_vel_cps());
        st = fsm_state();                     /* may have just entered FAULT */
    }

    switch (st) {
    case ST_RUN:
    case ST_CALIB:
        motor_apply(control_inner_10k(i));
        break;
    case ST_BRAKE:
        motor_brake();
        break;
    default:
        motor_coast();
        break;
    }
}

/* ======================= Common utilities ======================= */
const char *err_str(err_t e)
{
    static const char *s[E_COUNT] = {
        "OK", "UNKNOWN_CMD", "BAD_ARG", "BAD_STATE", "NO_GAINS",
        "CALIB_GUI_ONLY", "FLASH", "FAULT_ACTIVE", "BUSY", "RANGE"
    };
    return (e < E_COUNT) ? s[e] : "?";
}

/* Communication units: OPEN %, CUR A, VEL rpm (output shaft), POS deg */
float target_to_user(ctrl_mode_t m, float v)
{
    switch (m) {
    case MODE_OPEN: return v * 100.0f;
    case MODE_VEL:  return v / 6.0f;          /* deg/s -> rpm */
    default:        return v;
    }
}

float target_from_user(ctrl_mode_t m, float v)
{
    switch (m) {
    case MODE_OPEN: return v / 100.0f;
    case MODE_VEL:  return v * 6.0f;          /* rpm -> deg/s */
    default:        return v;
    }
}

void telemetry_fill(telemetry_t *t)
{
    ctrl_mode_t m = control_mode();
    t->ms          = hal_millis();
    t->state       = (uint8_t)fsm_state();
    t->mode        = (uint8_t)m;
    t->faults      = fsm_faults();
    t->pos_deg     = encoder_pos_deg();
    t->vel_rpm     = encoder_vel_dps() / 6.0f;
    t->current_a   = motor_current();
    t->duty        = motor_duty();
    t->target      = target_to_user(m, control_target());
    t->pos_ref_deg = control_pos_ref();
    t->flags       = (uint8_t)((control_in_position() ? 1u : 0u)
                             | ((PRM(P_TUNED) > 0.5f) ? 2u : 0u)
                             | (calib_busy() ? 4u : 0u)
                             | (params_loaded_from_flash() ? 8u : 0u));
}

/* ======================= main ======================= */
void app_init(void)
{
    rtt_init();
    params_init();
    hal_init((uint32_t)PRM(P_UART_BAUD), (uint32_t)PRM(P_CAN_BAUD));

    motor_init();
    encoder_init();
    control_set_mode(MODE_OPEN);
    protect_reset();
    calib_reset();
    fsm_init();
    comm_init();

    hal_start_control_tick();
}

void app_poll(void)
{
    comm_poll();
    fsm_poll();
    hal_wdt_kick();
}

#ifndef DANGYDRV_SIM
int main(void)
{
    app_init();
    for (;;) app_poll();
}
#endif
