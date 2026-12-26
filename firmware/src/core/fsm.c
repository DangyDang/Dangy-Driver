/**
 * @file    fsm.c
 * @brief   State machine: BOOT -> IDLE <-> RUN/BRAKE, CALIB (GUI only), FAULT.
 *          Also drives the status LEDs + buzzer.
 */
#include "app.h"
#include "hal.h"
#include "params.h"
#include "board_config.h"

#define BOOT_SETTLE_MS     50u      /* wait for ADC/op-amp to settle   */
#define BOOT_SAMPLES       200u     /* offset samples (1 sample / ms)   */
#define CALIB_HOST_TIMEOUT 1000u    /* ms of silence in CALIB -> abort  */

static volatile drv_state_t s_state = ST_BOOT;
static volatile uint16_t    s_faults;
static volatile uint32_t    s_last_host_ms;

/* BOOT */
static uint32_t s_boot_t0, s_boot_last;
static uint32_t s_boot_n;
static float    s_boot_sum_f, s_boot_sum_r;

/* buzzer */
static volatile uint8_t s_beep_req;       /* 0 = none, b+1 = pattern b */
static const uint16_t *s_beep_seq;
static uint8_t  s_beep_idx;
static uint32_t s_beep_t;

static const uint16_t BEEP_SEQ_SHORT[]  = { 80, 0 };
static const uint16_t BEEP_SEQ_DOUBLE[] = { 80, 100, 80, 0 };
static const uint16_t BEEP_SEQ_LONG[]   = { 600, 0 };
static const uint16_t BEEP_SEQ_TRIPLE[] = { 80, 80, 80, 80, 80, 0 };

const char *fsm_state_str(drv_state_t s)
{
    static const char *n[] = { "BOOT", "IDLE", "RUN", "BRAKE", "CALIB", "FAULT" };
    return (s <= ST_FAULT) ? n[s] : "?";
}

void ui_beep(beep_t b) { s_beep_req = (uint8_t)(b + 1); }

void fsm_init(void)
{
    s_state = ST_BOOT;
    s_faults = 0;
    s_boot_t0 = hal_millis();
    s_boot_last = s_boot_t0;
    s_boot_n = 0;
    s_boot_sum_f = s_boot_sum_r = 0.0f;
    s_last_host_ms = s_boot_t0;
    motor_coast();
    ui_beep(BEEP_SHORT);
}

drv_state_t fsm_state(void)  { return s_state; }
uint16_t    fsm_faults(void) { return s_faults; }
void fsm_host_activity(void) { s_last_host_ms = hal_millis(); }

bool fsm_bridge_active(void)
{
    return s_state == ST_RUN || s_state == ST_CALIB;
}

void fsm_fault(uint16_t bits)
{
    uint32_t irq = hal_irq_save();
    motor_coast();
    bool first = (s_state != ST_FAULT);
    s_faults |= bits;
    s_state = ST_FAULT;
    hal_irq_restore(irq);
    if (first) ui_beep((bits & F_CALIB_FAIL) ? BEEP_LONG : BEEP_TRIPLE);
}

err_t fsm_enable(void)
{
    if (s_state == ST_FAULT) return E_FAULT_ACTIVE;
    if (s_state != ST_IDLE && s_state != ST_BRAKE && s_state != ST_RUN) return E_BAD_STATE;
    if (!control_gains_ok(control_mode())) return E_NO_GAINS;
    if (s_state == ST_RUN) return E_OK;
    control_reset();
    s_state = ST_RUN;
    return E_OK;
}

err_t fsm_disable(void)
{
    if (s_state == ST_RUN || s_state == ST_BRAKE || s_state == ST_IDLE) {
        uint32_t irq = hal_irq_save();
        s_state = ST_IDLE;
        motor_coast();
        hal_irq_restore(irq);
        return E_OK;
    }
    return E_BAD_STATE;
}

err_t fsm_brake(void)
{
    if (s_state == ST_RUN || s_state == ST_IDLE || s_state == ST_BRAKE) {
        uint32_t irq = hal_irq_save();
        s_state = ST_BRAKE;
        motor_brake();
        hal_irq_restore(irq);
        return E_OK;
    }
    return E_BAD_STATE;
}

err_t fsm_clear(void)
{
    if (s_state != ST_FAULT) { s_faults = 0; return E_OK; }
    if (!protect_can_clear()) return E_BUSY;
    uint32_t irq = hal_irq_save();
    s_faults = 0;
    s_state = ST_IDLE;
    motor_coast();
    hal_irq_restore(irq);
    return E_OK;
}

err_t fsm_calib_begin(void)
{
    if (s_state == ST_FAULT) return E_FAULT_ACTIVE;
    if (s_state == ST_CALIB) return E_OK;
    if (s_state != ST_IDLE) return E_BAD_STATE;
    calib_reset();
    control_set_mode(MODE_OPEN);
    control_set_target(0.0f);
    protect_reset();
    fsm_host_activity();
    s_state = ST_CALIB;
    return E_OK;
}

err_t fsm_calib_end(uint8_t result)
{
    if (s_state != ST_CALIB) return E_BAD_STATE;

    uint32_t irq = hal_irq_save();
    calib_reset();
    control_set_mode(MODE_OPEN);
    s_state = ST_IDLE;
    motor_coast();
    hal_irq_restore(irq);

    if (result == 1) {
        param_set(P_TUNED, 1.0f);
        if (!params_save()) { ui_beep(BEEP_LONG); return E_FLASH; }
        ui_beep(BEEP_DOUBLE);
    } else if (result == 2) {
        fsm_fault(F_CALIB_FAIL);
    } else {
        ui_beep(BEEP_LONG);
    }
    return E_OK;
}

/* ---------------------------------------------------------------- */
static void boot_poll(uint32_t now)
{
    if (now - s_boot_t0 < BOOT_SETTLE_MS) return;
    if (now == s_boot_last) return;
    s_boot_last = now;

    float vf, vr;
    motor_get_raw_volts(&vf, &vr);
    s_boot_sum_f += vf;
    s_boot_sum_r += vr;
    if (++s_boot_n < BOOT_SAMPLES) return;

    float of = s_boot_sum_f / (float)s_boot_n;
    float orv = s_boot_sum_r / (float)s_boot_n;
    if (of > ADC_OFFSET_MAX_V || orv > ADC_OFFSET_MAX_V) {
        fsm_fault(F_ADC_OFFSET);
        return;
    }
    motor_set_offsets(of, orv);
    protect_reset();
    s_state = ST_IDLE;
}

static void timeout_poll(uint32_t now)
{
    uint32_t idle = now - s_last_host_ms;
    if (s_state == ST_RUN) {
        float to = PRM(P_CMD_TIMEOUT);
        if (to > 0.0f && idle > (uint32_t)to) fsm_fault(F_TIMEOUT);
    } else if (s_state == ST_CALIB) {
        if (idle > CALIB_HOST_TIMEOUT) fsm_calib_end(0);
    }
}

static bool blink(uint32_t now, uint32_t period_ms)
{
    return (now % period_ms) < (period_ms / 2);
}

static void led_poll(uint32_t now)
{
    drv_state_t st = s_state;
    bool ready = false, cal = false, oc = false;

    switch (st) {
    case ST_IDLE:  ready = blink(now, 1000); break;
    case ST_RUN:   ready = true; break;
    case ST_BRAKE: ready = blink(now, 200); break;
    case ST_CALIB: ready = blink(now, 1000); break;
    default:       ready = false; break;
    }

    if (st == ST_CALIB)            cal = blink(now, 500);
    else                           cal = PRM(P_TUNED) > 0.5f;

    if (st == ST_FAULT) {
        /* blink n times (n = lowest fault bit + 1), pause 1 s */
        uint16_t f = s_faults;
        uint32_t n = 1;
        while (f && !(f & 1u)) { f >>= 1; n++; }
        uint32_t cycle = n * 400u + 1000u;
        uint32_t t = now % cycle;
        oc = (t < n * 400u) && ((t % 400u) < 200u);
    }

    hal_led(LED_READY, ready);
    hal_led(LED_CALIB, cal);
    hal_led(LED_OC, oc);
}

static void beep_poll(uint32_t now)
{
    uint8_t req = s_beep_req;
    if (req) {
        s_beep_req = 0;
        switch ((beep_t)(req - 1)) {
        case BEEP_DOUBLE: s_beep_seq = BEEP_SEQ_DOUBLE; break;
        case BEEP_LONG:   s_beep_seq = BEEP_SEQ_LONG;   break;
        case BEEP_TRIPLE: s_beep_seq = BEEP_SEQ_TRIPLE; break;
        default:          s_beep_seq = BEEP_SEQ_SHORT;  break;
        }
        s_beep_idx = 0;
        s_beep_t = now;
        hal_buzzer(true);
        return;
    }
    if (!s_beep_seq) return;
    if (now - s_beep_t >= s_beep_seq[s_beep_idx]) {
        s_beep_idx++;
        s_beep_t = now;
        if (s_beep_seq[s_beep_idx] == 0) { s_beep_seq = 0; hal_buzzer(false); return; }
        hal_buzzer((s_beep_idx & 1u) == 0);    /* even index = on, odd = pause */
    }
}

void fsm_poll(void)
{
    uint32_t now = hal_millis();
    if (s_state == ST_BOOT) boot_poll(now);
    timeout_poll(now);
    led_poll(now);
    beep_poll(now);
}
