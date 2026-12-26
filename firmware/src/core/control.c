/**
 * @file    control.c
 * @brief   Control loops.
 *
 *  1 kHz outer loop:
 *    OPEN : u = target (duty)
 *    VEL  : velocity PI -> duty              (model w/u = K/(tau s + 1))
 *    POS  : position PID -> duty, D acts on measured velocity (no error derivative)
 *           (model theta/u = K / (s (tau s + 1)))
 *           optional trapezoidal profile (PROF_VMAX/PROF_AMAX)
 *    CUR  : i_ref = target
 *  10 kHz inner loop:
 *    CUR  : current PI -> duty
 *    all modes: I_LIMIT current limiter (scales duty down above the threshold)
 */
#include "app.h"
#include "params.h"
#include "board_config.h"
#include "hal.h"
#include <math.h>

static volatile ctrl_mode_t s_mode = MODE_OPEN;
static volatile float s_target;

static float s_u_cmd;        /* duty requested by the outer loop */
static float s_i_ref;        /* A, CUR mode                */
static float s_vel_int;
static float s_pos_int;
static float s_cur_int;
static float s_pos_ref;      /* deg, after the profile     */
static float s_vel_ref;      /* deg/s, from the profile    */
static float s_lim = 1.0f;   /* current limiter factor     */
static volatile bool s_in_pos;

static inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
static inline float sgnf(float x) { return (x > 0.0f) ? 1.0f : ((x < 0.0f) ? -1.0f : 0.0f); }

void control_reset(void)
{
    uint32_t irq = hal_irq_save();
    s_u_cmd = 0.0f;
    s_i_ref = 0.0f;
    s_vel_int = s_pos_int = s_cur_int = 0.0f;
    s_pos_ref = encoder_pos_deg();
    s_vel_ref = 0.0f;
    s_lim = 1.0f;
    s_in_pos = false;
    hal_irq_restore(irq);
}

/* Mode change: reset the loops + reset the setpoint (POS: hold current position, others: 0).
 * ENABLE does NOT clear the setpoint, so "SET POS 90" then "ENABLE" moves to 90 deg.    */
void control_set_mode(ctrl_mode_t m)
{
    if (m >= MODE_COUNT) return;
    uint32_t irq = hal_irq_save();
    s_mode = m;
    control_reset();
    s_target = (m == MODE_POS) ? s_pos_ref : 0.0f;
    hal_irq_restore(irq);
}

/* Call after encoder_zero(): moves the position loop to the new coordinate origin */
void control_rezero(void)
{
    uint32_t irq = hal_irq_save();
    control_reset();
    if (s_mode == MODE_POS) s_target = s_pos_ref;
    hal_irq_restore(irq);
}

ctrl_mode_t control_mode(void)   { return s_mode; }
void  control_set_target(float v) { if (v == v) s_target = v; }
float control_target(void)       { return s_target; }
float control_pos_ref(void)      { return s_pos_ref; }
bool  control_in_position(void)  { return s_in_pos; }

bool control_gains_ok(ctrl_mode_t m)
{
    switch (m) {
    case MODE_OPEN: return true;
    case MODE_CUR:  return PRM(P_CUR_KP) > 0.0f || PRM(P_CUR_KI) > 0.0f;
    case MODE_VEL:  return PRM(P_VEL_KP) > 0.0f || PRM(P_VEL_KI) > 0.0f;
    case MODE_POS:  return PRM(P_POS_KP) > 0.0f;
    default:        return false;
    }
}

/* Trapezoidal profile: move s_pos_ref to target with limited velocity/acceleration */
static void profile_step(float target)
{
    const float vmax = PRM(P_PROF_VMAX);
    const float amax = PRM(P_PROF_AMAX);
    if (vmax <= 0.0f) { s_pos_ref = target; s_vel_ref = 0.0f; return; }

    float d = target - s_pos_ref;
    float v_des = sgnf(d) * vmax;
    if (amax > 0.0f) {
        float v_stop = sqrtf(2.0f * amax * fabsf(d));
        if (fabsf(v_des) > v_stop) v_des = sgnf(d) * v_stop;
        float dv = amax * OUTER_DT;
        s_vel_ref += clampf(v_des - s_vel_ref, -dv, dv);
    } else {
        s_vel_ref = v_des;
    }
    float step = s_vel_ref * OUTER_DT;
    if (fabsf(step) >= fabsf(d) || fabsf(d) < 1.0e-6f) { s_pos_ref = target; s_vel_ref = 0.0f; }
    else s_pos_ref += step;
}

void control_outer_1k(void)
{
    const float dmax = PRM(P_DUTY_MAX);
    const float fr   = PRM(P_FRICTION);
    const float vel  = encoder_vel_dps();
    float u = 0.0f;

    switch (s_mode) {
    case MODE_OPEN:
        u = clampf(s_target, -1.0f, 1.0f);
        s_in_pos = false;
        break;

    case MODE_CUR:
        s_i_ref = clampf(s_target, -PRM(P_I_LIMIT), PRM(P_I_LIMIT));
        s_in_pos = false;
        break;

    case MODE_VEL: {
        float e = s_target - vel;
        float integ = clampf(s_vel_int + PRM(P_VEL_KI) * e * OUTER_DT, -dmax, dmax);
        u = PRM(P_VEL_KP) * e + integ + fr * sgnf(s_target);
        /* anti-windup: do not integrate while saturated in the same direction as the error */
        if (!(fabsf(u) > dmax && sgnf(u) == sgnf(e))) s_vel_int = integ;
        s_in_pos = false;
        break;
    }

    case MODE_POS: {
        profile_step(s_target);
        const float pos = encoder_pos_deg();
        const float e = s_pos_ref - pos;
        const float tol_deg = encoder_counts_to_deg(PRM(P_POS_TOL));
        float integ = clampf(s_pos_int + PRM(P_POS_KI) * e * OUTER_DT,
                             -PRM(P_POS_IMAX), PRM(P_POS_IMAX));
        u = PRM(P_POS_KP) * e + integ + PRM(P_POS_KD) * (s_vel_ref - vel);
        if (fabsf(e) > tol_deg) u += fr * sgnf(e);        /* deadband compensation outside the tolerance band */
        if (!(fabsf(u) > dmax && sgnf(u) == sgnf(e))) s_pos_int = integ;
        s_in_pos = (s_pos_ref == s_target) && (fabsf(s_target - pos) <= tol_deg + 1.0e-6f);
        break;
    }
    default:
        break;
    }
    s_u_cmd = clampf(u, -dmax, dmax);
}

float control_inner_10k(float i_meas)
{
    const float dmax = PRM(P_DUTY_MAX);
    float u;

    if (s_mode == MODE_CUR) {
        float e = s_i_ref - i_meas;
        float integ = clampf(s_cur_int + PRM(P_CUR_KI) * e * CTRL_DT, -dmax, dmax);
        u = PRM(P_CUR_KP) * e + integ;
        if (!(fabsf(u) > dmax && sgnf(u) == sgnf(e))) s_cur_int = integ;
    } else {
        u = s_u_cmd;
    }

    /* current limiter: fast reduction above the limit, recovery in ~50 ms */
    const float ilim = PRM(P_I_LIMIT);
    float excess = fabsf(i_meas) - ilim;
    if (excess > 0.0f) s_lim -= 0.05f * excess / ilim;
    else               s_lim += 0.002f;
    s_lim = clampf(s_lim, 0.0f, 1.0f);

    return clampf(u, -dmax, dmax) * s_lim;
}
