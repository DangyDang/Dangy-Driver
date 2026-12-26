/**
 * @file    motor.c
 * @brief   Sign-magnitude H-bridge + current from 2 low-side shunts.
 *
 *  Forward (u > 0): leg A switches PWM (duty = u), leg B holds its low side on.
 *     -> motor current flows continuously through shunt R21 (net "Current 1", PB14)
 *  Reverse (u < 0): leg B switches PWM, leg A held low  -> shunt R20 (net "Current 2", PB15)
 *  u = 0 with the bridge enabled: both low sides on = brake.
 *  The single-supply op-amp only sees positive current in each shunt, so:
 *     I_motor = I(Current1) - I(Current2)
 */
#include "app.h"
#include "hal.h"
#include "params.h"
#include "board_config.h"

static float s_off_fwd_v, s_off_rev_v;     /* op-amp offset (V) measured at BOOT */
static volatile float s_current;           /* A, signed (logical direction) */
static volatile float s_duty;              /* signed duty currently applied */

void motor_init(void)
{
    s_off_fwd_v = s_off_rev_v = 0.0f;
    s_current = 0.0f;
    s_duty = 0.0f;
    motor_coast();
}

void motor_set_offsets(float off_fwd_v, float off_rev_v)
{
    s_off_fwd_v = off_fwd_v;
    s_off_rev_v = off_rev_v;
}

void motor_get_raw_volts(float *v_fwd, float *v_rev)
{
    float rf, rr;
    hal_adc_get(&rf, &rr);
    *v_fwd = rf * (ADC_VREF_V / ADC_FULL_SCALE);
    *v_rev = rr * (ADC_VREF_V / ADC_FULL_SCALE);
}

float motor_measure_current(void)
{
    float vf, vr;
    motor_get_raw_volts(&vf, &vr);

    const float k = PRM(P_I_SCALE) / (PRM(P_AMP_GAIN) * PRM(P_SHUNT));
    float i_fwd = (vf - s_off_fwd_v) * k;
    float i_rev = (vr - s_off_rev_v) * k;
    if (i_fwd < 0.0f) i_fwd = 0.0f;
    if (i_rev < 0.0f) i_rev = 0.0f;

    float i = i_fwd - i_rev;                 /* physical direction: forward = positive */
    if (PRM(P_MOT_INV) > 0.5f) i = -i;       /* convert to logical direction */
    s_current = i;
    return i;
}

float motor_current(void) { return s_current; }
float motor_duty(void)    { return s_duty; }

void motor_apply(float u)
{
    const float dmax = PRM(P_DUTY_MAX);
    if (u > dmax)  u = dmax;
    if (u < -dmax) u = -dmax;
    if (u != u)    u = 0.0f;                 /* NaN -> 0 */
    s_duty = u;

    float up = (PRM(P_MOT_INV) > 0.5f) ? -u : u;
    if (up >= 0.0f) hal_bridge_duty(up, 0.0f);
    else            hal_bridge_duty(0.0f, -up);
    hal_bridge_enable(true, true);
}

void motor_coast(void)
{
    hal_bridge_enable(false, false);
    hal_bridge_duty(0.0f, 0.0f);
    s_duty = 0.0f;
}

void motor_brake(void)
{
    hal_bridge_duty(0.0f, 0.0f);             /* IN = 0 -> low side on  */
    hal_bridge_enable(true, true);
    s_duty = 0.0f;
}
