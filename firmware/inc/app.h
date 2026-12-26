/**
 * @file    app.h
 * @brief   Shared declarations for the core modules.
 */
#ifndef APP_H
#define APP_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* ======================= Device state =======================        */
typedef enum {
    ST_BOOT = 0,
    ST_IDLE,
    ST_RUN,
    ST_BRAKE,
    ST_CALIB,
    ST_FAULT,
} drv_state_t;

/* Fault flags (latched, cleared with CLEAR) */
#define F_OC_PEAK       (1u << 0)   /* instantaneous overcurrent      */
#define F_I2T           (1u << 1)   /* sustained overcurrent (I^2t)   */
#define F_STALL         (1u << 2)   /* stalled shaft                  */
#define F_ENC_DIR       (1u << 3)   /* encoder opposes the command    */
#define F_TIMEOUT       (1u << 4)   /* host command timeout           */
#define F_ADC_OFFSET    (1u << 5)   /* abnormal ADC offset at BOOT    */
#define F_CALIB_FAIL    (1u << 6)   /* GUI reported auto-PID failure  */
#define F_INTERNAL      (1u << 7)   /* internal error                 */

/* ======================= Control mode =======================      */
typedef enum {
    MODE_OPEN = 0,  /* target: duty  (-1..1)      */
    MODE_CUR  = 1,  /* target: current (A)        */
    MODE_VEL  = 2,  /* target: velocity (deg/s)   */
    MODE_POS  = 3,  /* target: angle (deg)        */
    MODE_COUNT
} ctrl_mode_t;

/* ======================= Command error codes ======================= */
typedef enum {
    E_OK = 0,
    E_UNKNOWN_CMD,
    E_BAD_ARG,
    E_BAD_STATE,
    E_NO_GAINS,
    E_CALIB_GUI_ONLY,
    E_FLASH,
    E_FAULT_ACTIVE,
    E_BUSY,
    E_RANGE,
    E_COUNT
} err_t;
const char *err_str(err_t e);

/* ======================= motor.c (H-bridge + current sensing) ======================= */
void  motor_init(void);
void  motor_set_offsets(float off_fwd_v, float off_rev_v);
void  motor_get_raw_volts(float *v_fwd, float *v_rev);
float motor_measure_current(void);       /* called from the 10 kHz ISR, returns signed A */
float motor_current(void);               /* latest measured value                  */
void  motor_apply(float u);              /* signed duty, -1..1                     */
void  motor_coast(void);
void  motor_brake(void);
float motor_duty(void);                  /* signed duty currently applied          */

/* ======================= encoder.c ======================= */
void    encoder_init(void);
void    encoder_update_1k(void);
int32_t encoder_counts(void);            /* zero offset and ENC_INV applied        */
float   encoder_pos_deg(void);
float   encoder_vel_dps(void);           /* filtered                               */
float   encoder_vel_cps(void);           /* counts/s, unfiltered                   */
void    encoder_zero(void);
float   encoder_counts_to_deg(float c);

/* ======================= control.c ======================= */
void        control_reset(void);
void        control_rezero(void);
void        control_set_mode(ctrl_mode_t m);
ctrl_mode_t control_mode(void);
void        control_set_target(float v);     /* internal units, see ctrl_mode_t */
float       control_target(void);
float       control_pos_ref(void);
bool        control_gains_ok(ctrl_mode_t m);
void        control_outer_1k(void);
float       control_inner_10k(float i_meas);
bool        control_in_position(void);

/* ======================= protect.c ======================= */
void protect_reset(void);
void protect_fast(float i);
void protect_slow(float i, float u, float vel_cps);
bool protect_can_clear(void);

/* ======================= fsm.c ======================= */
void        fsm_init(void);
void        fsm_poll(void);                  /* called from the main loop      */
drv_state_t fsm_state(void);
const char *fsm_state_str(drv_state_t s);
uint16_t    fsm_faults(void);
void        fsm_fault(uint16_t bits);        /* ISR-safe                       */
err_t       fsm_enable(void);
err_t       fsm_disable(void);
err_t       fsm_brake(void);
err_t       fsm_clear(void);
void        fsm_host_activity(void);
err_t       fsm_calib_begin(void);
err_t       fsm_calib_end(uint8_t result);   /* 0 abort, 1 success (save), 2 failure  */
bool        fsm_bridge_active(void);         /* H-bridge is being driven       */

/* Beep patterns */
typedef enum { BEEP_SHORT = 0, BEEP_DOUBLE, BEEP_LONG, BEEP_TRIPLE } beep_t;
void        ui_beep(beep_t b);

/* main.c */
void        app_init(void);
void        app_poll(void);

/* ======================= calib.c ======================= */
typedef struct __attribute__((packed)) {
    int32_t pos;      /* encoder counts (zero offset applied) */
    int16_t vel;      /* counts/s (unfiltered, saturated to int16) */
    int16_t cur_ma;   /* mA                                */
    int16_t duty;     /* duty * 10000                      */
} cal_sample_t;       /* 10 bytes                          */

#define CAL_LOG_MAX     1500u

void     calib_reset(void);
err_t    calib_step(float duty, uint16_t dur_ms, uint8_t sample_ms, bool append);
err_t    calib_move(float deg, uint16_t dur_ms, uint8_t sample_ms, bool append);
void     calib_outer_1k(void);
bool     calib_busy(void);
uint16_t calib_count(void);
uint8_t  calib_sample_ms(void);
const cal_sample_t *calib_sample(uint16_t idx);

/* ======================= telemetry ======================= */
typedef struct __attribute__((packed)) {
    uint32_t ms;
    uint8_t  state;
    uint8_t  mode;
    uint16_t faults;
    float    pos_deg;
    float    vel_rpm;
    float    current_a;
    float    duty;
    float    target;     /* communication units (%, A, rpm, deg) */
    float    pos_ref_deg;
    uint8_t  flags;      /* bit0 in_position, bit1 tuned, bit2 calib_busy, bit3 params loaded from flash */
} telemetry_t;           /* 33 bytes */

void  telemetry_fill(telemetry_t *t);
float target_to_user(ctrl_mode_t m, float v);
float target_from_user(ctrl_mode_t m, float v);

#endif /* APP_H */
