/**
 * @file    params.h
 * @brief   Parameter table (stored in flash with a CRC). Every parameter is a float.
 *
 * Units:
 *   angle: deg (OUTPUT shaft, after the gearbox), velocity: deg/s, current: A, duty: 0..1
 *   [PLACEHOLDER] = provisional value, must be measured/tuned on the real system.
 */
#ifndef PARAMS_H
#define PARAMS_H

#include <stdint.h>
#include <stdbool.h>

/*        ID               name (text cmd)  default      min       max      */
#define PARAM_TABLE(X) \
    /* --- Encoder / mechanics --- */                                              \
    X(P_CPR,          "CPR",          5764.0f,   1.0f,     1.0e7f)  /* counts/output rev = 11 PPR x4 x 131 */ \
    X(P_ENC_INV,      "ENC_INV",      0.0f,      0.0f,     1.0f)    /* invert encoder direction */                \
    X(P_MOT_INV,      "MOT_INV",      0.0f,      0.0f,     1.0f)    /* invert motor direction */                \
    /* --- Current sensing --- */                                                       \
    X(P_SHUNT,        "SHUNT",        0.010f,    1.0e-4f,  1.0f)    /* ohm, R20/R21  [PLACEHOLDER] */      \
    X(P_AMP_GAIN,     "AMP_GAIN",     16.0f,     1.0f,     1000.0f) /* 1 + R12/R11 */                      \
    X(P_I_SCALE,      "I_SCALE",      1.0f,      0.1f,     10.0f)   /* current calibration factor [PLACEHOLDER] */ \
    /* --- Limits / protection --- */                                             \
    X(P_DUTY_MAX,     "DUTY_MAX",     0.95f,     0.10f,    0.98f)   /* IR2104 bootstrap limit [PLACEHOLDER]    */ \
    X(P_I_LIMIT,      "I_LIMIT",      3.0f,      0.1f,     40.0f)   /* A, current limiter [PLACEHOLDER]  */ \
    X(P_OC_PEAK,      "OC_PEAK",      8.0f,      0.1f,     60.0f)   /* A, instantaneous overcurrent [PLACEHOLDER] */ \
    X(P_I_CONT,       "I_CONT",       2.0f,      0.1f,     40.0f)   /* A, allowed continuous current [PLACEHOLDER] */ \
    X(P_I2T_MAX,      "I2T_MAX",      20.0f,     0.1f,     1000.0f) /* A^2*s above I_CONT [PLACEHOLDER] */ \
    X(P_STALL_DUTY,   "STALL_DUTY",   0.50f,     0.05f,    1.0f)    /* minimum duty for stall detection */    \
    X(P_STALL_MS,     "STALL_MS",     2000.0f,   50.0f,    60000.0f)                                       \
    X(P_CMD_TIMEOUT,  "CMD_TIMEOUT",  0.0f,      0.0f,     60000.0f)/* ms, 0 = off */                      \
    /* --- Current loop --- */                                                     \
    X(P_CUR_KP,       "CUR_KP",       0.05f,     0.0f,     100.0f)  /* duty/A      [PLACEHOLDER] */        \
    X(P_CUR_KI,       "CUR_KI",       50.0f,     0.0f,     1.0e6f)  /* duty/(A*s)  [PLACEHOLDER] */        \
    /* --- Velocity loop (written by auto-PID) --- */                               \
    X(P_VEL_KP,       "VEL_KP",       0.0f,      0.0f,     100.0f)  /* duty/(deg/s) */                     \
    X(P_VEL_KI,       "VEL_KI",       0.0f,      0.0f,     1.0e5f)  /* duty/deg */                         \
    X(P_VEL_LPF,      "VEL_LPF",      50.0f,     1.0f,     500.0f)  /* Hz, velocity filter */                  \
    /* --- Position loop (written by auto-PID) --- */                                \
    X(P_POS_KP,       "POS_KP",       0.0f,      0.0f,     100.0f)  /* duty/deg */                         \
    X(P_POS_KI,       "POS_KI",       0.0f,      0.0f,     1.0e5f)  /* duty/(deg*s) */                     \
    X(P_POS_KD,       "POS_KD",       0.0f,      0.0f,     100.0f)  /* duty/(deg/s) */                     \
    X(P_POS_IMAX,     "POS_IMAX",     0.30f,     0.0f,     1.0f)    /* integral term limit (duty) */           \
    X(P_POS_TOL,      "POS_TOL",      1.0f,      0.0f,     1000.0f) /* counts, "in position" threshold (option A) */ \
    X(P_FRICTION,     "FRICTION",     0.0f,      0.0f,     0.5f)    /* deadband compensation duty */                \
    X(P_PROF_VMAX,    "PROF_VMAX",    0.0f,      0.0f,     1.0e5f)  /* deg/s, 0 = no profile    */         \
    X(P_PROF_AMAX,    "PROF_AMAX",    0.0f,      0.0f,     1.0e7f)  /* deg/s^2, 0 = unlimited      */      \
    /* --- Auto-PID --- */                                                      \
    X(P_CAL_DUTY_MAX, "CAL_DUTY_MAX", 0.80f,     0.05f,    0.98f)   /* maximum duty in CALIB */            \
    X(P_TUNED,        "TUNED",        0.0f,      0.0f,     1.0f)    /* 1 = PID gains from auto-tune present */        \
    X(P_MODEL_K,      "MODEL_K",      0.0f,      -1.0e9f,  1.0e9f)  /* (deg/s)/duty, written by the GUI */        \
    X(P_MODEL_TAU,    "MODEL_TAU",    0.0f,      0.0f,     100.0f)  /* s, written by the GUI */                   \
    /* --- Communication (takes effect after REBOOT) --- */                            \
    X(P_UART_BAUD,    "UART_BAUD",    115200.0f, 9600.0f,  3000000.0f)                                     \
    X(P_CAN_BAUD,     "CAN_BAUD",     500000.0f, 125000.0f,1000000.0f) /* not final [PLACEHOLDER] */     \
    X(P_CAN_NODE,     "CAN_NODE",     1.0f,      1.0f,     63.0f)                                          \

typedef enum {
#define X_ENUM(id, name, def, mn, mx) id,
    PARAM_TABLE(X_ENUM)
#undef X_ENUM
    P_COUNT
} param_id_t;

void        params_init(void);              /* read flash, bad CRC -> defaults */
bool        params_loaded_from_flash(void);
float       param_get(param_id_t id);
bool        param_set(param_id_t id, float v);   /* false if out of range  */
float       param_min(param_id_t id);
float       param_max(param_id_t id);
const char *param_name(param_id_t id);
int         param_find(const char *name);   /* -1 if not found */
void        params_defaults(void);
bool        params_save(void);

/* fast access from interrupts */
extern volatile float g_param[P_COUNT];
#define PRM(id) (g_param[(id)])

#endif /* PARAMS_H */
