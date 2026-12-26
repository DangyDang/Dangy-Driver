#ifndef SIM_H
#define SIM_H
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "hal.h"

typedef struct {
    double vbus, R, L, ke, J, b, tf, gear, ppr, shunt, amp_gain;
    double offset_fwd_v, offset_rev_v;
    double i, w, theta;          /* state: A, rad/s (motor shaft), rad       */
} sim_plant_t;

typedef struct { uint16_t id; uint8_t len; uint8_t d[8]; } fr_t_out;

extern sim_plant_t g_plant;
extern uint8_t  g_uart_out[1 << 20];
extern size_t   g_uart_out_n;
extern fr_t_out g_can_out[16384];
extern size_t   g_can_out_n;

void   sim_reset_hw(bool erase_flash);
void   sim_run_ticks(uint32_t n);            /* each tick = 100 us */
double sim_time(void);
bool   sim_led(led_id_t l);
bool   sim_buzz(void);
bool   sim_bridge_en(void);
void   sim_uart_inject(const void *d, size_t n);
void   sim_can_inject(uint16_t id, const uint8_t *d, uint8_t len);

#endif
