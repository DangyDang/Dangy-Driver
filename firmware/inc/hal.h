/**
 * @file    hal.h
 * @brief   Hardware abstraction layer. The core/comm layers only call these functions,
 *          so a PC simulation can be built as well (sim/hal_sim.c).
 *          Real hardware: src/board/hal_at32.c
 */
#ifndef HAL_H
#define HAL_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

typedef enum { LED_CALIB = 0, LED_READY, LED_OC, LED_COUNT } led_id_t;

/* Initialise all hardware. The H-bridge is always off (EN = 0) after this call. */
void     hal_init(uint32_t uart_baud, uint32_t can_baud);
/* Enable the 10 kHz control interrupt (calls app_ctrl_isr()). */
void     hal_start_control_tick(void);

/* Time      */
uint32_t hal_millis(void);
uint32_t hal_cycles(void);              /* 32-bit CPU cycle counter (DWT->CYCCNT) */
uint32_t hal_cycles_per_sec(void);

/* Critical sections */
uint32_t hal_irq_save(void);
void     hal_irq_restore(uint32_t state);

/* H-bridge. duty_a/duty_b: high-side on-time ratio of each leg, 0..1. */
void     hal_bridge_enable(bool en_a, bool en_b);
void     hal_bridge_duty(float duty_a, float duty_b);

/* Current ADC: average (0..4095) over the latest DMA window.      */
void     hal_adc_get(float *raw_fwd, float *raw_rev);

/* Encoder: current count + (count, CYCCNT timestamp) at the latest edge.  */
void     hal_enc_snapshot(int32_t *count_now, int32_t *edge_count, uint32_t *edge_cycles);

/* LEDs / buzzer */
void     hal_led(led_id_t led, bool on);
void     hal_buzzer(bool on);

/* UART */
int      hal_uart_getc(void);                         /* -1 if empty */
size_t   hal_uart_write(const uint8_t *data, size_t len); /* returns the number of bytes queued */
size_t   hal_uart_tx_free(void);

/* CAN (standard 11-bit ID) */
bool     hal_can_send(uint16_t id, const uint8_t *data, uint8_t len);
bool     hal_can_recv(uint16_t *id, uint8_t *data, uint8_t *len);
bool     hal_can_set_baud(uint32_t baud);

/* Parameter flash */
const void *hal_param_flash_ptr(void);
bool     hal_param_flash_write(const void *data, size_t len);

/* Miscellaneous */
void     hal_wdt_kick(void);
void     hal_reboot(void);

/* Callback invoked by the HAL from the 10 kHz interrupt (defined in the app). */
void     app_ctrl_isr(void);

#endif /* HAL_H */
