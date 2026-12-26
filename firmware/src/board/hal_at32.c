/**
 * @file    hal_at32.c
 * @brief   HAL for AT32F423CBT7 (DangyDrv), using the Artery BSP (at32f423_*.c).
 *
 *  Resources:
 *    TMR13 CH1C (PA5)  leg A PWM          TMR14 CH1 (PA4)  leg B PWM
 *    TMR2 (PA0/PA1)    encoder x4 32-bit  EXINT0/1         encoder edge timestamps
 *    TMR6              10 kHz interrupt   TMR4 CH4 (PB9)   buzzer
 *    ADC1 IN25/IN26 + circular DMA1 CH1    USART2 (PA2/PA3)  CAN1 (PA12 TX / PA11 RX)
 *    SysTick 1 kHz, DWT CYCCNT, WDT ~500 ms, last flash sector for parameters
 *
 *  Interrupt priorities (group 4, lower number = higher priority):
 *    EXINT0/1 = 0, TMR6 = 1, CAN RX = 2, USART2 = 3, SysTick = 4
 */
#include "at32f423.h"
#include "at32f423_clock.h"
#include "hal.h"
#include "board_config.h"
#include "ringbuf.h"
#include <string.h>

/* ------------------------------------------------------------------ */
static volatile uint32_t s_ms;
static crm_clocks_freq_type s_clk;
static uint32_t s_pwm_period;                 /* ARR + 1 */
static uint32_t s_buzz_period;
static bool     s_can_ok;

static volatile uint16_t s_adc_buf[ADC_DMA_PAIRS * 2];

static volatile int32_t  s_edge_cnt;
static volatile uint32_t s_edge_cyc;

#define UART_TX_SIZE  2048u
#define UART_RX_SIZE  512u
static uint8_t   s_uart_tx_mem[UART_TX_SIZE], s_uart_rx_mem[UART_RX_SIZE];
static ringbuf_t s_uart_tx, s_uart_rx;

#define CAN_RXQ 32u
typedef struct { uint16_t id; uint8_t len; uint8_t d[8]; } can_frame_t;
static can_frame_t       s_can_rxq[CAN_RXQ];
static volatile uint32_t s_can_rx_head, s_can_rx_tail;

/* ------------------------------------------------------------------ */
static uint32_t tmr_apb1_clk(void)
{
    /* APB1 divider != 1 -> timer clock = 2 x PCLK1 */
    return (s_clk.apb1_freq < s_clk.ahb_freq) ? 2u * s_clk.apb1_freq : s_clk.apb1_freq;
}

static void gpio_out(gpio_type *port, uint16_t pins)
{
    gpio_init_type g;
    gpio_default_para_init(&g);
    g.gpio_pins = pins;
    g.gpio_mode = GPIO_MODE_OUTPUT;
    g.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;
    g.gpio_pull = GPIO_PULL_NONE;
    g.gpio_drive_strength = GPIO_DRIVE_STRENGTH_MODERATE;
    gpio_init(port, &g);
}

static void gpio_mux(gpio_type *port, uint16_t pins, gpio_pull_type pull)
{
    gpio_init_type g;
    gpio_default_para_init(&g);
    g.gpio_pins = pins;
    g.gpio_mode = GPIO_MODE_MUX;
    g.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;
    g.gpio_pull = pull;
    g.gpio_drive_strength = GPIO_DRIVE_STRENGTH_STRONGER;
    gpio_init(port, &g);
}

/* Drive EN = 0 as early as possible (PA15 defaults to JTDI with pull-up) */
static void gpio_early(void)
{
    crm_periph_clock_enable(CRM_GPIOA_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOB_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOC_PERIPH_CLOCK, TRUE);

    gpio_bits_reset(EN1_PORT, EN1_PIN);
    gpio_bits_reset(EN2_PORT, EN2_PIN);
    gpio_out(EN1_PORT, EN1_PIN);
    gpio_out(EN2_PORT, EN2_PIN);
    gpio_bits_reset(EN1_PORT, EN1_PIN);
    gpio_bits_reset(EN2_PORT, EN2_PIN);

    gpio_out(LED_CALIB_PORT, LED_CALIB_PIN);
    gpio_out(LED_READY_PORT, LED_READY_PIN);
    gpio_out(LED_OC_PORT, LED_OC_PIN);
    gpio_bits_reset(LED_CALIB_PORT, LED_CALIB_PIN);
    gpio_bits_reset(LED_READY_PORT, LED_READY_PIN);
    gpio_bits_reset(LED_OC_PORT, LED_OC_PIN);
}

/* ------------------------------------------------------------------ */
static void pwm_init(void)
{
    tmr_output_config_type oc;

    crm_periph_clock_enable(CRM_TMR13_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_TMR14_PERIPH_CLOCK, TRUE);

    s_pwm_period = tmr_apb1_clk() / PWM_FREQ_HZ;          /* 144 MHz / 20 kHz = 7200 */

    /* Leg A: TMR13 CH1C   */
    tmr_base_init(PWM1_TMR, s_pwm_period - 1u, 0);
    tmr_cnt_dir_set(PWM1_TMR, TMR_COUNT_UP);
    tmr_output_default_para_init(&oc);
    oc.oc_mode          = TMR_OUTPUT_CONTROL_PWM_MODE_A;
    oc.oc_output_state  = FALSE;
    oc.occ_output_state = TRUE;
    oc.oc_polarity      = TMR_OUTPUT_ACTIVE_HIGH;
    oc.occ_polarity     = PWM1_OCC_INVERT ? TMR_OUTPUT_ACTIVE_LOW : TMR_OUTPUT_ACTIVE_HIGH;
    oc.oc_idle_state    = FALSE;
    oc.occ_idle_state   = FALSE;
    tmr_output_channel_config(PWM1_TMR, TMR_SELECT_CHANNEL_1, &oc);
    tmr_channel_value_set(PWM1_TMR, TMR_SELECT_CHANNEL_1, 0);
    tmr_output_channel_buffer_enable(PWM1_TMR, TMR_SELECT_CHANNEL_1, TRUE);
    tmr_period_buffer_enable(PWM1_TMR, TRUE);
    tmr_output_enable(PWM1_TMR, TRUE);                     /* OEN bit (timer has a complementary output) */

    /* Leg B: TMR14 CH1   */
    tmr_base_init(PWM2_TMR, s_pwm_period - 1u, 0);
    tmr_cnt_dir_set(PWM2_TMR, TMR_COUNT_UP);
    tmr_output_default_para_init(&oc);
    oc.oc_mode         = TMR_OUTPUT_CONTROL_PWM_MODE_A;
    oc.oc_output_state = TRUE;
    oc.oc_polarity     = TMR_OUTPUT_ACTIVE_HIGH;
    oc.oc_idle_state   = FALSE;
    tmr_output_channel_config(PWM2_TMR, TMR_SELECT_CHANNEL_1, &oc);
    tmr_output_enable(PWM2_TMR, TRUE);  
    tmr_channel_value_set(PWM2_TMR, TMR_SELECT_CHANNEL_1, 0);
    tmr_output_channel_buffer_enable(PWM2_TMR, TMR_SELECT_CHANNEL_1, TRUE);
    tmr_period_buffer_enable(PWM2_TMR, TRUE);

    gpio_mux(PWM1_PORT, PWM1_PIN, GPIO_PULL_DOWN);
    gpio_mux(PWM2_PORT, PWM2_PIN, GPIO_PULL_DOWN);
    gpio_pin_mux_config(PWM1_PORT, PWM1_PIN_SOURCE, PWM1_MUX);
    gpio_pin_mux_config(PWM2_PORT, PWM2_PIN_SOURCE, PWM2_MUX);

    tmr_counter_enable(PWM1_TMR, TRUE);
    tmr_counter_enable(PWM2_TMR, TRUE);
}

void hal_bridge_duty(float duty_a, float duty_b)
{
    if (duty_a < 0.0f) duty_a = 0.0f;
    if (duty_a > 1.0f) duty_a = 1.0f;
    if (duty_b < 0.0f) duty_b = 0.0f;
    if (duty_b > 1.0f) duty_b = 1.0f;
    tmr_channel_value_set(PWM1_TMR, TMR_SELECT_CHANNEL_1, (uint32_t)(duty_a * (float)s_pwm_period));
    tmr_channel_value_set(PWM2_TMR, TMR_SELECT_CHANNEL_1, (uint32_t)(duty_b * (float)s_pwm_period));
}

void hal_bridge_enable(bool en_a, bool en_b)
{
    gpio_bits_write(EN1_PORT, EN1_PIN, en_a ? TRUE : FALSE);
    gpio_bits_write(EN2_PORT, EN2_PIN, en_b ? TRUE : FALSE);
}

/* ------------------------------------------------------------------ */
static void adc_dma_init(void)
{
    gpio_init_type g;
    gpio_default_para_init(&g);
    g.gpio_pins = ISENSE_FWD_PIN | ISENSE_REV_PIN;
    g.gpio_mode = GPIO_MODE_ANALOG;
    g.gpio_pull = GPIO_PULL_NONE;
    gpio_init(ISENSE_FWD_PORT, &g);

    /* circular DMA1 CH1, ADC1 -> s_adc_buf */
    dma_init_type d;
    crm_periph_clock_enable(CRM_DMA1_PERIPH_CLOCK, TRUE);
    dma_reset(DMA1_CHANNEL1);
    dma_default_para_init(&d);
    d.buffer_size = ADC_DMA_PAIRS * 2u;
    d.direction = DMA_DIR_PERIPHERAL_TO_MEMORY;
    d.memory_base_addr = (uint32_t)s_adc_buf;
    d.memory_data_width = DMA_MEMORY_DATA_WIDTH_HALFWORD;
    d.memory_inc_enable = TRUE;
    d.peripheral_base_addr = (uint32_t)&(ADC1->odt);
    d.peripheral_data_width = DMA_PERIPHERAL_DATA_WIDTH_HALFWORD;
    d.peripheral_inc_enable = FALSE;
    d.priority = DMA_PRIORITY_HIGH;
    d.loop_mode_enable = TRUE;
    dma_init(DMA1_CHANNEL1, &d);
    dmamux_enable(DMA1, TRUE);
    dmamux_init(DMA1MUX_CHANNEL1, DMAMUX_DMAREQ_ID_ADC1);
    dma_channel_enable(DMA1_CHANNEL1, TRUE);

    /* ADC1: 2 channels, continuous scan. ADCCLK = 144/6 = 24 MHz,
     * each conversion (92.5 + 12.5) cycles = 4.4 us -> 16-pair window ~ 140 us   */
    adc_common_config_type ac;
    adc_base_config_type ab;
    crm_periph_clock_enable(CRM_ADC1_PERIPH_CLOCK, TRUE);
    adc_reset();
    crm_adc_clock_select(CRM_ADC_CLOCK_SOURCE_HCLK);
    adc_common_default_para_init(&ac);
    ac.div = ADC_HCLK_DIV_6;
    ac.tempervintrv_state = FALSE;
    adc_common_config(&ac);

    adc_base_default_para_init(&ab);
    ab.sequence_mode = TRUE;
    ab.repeat_mode = TRUE;
    ab.data_align = ADC_RIGHT_ALIGNMENT;
    ab.ordinary_channel_length = 2;
    adc_base_config(ADC1, &ab);
    adc_resolution_set(ADC1, ADC_RESOLUTION_12B);
    adc_ordinary_channel_set(ADC1, ISENSE_FWD_CH, 1, ADC_SAMPLETIME_92_5);
    adc_ordinary_channel_set(ADC1, ISENSE_REV_CH, 2, ADC_SAMPLETIME_92_5);
    adc_ordinary_conversion_trigger_set(ADC1, ADC_ORDINARY_TRIG_TMR1CH1, ADC_ORDINARY_TRIG_EDGE_NONE);
    adc_dma_mode_enable(ADC1, TRUE);
    adc_dma_request_repeat_enable(ADC1, TRUE);

    adc_enable(ADC1, TRUE);
    while (adc_flag_get(ADC1, ADC_RDY_FLAG) == RESET) {}
    adc_calibration_init(ADC1);
    while (adc_calibration_init_status_get(ADC1)) {}
    adc_calibration_start(ADC1);
    while (adc_calibration_status_get(ADC1)) {}

    adc_ordinary_software_trigger_enable(ADC1, TRUE);
}

void hal_adc_get(float *raw_fwd, float *raw_rev)
{
    uint32_t sf = 0, sr = 0;
    for (uint32_t k = 0; k < ADC_DMA_PAIRS; k++) {
        sf += s_adc_buf[2u * k];
        sr += s_adc_buf[2u * k + 1u];
    }
    *raw_fwd = (float)sf / (float)ADC_DMA_PAIRS;
    *raw_rev = (float)sr / (float)ADC_DMA_PAIRS;
}

/* ------------------------------------------------------------------ */
static void encoder_hw_init(void)
{
    crm_periph_clock_enable(CRM_TMR2_PERIPH_CLOCK, TRUE);
    gpio_mux(ENC_PORT, ENC_A_PIN | ENC_B_PIN, GPIO_PULL_UP);   /* Hall encoders are usually open-drain */
    gpio_pin_mux_config(ENC_PORT, ENC_A_SOURCE, ENC_MUX);
    gpio_pin_mux_config(ENC_PORT, ENC_B_SOURCE, ENC_MUX);

    tmr_32_bit_function_enable(ENC_TMR, TRUE);
    tmr_base_init(ENC_TMR, 0xFFFFFFFFu, 0);
    tmr_cnt_dir_set(ENC_TMR, TMR_COUNT_UP);
    tmr_encoder_mode_config(ENC_TMR, TMR_ENCODER_MODE_C, TMR_INPUT_RISING_EDGE, TMR_INPUT_RISING_EDGE);
    tmr_input_channel_filter_set(ENC_TMR, TMR_SELECT_CHANNEL_1, ENC_INPUT_FILTER);
    tmr_input_channel_filter_set(ENC_TMR, TMR_SELECT_CHANNEL_2, ENC_INPUT_FILTER);
    tmr_counter_value_set(ENC_TMR, 0);
    tmr_counter_enable(ENC_TMR, TRUE);

#if ENC_USE_EXINT_TIMESTAMP
    exint_init_type ex;
    crm_periph_clock_enable(CRM_SCFG_PERIPH_CLOCK, TRUE);
    scfg_exint_line_config(SCFG_PORT_SOURCE_GPIOA, SCFG_PINS_SOURCE0);
    scfg_exint_line_config(SCFG_PORT_SOURCE_GPIOA, SCFG_PINS_SOURCE1);
    exint_default_para_init(&ex);
    ex.line_enable = TRUE;
    ex.line_mode = EXINT_LINE_INTERRUPT;
    ex.line_select = EXINT_LINE_0 | EXINT_LINE_1;
    ex.line_polarity = EXINT_TRIGGER_BOTH_EDGE;
    exint_init(&ex);
    nvic_irq_enable(EXINT0_IRQn, 0, 0);
    nvic_irq_enable(EXINT1_IRQn, 0, 0);
#endif
    s_edge_cnt = 0;
    s_edge_cyc = DWT->CYCCNT;
}

static inline void enc_edge(void)
{
    s_edge_cnt = (int32_t)ENC_TMR->cval;
    s_edge_cyc = DWT->CYCCNT;
}

void EXINT0_IRQHandler(void)
{
    exint_flag_clear(EXINT_LINE_0);
    enc_edge();
}

void EXINT1_IRQHandler(void)
{
    exint_flag_clear(EXINT_LINE_1);
    enc_edge();
}

void hal_enc_snapshot(int32_t *count_now, int32_t *edge_count, uint32_t *edge_cycles)
{
    *count_now = (int32_t)ENC_TMR->cval;
#if ENC_USE_EXINT_TIMESTAMP
    *edge_count = s_edge_cnt;
    *edge_cycles = s_edge_cyc;
#else
    /* no edge timestamps: treat every read (1 kHz) as an "edge"      */
    *edge_count = *count_now;
    *edge_cycles = DWT->CYCCNT;
#endif
}

/* ------------------------------------------------------------------ */
static void ctrl_tick_init(void)
{
    crm_periph_clock_enable(CRM_TMR6_PERIPH_CLOCK, TRUE);
    tmr_base_init(TMR6, tmr_apb1_clk() / CTRL_FREQ_HZ - 1u, 0);
    tmr_cnt_dir_set(TMR6, TMR_COUNT_UP);
    tmr_interrupt_enable(TMR6, TMR_OVF_INT, TRUE);
    nvic_irq_enable(TMR6_DAC_GLOBAL_IRQn, 1, 0);
}

void hal_start_control_tick(void)
{
    tmr_counter_enable(TMR6, TRUE);
}

void TMR6_DAC_GLOBAL_IRQHandler(void)
{
    if (tmr_flag_get(TMR6, TMR_OVF_FLAG) != RESET) {
        tmr_flag_clear(TMR6, TMR_OVF_FLAG);
        app_ctrl_isr();
    }
}

/* ------------------------------------------------------------------ */
static void buzzer_init(void)
{
    tmr_output_config_type oc;
    crm_periph_clock_enable(CRM_TMR4_PERIPH_CLOCK, TRUE);
    s_buzz_period = tmr_apb1_clk() / BUZZER_FREQ_HZ;      /* 144 MHz / 2.7 kHz = 53333 < 65536 */
    tmr_base_init(BUZZ_TMR, s_buzz_period - 1u, 0);
    tmr_cnt_dir_set(BUZZ_TMR, TMR_COUNT_UP);
    tmr_output_default_para_init(&oc);
    oc.oc_mode = TMR_OUTPUT_CONTROL_PWM_MODE_A;
    oc.oc_output_state = TRUE;
    oc.oc_polarity = TMR_OUTPUT_ACTIVE_HIGH;
    tmr_output_channel_config(BUZZ_TMR, TMR_SELECT_CHANNEL_4, &oc);
    tmr_channel_value_set(BUZZ_TMR, TMR_SELECT_CHANNEL_4, 0);
    gpio_mux(BUZZ_PORT, BUZZ_PIN, GPIO_PULL_DOWN);
    gpio_pin_mux_config(BUZZ_PORT, BUZZ_SOURCE, BUZZ_MUX);
    tmr_counter_enable(BUZZ_TMR, TRUE);
}

void hal_buzzer(bool on)
{
    tmr_channel_value_set(BUZZ_TMR, TMR_SELECT_CHANNEL_4, on ? s_buzz_period / 2u : 0u);
}

void hal_led(led_id_t led, bool on)
{
    confirm_state s = on ? TRUE : FALSE;
    switch (led) {
    case LED_CALIB: gpio_bits_write(LED_CALIB_PORT, LED_CALIB_PIN, s); break;
    case LED_READY: gpio_bits_write(LED_READY_PORT, LED_READY_PIN, s); break;
    case LED_OC:    gpio_bits_write(LED_OC_PORT, LED_OC_PIN, s); break;
    default: break;
    }
}

/* ------------------------------------------------------------------ */
static void uart_init(uint32_t baud)
{
    rb_init(&s_uart_tx, s_uart_tx_mem, UART_TX_SIZE);
    rb_init(&s_uart_rx, s_uart_rx_mem, UART_RX_SIZE);

    crm_periph_clock_enable(CRM_USART2_PERIPH_CLOCK, TRUE);
    gpio_mux(UART_PORT, UART_TX_PIN, GPIO_PULL_NONE);
    gpio_mux(UART_PORT, UART_RX_PIN, GPIO_PULL_UP);
    gpio_pin_mux_config(UART_PORT, UART_TX_SOURCE, UART_MUX);
    gpio_pin_mux_config(UART_PORT, UART_RX_SOURCE, UART_MUX);

    usart_init(UART_PERIPH, baud, USART_DATA_8BITS, USART_STOP_1_BIT);
    usart_transmitter_enable(UART_PERIPH, TRUE);
    usart_receiver_enable(UART_PERIPH, TRUE);
    usart_interrupt_enable(UART_PERIPH, USART_RDBF_INT, TRUE);
    nvic_irq_enable(USART2_IRQn, 3, 0);
    usart_enable(UART_PERIPH, TRUE);
}

void USART2_IRQHandler(void)
{
    if (usart_flag_get(UART_PERIPH, USART_RDBF_FLAG) != RESET) {
        rb_put(&s_uart_rx, (uint8_t)usart_data_receive(UART_PERIPH));
    } else if (usart_flag_get(UART_PERIPH, USART_ROERR_FLAG) != RESET) {
        (void)usart_data_receive(UART_PERIPH);            /* clear the overrun flag */
    }
    if (UART_PERIPH->ctrl1_bit.tdbeien && usart_flag_get(UART_PERIPH, USART_TDBE_FLAG) != RESET) {
        uint8_t b;
        if (rb_get(&s_uart_tx, &b)) usart_data_transmit(UART_PERIPH, b);
        else usart_interrupt_enable(UART_PERIPH, USART_TDBE_INT, FALSE);
    }
}

int hal_uart_getc(void)
{
    uint8_t b;
    return rb_get(&s_uart_rx, &b) ? (int)b : -1;
}

size_t hal_uart_tx_free(void) { return rb_free(&s_uart_tx); }

size_t hal_uart_write(const uint8_t *data, size_t len)
{
    if (rb_free(&s_uart_tx) < len) return 0;              /* all or nothing       */
    for (size_t i = 0; i < len; i++) rb_put(&s_uart_tx, data[i]);
    usart_interrupt_enable(UART_PERIPH, USART_TDBE_INT, TRUE);
    return len;
}

/* ------------------------------------------------------------------ */
bool hal_can_set_baud(uint32_t baud)
{
    can_base_type cb;
    can_baudrate_type br;
    can_filter_init_type cf;

    s_can_ok = false;
    if (crm_flag_get(CRM_HEXT_STABLE_FLAG) != SET) return false;   /* CAN needs the crystal */

    crm_periph_clock_enable(CRM_CAN1_PERIPH_CLOCK, TRUE);
    can_reset(CAN_PERIPH);
    can_default_para_init(&cb);
    cb.mode_selection = CAN_MODE_COMMUNICATE;
    cb.ttc_enable = FALSE;
    cb.aebo_enable = TRUE;                 /* automatic bus-off recovery */
    cb.aed_enable = TRUE;
    cb.prsf_enable = FALSE;
    cb.mdrsel_selection = CAN_DISCARDING_FIRST_RECEIVED;
    cb.mmssr_selection = CAN_SENDING_BY_ID;
    can_base_init(CAN_PERIPH, &cb);

    /* 18 tq/bit: 1 + 14 + 3, sample point 83 %. baud = pclk1 / (div * 18) */
    uint32_t div = s_clk.apb1_freq / (baud * 18u);
    if (div == 0 || s_clk.apb1_freq != div * baud * 18u) return false;
    br.baudrate_div = (uint16_t)div;
    br.rsaw_size = CAN_RSAW_1TQ;
    br.bts1_size = CAN_BTS1_14TQ;
    br.bts2_size = CAN_BTS2_3TQ;
    if (can_baudrate_set(CAN_PERIPH, &br) != SUCCESS) return false;

    /* accept everything, filter in software */
    can_filter_default_para_init(&cf);
    cf.filter_activate_enable = TRUE;
    cf.filter_mode = CAN_FILTER_MODE_ID_MASK;
    cf.filter_fifo = CAN_FILTER_FIFO0;
    cf.filter_number = 0;
    cf.filter_bit = CAN_FILTER_32BIT;
    cf.filter_id_high = cf.filter_id_low = 0;
    cf.filter_mask_high = cf.filter_mask_low = 0;
    can_filter_init(CAN_PERIPH, &cf);

    nvic_irq_enable(CAN1_RX0_IRQn, 2, 0);
    can_interrupt_enable(CAN_PERIPH, CAN_RF0MIEN_INT, TRUE);
    s_can_ok = true;
    return true;
}

static void can_hw_init(uint32_t baud)
{
    gpio_mux(CAN_PORT, CAN_TX_PIN, GPIO_PULL_NONE);
    gpio_mux(CAN_PORT, CAN_RX_PIN, GPIO_PULL_UP);
    gpio_pin_mux_config(CAN_PORT, CAN_TX_SOURCE, CAN_MUX);
    gpio_pin_mux_config(CAN_PORT, CAN_RX_SOURCE, CAN_MUX);
    s_can_rx_head = s_can_rx_tail = 0;
    (void)hal_can_set_baud(baud);
}

void CAN1_RX0_IRQHandler(void)
{
    while (can_receive_message_pending_get(CAN_PERIPH, CAN_RX_FIFO0)) {
        can_rx_message_type m;
        can_message_receive(CAN_PERIPH, CAN_RX_FIFO0, &m);
        if (m.id_type != CAN_ID_STANDARD || m.frame_type != CAN_TFT_DATA) continue;
        if (s_can_rx_head - s_can_rx_tail >= CAN_RXQ) continue;       /* full -> drop */
        can_frame_t *f = &s_can_rxq[s_can_rx_head % CAN_RXQ];
        f->id = (uint16_t)m.standard_id;
        f->len = m.dlc > 8 ? 8 : m.dlc;
        memcpy(f->d, m.data, f->len);
        s_can_rx_head++;
    }
}

bool hal_can_recv(uint16_t *id, uint8_t *data, uint8_t *len)
{
    if (s_can_rx_head == s_can_rx_tail) return false;
    can_frame_t *f = &s_can_rxq[s_can_rx_tail % CAN_RXQ];
    *id = f->id;
    *len = f->len;
    memcpy(data, f->d, f->len);
    s_can_rx_tail++;
    return true;
}

bool hal_can_send(uint16_t id, const uint8_t *data, uint8_t len)
{
    if (!s_can_ok) return true;            /* no CAN: discard data so the queue does not block */
    can_tx_message_type m;
    m.standard_id = id;
    m.extended_id = 0;
    m.id_type = CAN_ID_STANDARD;
    m.frame_type = CAN_TFT_DATA;
    m.dlc = len > 8 ? 8 : len;
    memcpy(m.data, data, m.dlc);
    return can_message_transmit(CAN_PERIPH, &m) != CAN_TX_STATUS_NO_EMPTY;
}

/* ------------------------------------------------------------------ */
const void *hal_param_flash_ptr(void) { return (const void *)PARAM_FLASH_ADDR; }

bool hal_param_flash_write(const void *data, size_t len)
{
    if (len > PARAM_FLASH_SIZE) return false;
    const uint8_t *src = (const uint8_t *)data;
    bool ok = true;

    flash_unlock();
    if (flash_sector_erase(PARAM_FLASH_ADDR) != FLASH_OPERATE_DONE) ok = false;
    for (size_t i = 0; ok && i < len; i += 4) {
        uint32_t w = 0xFFFFFFFFu;
        memcpy(&w, src + i, (len - i) >= 4 ? 4 : (len - i));
        if (flash_word_program(PARAM_FLASH_ADDR + i, w) != FLASH_OPERATE_DONE) ok = false;
    }
    flash_lock();
    return ok && memcmp((const void *)PARAM_FLASH_ADDR, data, len) == 0;
}

/* ------------------------------------------------------------------ */
static void wdt_init(void)
{
    /* LICK ~40 kHz / 32 = 1250 Hz */
    wdt_register_write_enable(TRUE);
    wdt_divider_set(WDT_CLK_DIV_32);
    wdt_reload_value_set((uint16_t)(WDT_TIMEOUT_MS * 1250u / 1000u));
    wdt_counter_reload();
    wdt_enable();
}

void hal_wdt_kick(void) { wdt_counter_reload(); }
void hal_reboot(void)   { nvic_system_reset(); }

/* ------------------------------------------------------------------ */
uint32_t hal_millis(void)         { return s_ms; }
uint32_t hal_cycles(void)         { return DWT->CYCCNT; }
uint32_t hal_cycles_per_sec(void) { return s_clk.sclk_freq; }

uint32_t hal_irq_save(void)
{
    uint32_t s = __get_PRIMASK();
    __disable_irq();
    return s;
}

void hal_irq_restore(uint32_t state) { __set_PRIMASK(state); }

void SysTick_Handler(void) { s_ms++; }

/* Critical fault: turn the H-bridge off first, then wait for the WDT reset */
void HardFault_Handler(void)
{
    EN1_PORT->clr = EN1_PIN;
    EN2_PORT->clr = EN2_PIN;
    for (;;) {}
}

/* ------------------------------------------------------------------ */
void hal_init(uint32_t uart_baud, uint32_t can_baud)
{
    gpio_early();
    system_clock_config();
    crm_clocks_freq_get(&s_clk);
    nvic_priority_group_config(NVIC_PRIORITY_GROUP_4);

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    SysTick_Config(s_clk.ahb_freq / 1000u);
    NVIC_SetPriority(SysTick_IRQn, 4);

    pwm_init();
    hal_bridge_enable(false, false);
    adc_dma_init();
    encoder_hw_init();
    ctrl_tick_init();
    buzzer_init();
    uart_init(uart_baud);
    can_hw_init(can_baud);
    wdt_init();
}
