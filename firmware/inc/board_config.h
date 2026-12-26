/**
 * @file    board_config.h
 * @brief   DangyDrv V1 - hardware configuration (pins, timers, fixed constants).
 *
 * Every value marked  [PLACEHOLDER]  is not final and must be measured/checked on real hardware.
 * Coefficients that can be tuned at run time (shunt, CPR, current limits...) live in params.c,
 * NOT here.
 *
 * Pin mapping comes from the DangyDrv.kicad_pcb netlist, MUX numbers from AN0162 (AT32F423 GPIO AN).
 */
#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

/* ------------------------------------------------------------------ */
/* Firmware                                                            */
/* ------------------------------------------------------------------ */
#define FW_VERSION_MAJOR        0
#define FW_VERSION_MINOR        1
#define FW_VERSION_PATCH        4
#define HW_REVISION             1

/* ------------------------------------------------------------------ */
/* Clock                                                               */
/* ------------------------------------------------------------------ */
/* The value of crystal Y1 is not given in the schematic.       [PLACEHOLDER]
 * HEXT_VALUE is defined in bsp_cfg/at32f423_conf.h (default 8 MHz).
 * PLL: ns=72, ms=1, FR_2 -> 144 MHz. bsp_cfg/at32f423_clock.c currently feeds it from HICK, not HEXT.
 * For any other source frequency, recompute the PLL (AT32 New Clock Configuration tool). */
#define SYSCLK_TARGET_HZ        144000000UL

/* ------------------------------------------------------------------ */
/* Control rates                                                       */
/* ------------------------------------------------------------------ */
#define PWM_FREQ_HZ             20000U      /* H-bridge PWM frequency           [PLACEHOLDER] */
#define CTRL_FREQ_HZ            10000U      /* fast control interrupt (TMR6)    */
#define OUTER_DIV               10U         /* 10 kHz / 10 = 1 kHz outer loop   */
#define OUTER_FREQ_HZ           (CTRL_FREQ_HZ / OUTER_DIV)
#define CTRL_DT                 (1.0f / (float)CTRL_FREQ_HZ)
#define OUTER_DT                (1.0f / (float)OUTER_FREQ_HZ)

/* ------------------------------------------------------------------ */
/* H-bridge: 2 x IR2104 (IN = PWM, /SD = EN), sign-magnitude           */
/* ------------------------------------------------------------------ */
/* Leg A (U1, Q1/Q4, shunt R20 = R_shunt_1)   */
#define EN1_PORT                GPIOA
#define EN1_PIN                 GPIO_PINS_15        /* PA15 (JTDI by default -> configure as GPIO early) */
#define PWM1_PORT               GPIOA
#define PWM1_PIN                GPIO_PINS_5         /* PA5 = TMR13_CH1C (MUX9)                       */
#define PWM1_PIN_SOURCE         GPIO_PINS_SOURCE5
#define PWM1_MUX                GPIO_MUX_9
#define PWM1_TMR                TMR13
/* PA5 also has TMR2_CH1, but TMR2 is used by the encoder -> use TMR13's complementary output CH1C.
 * With only CH1C enabled, output level = REF xor polarity (same as STM32). If a scope shows
 * inverted duty (d -> 1-d), set PWM1_OCC_INVERT = 1.                                    */
#define PWM1_OCC_INVERT         0   /* verified on the board: keep 0 (1 drives PA5 to 3V3 at zero duty) */

/* Leg B (U2, Q2/Q3, shunt R21 = R_shunt_2)   */
#define EN2_PORT                GPIOC
#define EN2_PIN                 GPIO_PINS_15        /* PC15: TC pin, ~3 mA output, logic use only  */
#define PWM2_PORT               GPIOA
#define PWM2_PIN                GPIO_PINS_4         /* PA4 = TMR14_CH1 (MUX9) */
#define PWM2_PIN_SOURCE         GPIO_PINS_SOURCE4
#define PWM2_MUX                GPIO_MUX_9
#define PWM2_TMR                TMR14

/* ------------------------------------------------------------------ */
/* Current sensing: non-inverting MCP6002, G = 1 + 15k/1k = 16, clamped to 3V3 by BAT54S */
/* ------------------------------------------------------------------ */
/* Note: net "Current 1" (PB14) actually measures shunt R21 of LEG B,
 *        net "Current 2" (PB15) measures shunt R20 of LEG A.
 * FORWARD (leg A switching, leg B held low): current flows through R21 -> Current 1.
 * REVERSE: current flows through R20 -> Current 2.
 * => I_motor (signed, forward positive) = I(Current1) - I(Current2).              */
#define ISENSE_FWD_PORT         GPIOB
#define ISENSE_FWD_PIN          GPIO_PINS_14        /* PB14 = ADC1_IN25 */
#define ISENSE_FWD_CH           ADC_CHANNEL_25
#define ISENSE_REV_PORT         GPIOB
#define ISENSE_REV_PIN          GPIO_PINS_15        /* PB15 = ADC1_IN26 */
#define ISENSE_REV_CH           ADC_CHANNEL_26
#define ADC_VREF_V              3.3f                /* VDDA = +3V3 (AP2112K)          */
#define ADC_FULL_SCALE          4095.0f
#define ADC_DMA_PAIRS           16U                 /* sample pairs in the circular DMA buffer */
#define ADC_OFFSET_MAX_V        0.30f               /* larger offset -> ADC_OFFSET fault [PLACEHOLDER] */

/* ------------------------------------------------------------------ */
/* Encoder (Hall 11 PPR on the motor shaft, JGB37-555 1:131)           */
/* ------------------------------------------------------------------ */
#define ENC_PORT                GPIOA
#define ENC_A_PIN               GPIO_PINS_0         /* PA0 = TMR2_CH1 (MUX1), FTa (5V tolerant) */
#define ENC_B_PIN               GPIO_PINS_1         /* PA1 = TMR2_CH2 (MUX1), FTa (5V tolerant) */
#define ENC_A_SOURCE            GPIO_PINS_SOURCE0
#define ENC_B_SOURCE            GPIO_PINS_SOURCE1
#define ENC_MUX                 GPIO_MUX_1
#define ENC_TMR                 TMR2                /* 32-bit, encoder mode C (x4) */
#define ENC_INPUT_FILTER        4U                  /* digital input filter       [PLACEHOLDER]  */
/* 1 = use EXINT on PA0/PA1 to timestamp edges (M/T velocity measurement).
 * 0 = only count pulses every 1 ms (M method velocity, coarser).                  */
#define ENC_USE_EXINT_TIMESTAMP 1

/* ------------------------------------------------------------------ */
/* UART (J2)                                                           */
/* ------------------------------------------------------------------ */
#define UART_PORT               GPIOA
#define UART_TX_PIN             GPIO_PINS_2         /* PA2 = USART2_TX (MUX7) */
#define UART_RX_PIN             GPIO_PINS_3         /* PA3 = USART2_RX (MUX7) */
#define UART_TX_SOURCE          GPIO_PINS_SOURCE2
#define UART_RX_SOURCE          GPIO_PINS_SOURCE3
#define UART_MUX                GPIO_MUX_7
#define UART_PERIPH             USART2

/* ------------------------------------------------------------------ */
/* CAN (TJA1051T)                                                      */
/* ------------------------------------------------------------------ */
/* Per the datasheet PA11 = CAN1_RX, PA12 = CAN1_TX (MUX9). The V1 KiCad files
 * match this; earlier prototypes had CAN_TX and CAN_RX swapped.
 * PA11/PA12 are TC pins (3.3V tolerant only) while the TJA1051T runs from 5V
 * -> use a TJA1051T/3 (VIO = 3V3) or add a divider on RXD.
 * The CAN driver also needs the HEXT crystal running, see hal_can_set_baud().      */
#define CAN_PORT                GPIOA
#define CAN_RX_PIN              GPIO_PINS_11
#define CAN_TX_PIN              GPIO_PINS_12
#define CAN_RX_SOURCE           GPIO_PINS_SOURCE11
#define CAN_TX_SOURCE           GPIO_PINS_SOURCE12
#define CAN_MUX                 GPIO_MUX_9
#define CAN_PERIPH              CAN1

/* 11-bit CAN ID = base + node_id */
#define CANID_BIN_RX_BASE       0x100U   /* host -> driver: binary frame byte stream  */
#define CANID_BIN_TX_BASE       0x180U   /* driver -> host: binary replies             */
#define CANID_TELEM_BASE        0x200U   /* driver -> host: telemetry (binary frames)  */
#define CANID_TXT_RX_BASE       0x280U   /* host -> driver: text commands              */
#define CANID_TXT_TX_BASE       0x300U   /* driver -> host: text replies               */
#define CANID_HEARTBEAT_BASE    0x700U   /* driver -> host: heartbeat                  */
#define CAN_HEARTBEAT_MS        500U

/* ------------------------------------------------------------------ */
/* LEDs (anode to MCU, active high) and buzzer                         */
/* ------------------------------------------------------------------ */
#define LED_CALIB_PORT          GPIOA
#define LED_CALIB_PIN           GPIO_PINS_6
#define LED_READY_PORT          GPIOA
#define LED_READY_PIN           GPIO_PINS_7
#define LED_OC_PORT             GPIOB
#define LED_OC_PIN              GPIO_PINS_0

#define BUZZ_PORT               GPIOB
#define BUZZ_PIN                GPIO_PINS_9         /* PB9 = TMR4_CH4 (MUX2) */
#define BUZZ_SOURCE             GPIO_PINS_SOURCE9
#define BUZZ_MUX                GPIO_MUX_2
#define BUZZ_TMR                TMR4
#define BUZZER_FREQ_HZ          2700U               /* buzzer resonant frequency [PLACEHOLDER] */

/* ------------------------------------------------------------------ */
/* Parameter flash: last sector (AT32F423xB: 128 KB, 1 KB sectors)     */
/* ------------------------------------------------------------------ */
#define PARAM_FLASH_ADDR        (0x08000000UL + 127UL * 1024UL)
#define PARAM_FLASH_SIZE        1024UL

/* ------------------------------------------------------------------ */
/* Watchdog                                                            */
/* ------------------------------------------------------------------ */
#define WDT_TIMEOUT_MS          500U

#endif /* BOARD_CONFIG_H */
