# DangyDrv V1 – DC motor driver

Hardware, firmware and GUI for the **DangyDrv V1** board: AT32F423CBT7 MCU, H-bridge with 2× IR2104 + 4× BSC040N10NS5, shunt current sensing with an MCP6002, encoder input, UART + CAN (TJA1051T).
Target motor: **JGB37-555 24 V, 1:131 gearbox, 11 PPR Hall encoder** → 5764 counts per output-shaft revolution (0.0625°/count).

See [`docs/PROTOCOL.md`](docs/PROTOCOL.md) for the full protocol. GUI: [`gui/README.md`](gui/README.md) (**DangyDriver**, Python).

![DangyDriver home page, connected to the simulator](docs/screenshots/home.png)

## Layout

```
hardware/              KiCad 9 schematic and PCB
firmware/
  inc/board_config.h   pins, timers, hardware constants ([PLACEHOLDER] marks unconfirmed values)
  inc/params.h         parameter table stored in flash (shunt, CPR, PID, protection thresholds…)
  inc/hal.h            hardware abstraction layer
  src/board/hal_at32.c real HAL using the Artery BSP
  src/core/            motor (H-bridge + current), encoder (M/T), control, protect, fsm, calib, params
  src/comm/            comm (UART/CAN/RTT routing), proto_bin (GUI), proto_text (commands), rtt, crc
  src/main.c           10 kHz interrupt + main loop
  bsp_cfg/             at32f423_conf.h, at32f423_clock.c (144 MHz from the internal HICK oscillator)
  ld/                  linker script, last 1 KB of flash reserved for parameters
  release/             prebuilt dangydrv.bin / dangydrv.hex
sim/                   runs the firmware on a PC with a motor model: dangydrv_sim (tests), dangydrv_server (virtual COM port for the GUI)
gui/                   DangyDriver GUI (PySide6 + pyqtgraph) + auto-PID algorithm
docs/PROTOCOL.md
```

## Build

Requires `arm-none-eabi-gcc` and the [AT32F423 Firmware Library](https://github.com/ArteryTek/AT32F423_Firmware_Library).

```bash
cd firmware
make BSP=/path/to/AT32F423_Firmware_Library
# -> build/dangydrv.elf / .hex / .bin   (~55 KB flash, ~30 KB RAM)
```

Flash with AT-Link + Artery ICP Programmer, or with `make flash` (OpenOCD + ST-Link, see `openocd.cfg`).

Test the logic on a PC (no board needed):

```bash
cd sim && make && ./dangydrv_sim      # 36 checks, including auto-PID on the motor model
```

## Architecture summary

* **Sign-magnitude H-bridge.** Forward: leg A switches PWM while leg B holds its low side on → current flows through R21 (net *Current 1*, PB14). Reverse is the opposite (R20, *Current 2*, PB15). `I = I1 − I2`. Duty = 0 with the bridge enabled is braking. EN = 0 is coasting.
* **Timing:** 20 kHz PWM (TMR13 CH1C / TMR14 CH1). TMR6 interrupt at 10 kHz: current sensing, fast protection, current loop / current limiter. Every 1 ms: encoder, velocity / position loop, CALIB logging, I²t / stall. Main loop: communication, FSM, LEDs, buzzer, telemetry, watchdog.
* **M/T velocity:** TMR2 counts x4, EXINT interrupts timestamp each edge (DWT CYCCNT) → smooth velocity even at low speed.
* **States:** BOOT (current offset measurement) → IDLE ↔ RUN / BRAKE, CALIB (GUI only), FAULT (latched, waits for CLEAR).
* **LEDs:**
  * Ready: IDLE blinks at 1 Hz, RUN is solid, BRAKE blinks at 5 Hz.
  * Calib: blinks during CALIB, solid once PID gains exist (TUNED = 1, kept across reboots).
  * OC: blinks the fault code.
* **Buzzer:** 1 beep at start-up, 2 beeps when auto-PID succeeds, 1 long beep on abort or failure, 3 beeps on a fault.

## PLACEHOLDER values (to be measured / confirmed)

| Value | Where | Default |
|---|---|---|
| R20/R21 shunt resistance | `CFG SHUNT` | 0.010 Ω |
| Current amplifier gain (1 + R12/R11) | `CFG AMP_GAIN` | 16 |
| Current calibration factor | `CFG I_SCALE` | 1.0 |
| Current thresholds: limiter / instantaneous / continuous / I²t | `I_LIMIT / OC_PEAK / I_CONT / I2T_MAX` | 3 A / 8 A / 2 A / 20 A²s |
| Current loop PI | `CUR_KP / CUR_KI` | 0.05 / 50 |
| Maximum duty (bootstrap) | `DUTY_MAX` | 0.95 |
| CAN bit rate | `CAN_BAUD` | 500 kbit/s |
| Crystal Y1 | `bsp_cfg/at32f423_conf.h` `HEXT_VALUE` | 8 MHz |
| PWM frequency | `board_config.h` `PWM_FREQ_HZ` | 20 kHz |
| Buzzer frequency | `board_config.h` `BUZZER_FREQ_HZ` | 2.7 kHz |
| Encoder filter | `board_config.h` `ENC_INPUT_FILTER` | 4 |
| ADC offset threshold | `board_config.h` `ADC_OFFSET_MAX_V` | 0.3 V |

The motor model parameters in `sim/hal_sim.c` are estimates for logic testing, not real measurements.

## Hardware notes

1. **Shunt and gain are the builder's choice.** Set `CFG SHUNT` (R20/R21, in Ω) and `CFG AMP_GAIN` (1 + R12/R11, with the same ratio for R19/R18) to the parts you fit, then `SAVE`. The highest measurable current is about 3.3 V / (AMP_GAIN × SHUNT), roughly 20 A with the firmware defaults (16 and 0.010 Ω). Keep `OC_PEAK` below that maximum, otherwise the overcurrent trip never fires.
2. **CAN needs the crystal.** The firmware runs from the internal HICK oscillator and does not start HEXT, so CAN stays disabled until HEXT is enabled in `bsp_cfg/at32f423_clock.c`.
3. **PA11/PA12 are TC pins (3.3 V tolerant only)** while the TJA1051T runs from 5 V. Use a TJA1051T/3 (VIO = 3V3) or a divider on RXD.
4. **Fuses F1–F4** connect the supply side of V_IN to the protected H-bridge side. Both sides intentionally share the net name V_IN, but their copper is split and the fuses are the only link. Keep that gap when editing zones: DRC does not flag a bridge between the two sides.
5. **Reverse polarity:** Q7 protects only the logic supply (VCC). The H-bridge is fed through F1–F4, so a reversed supply conducts through the MOSFET body diodes and relies on the fuses to interrupt the current.
6. **PA15 (EN1)** defaults to JTDI with a pull-up. The firmware pulls it low at the start of `hal_init`. External pull-downs on EN1/EN2 are recommended.
7. **The encoder is on the motor shaft**, so gearbox backlash is not visible. The ±1 count accuracy refers to the encoder, not the true output-shaft position.

### Running from 12 V

V1 is designed for a 24 V supply. Use at least about 15 V: the L7812 is only specified to regulate from 14.5 V up. An unmodified board on 12 V may run, but **not reliably**:

* The L7812 needs about 2 V of headroom (typical, at 1 A), so the +12V rail drops to roughly 10 V. That is the minimum recommended VCC of the IR2104.
* If the supply sags further when the motor starts, the IR2104 undervoltage lockout (8.2 V typical, up to 9 V) turns the gate drive off and the motor jerks or stops.
* The 5 V and 3.3 V rails still have enough headroom. A 24 V motor reaches only about half its rated speed at 12 V.

**12 V-only modification:** remove the L7812 (U8) and bridge its IN and OUT pads, so that the +12V rail is fed directly from the supply. Label the board "12 V only" and **never connect it to 24 V**: the rail also feeds the AMS1117-5.0, whose absolute maximum input is 15 V, and the IR2104 is only recommended up to 20 V. The supply must stay below 15 V at all times, including when a braking motor feeds energy back into it.

These figures come from the component datasheets. Neither configuration has been measured on a V1 board at 12 V.

## Communication without USB-UART: RTT over ST-Link

The firmware also has an **RTT** channel: same protocol as UART, but over SWD using the ST-Link itself.

```bash
cd firmware
make rtt                    # OpenOCD resets the MCU and opens RTT at localhost:9090 (keep this terminal open)
nc localhost 9090           # another terminal: type PING, STATUS, SET DUTY 20, ENABLE…
```

* GUI: select port `localhost:9090 (RTT ST-Link)` and press Connect.
* When debugging in Code-OSS (F5), RTT opens automatically in the "DangyDrv RTT" terminal tab and accepts commands directly.
* `make rtt` and the debugger both occupy the ST-Link, so run only one at a time.

## First bring-up (suggested)

1. Power the board **without a motor**, from a current-limited supply. Send `PING`, `STATUS` over UART at 115200 or over RTT (`make rtt` + `nc localhost 9090`). The state must be IDLE and the Ready LED must blink.
2. `SET DUTY 20`, `ENABLE`. Check with a scope: PA5 ≈ 20% duty, PA4 = 0, EN1 = EN2 = 1. Then `SET DUTY -20` to check PA4. Keep `PWM1_OCC_INVERT` at 0: setting it to 1 drives PA5 high at zero duty.
3. Connect the motor and run `SET DUTY 30`:
   * If `STATUS` reports a negative RPM: `CFG ENC_INV 1`.
   * Compare the current `I` with a meter to adjust `SHUNT` / `I_SCALE`.
4. Set `OC_PEAK`, `I_LIMIT`, `I_CONT` from the measured stall current of the motor, then `SAVE`.
5. Run auto-PID from the GUI.
