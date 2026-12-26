# DangyDrv V1 – Communication protocol

The driver accepts commands over **UART** (USART2, J2), **RTT** (over ST-Link, same behaviour as UART) or **CAN** (CAN1, TJA1051T). Two command styles share the same command handling:

* **Binary** – for the GUI, CRC-protected, includes the auto-PID commands.
* **Text** – typed by hand from a terminal. Auto-PID **cannot** be run from text commands.

## 1. Transport

| Channel | Direction | Content |
|---|---|---|
| UART | bidirectional | Byte `0xAA` (while the binary parser is idle) starts a binary frame; anything else is text terminated by `\n` |
| CAN `0x100 + node` | host → driver | binary frame byte stream |
| CAN `0x180 + node` | driver → host | binary reply byte stream |
| CAN `0x200 + node` | driver → host | telemetry (binary frame `0x7F`) when STREAM is enabled over CAN |
| CAN `0x280 + node` | host → driver | text |
| CAN `0x300 + node` | driver → host | text replies |
| CAN `0x700 + node` | driver → host | 500 ms heartbeat: `state, mode, faults_lo, faults_hi` |

* Defaults: UART 115200 8N1, CAN 500 kbit/s, node = 1 (change with `CFG UART_BAUD/CAN_BAUD/CAN_NODE`, `SAVE`, `REBOOT`).
* On CAN, long data is split into consecutive 8-byte frames with the same ID. The receiver concatenates the bytes and parses them like UART.

## 2. Binary frame

```
AA 55 | LEN | CMD | SEQ | PAYLOAD[LEN] | CRC_LO CRC_HI
```

* `LEN` ≤ 240. `CRC16-CCITT-FALSE` (poly 0x1021, init 0xFFFF) is computed over `LEN, CMD, SEQ, PAYLOAD`.
* Multi-byte integers are little-endian, `f32` is IEEE-754.
* Reply: `CMD | 0x80`, same `SEQ`, `PAYLOAD[0]` = error code, the rest is data.
* Error codes: `0 OK, 1 UNKNOWN_CMD, 2 BAD_ARG, 3 BAD_STATE, 4 NO_GAINS, 5 CALIB_GUI_ONLY, 6 FLASH, 7 FAULT_ACTIVE, 8 BUSY, 9 RANGE`.

### Commands

| CMD | Name | Request payload | Reply data (after the error code) |
|---|---|---|---|
| 0x01 | PING | – | `u8 major, u8 minor, u8 patch, u8 hw` |
| 0x02 | GET_STATUS | – | `telemetry_t` (33 bytes) |
| 0x03 | ENABLE | – | – |
| 0x04 | DISABLE | – | – |
| 0x05 | BRAKE | – | – |
| 0x06 | CLEAR | – | – |
| 0x07 | SET_MODE | `u8 mode` | – |
| 0x08 | SET_TARGET | `f32 target` | – |
| 0x09 | SET_MODE_TARGET | `u8 mode, f32 target` | – |
| 0x0A | STREAM | `u16 Hz` (0 = off, ≤ 500) | – |
| 0x0B | HEARTBEAT | – | – (only resets the timeout) |
| 0x0C | ZERO | – | – (sets the current angle to 0) |
| 0x10 | PARAM_GET | `u8 id` | `u8 id, f32 value` |
| 0x11 | PARAM_SET | `u8 id, f32 value` | `u8 id, f32 value` (RANGE if out of range) |
| 0x12 | PARAM_COUNT | – | `u8 n` |
| 0x13 | PARAM_INFO | `u8 id` | `u8 id, f32 val, f32 min, f32 max, char name[]` |
| 0x14 | SAVE | – | – (only while the H-bridge is not running) |
| 0x15 | DEFAULTS | – | – (only while the H-bridge is not running) |
| 0x16 | REBOOT | – | – (only while the H-bridge is not running) |
| 0x20 | CAL_BEGIN | – | – (IDLE → CALIB) |
| 0x21 | CAL_END | `u8 result`: 0 abort, 1 success (saves to flash, TUNED=1), 2 failure (→ FAULT CALIB_FAIL) | – |
| 0x22 | CAL_STEP | `f32 duty(-1..1), u16 dur_ms, u8 sample_ms, u8 flags` | – |
| 0x23 | CAL_MOVE | `f32 deg, u16 dur_ms, u8 sample_ms, u8 flags` | – |
| 0x24 | CAL_STATUS | – | `u8 busy, u16 n, u8 sample_ms, f32 pos_deg, i32 pos_counts` |
| 0x25 | CAL_READ | `u16 start, u8 count (≤20)` | `u16 start, u8 count, cal_sample_t[count]` |
| 0x7F | TELEMETRY | (sent by the driver, SEQ = 0) | `telemetry_t` (no error code byte) |

`flags` bit0 = 1: append to the existing log (do not clear it).

**Modes (`mode`)** and `target` units: `0 OPEN` (% duty, −100..100), `1 CUR` (A), `2 VEL` (output shaft rpm), `3 POS` (output shaft degrees).

### telemetry_t (33 bytes, packed)

| Field | Type | Notes |
|---|---|---|
| ms | u32 | time since start-up |
| state | u8 | 0 BOOT, 1 IDLE, 2 RUN, 3 BRAKE, 4 CALIB, 5 FAULT |
| mode | u8 | as above |
| faults | u16 | see section 4 |
| pos_deg | f32 | output shaft angle |
| vel_rpm | f32 | filtered |
| current_a | f32 | signed |
| duty | f32 | −1..1, as applied |
| target | f32 | in the units of the mode |
| pos_ref_deg | f32 | setpoint after the profile |
| flags | u8 | bit0 in_position, bit1 tuned, bit2 calib_busy, bit3 parameters loaded from flash |

### cal_sample_t (10 bytes, packed)

`i32 pos (counts), i16 vel (counts/s), i16 cur (mA), i16 duty (×10000)`. Sample k corresponds to time `k × sample_ms` from the start of the command (one log can span several commands).

## 3. Text commands

Case-insensitive. One command per line. Replies are `OK …` or `ERR <CODE>`.

```
HELP | PING | STATUS
ENABLE | DISABLE | BRAKE | CLEAR | ZERO | SAVE | DEFAULTS | REBOOT
MODE OPEN|CUR|VEL|POS
SET DUTY <%> | SET CUR <A> | SET VEL <rpm> | SET POS <deg>     (change mode + set value)
SET <value>                                                  (current mode)
GET STATUS | GET GAINS | GET CONFIG | GET <PARAM>
GAIN CUR|VEL|POS KP|KI|KD <value>
CFG <PARAM> [value]
STREAM <Hz>      -> T,ms,state,mode,pos_deg,rpm,A,duty,target,pos_ref,faults(hex),flags
CALIB            -> ERR CALIB_GUI_ONLY
```

Example:

```
> CFG CPR 5764
OK
> SET POS 90
OK
> ENABLE
OK
> STATUS
OK STATE=RUN MODE=POS POS=90.000 RPM=0.00 I=0.012 DUTY=0.0000 TARGET=90.000 FAULTS=0000 INPOS=1 TUNED=1
```

## 4. Device faults

| Bit | Name | Meaning | OC LED blinks |
|---|---|---|---|
| 0 | OC_PEAK | instantaneous current > OC_PEAK (5 consecutive samples at 10 kHz) | 1 |
| 1 | I2T | accumulated I²t exceeds I2T_MAX | 2 |
| 2 | STALL | duty ≥ STALL_DUTY with almost no rotation for STALL_MS | 3 |
| 3 | ENC_DIR | encoder turns against the command for > 500 ms (change ENC_INV or MOT_INV) | 4 |
| 4 | TIMEOUT | no command within CMD_TIMEOUT ms while in RUN | 5 |
| 5 | ADC_OFFSET | op-amp offset > 0.3 V at start-up | 6 |
| 6 | CALIB_FAIL | GUI reported auto-PID failure (CAL_END 2) | 7 |

## 5. Auto-PID sequence (orchestrated by the GUI)

1. `CAL_BEGIN`. During CALIB the GUI must send a command at least every 1 s (for example `CAL_STATUS`), otherwise the driver aborts and returns to IDLE.
2. Identification: `CAL_STEP(duty, dur, sample_ms)`, wait for `busy = 0`, read the whole log with `CAL_READ`. Several steps can be chained with the append flag.
3. The GUI fits the model θ/u = K/(s(τs+1)), computes the velocity PI / position PID, and writes them with `PARAM_SET` (VEL_KP, VEL_KI, POS_KP, POS_KI, POS_KD, FRICTION, MODEL_K, MODEL_TAU).
4. Verification: `ZERO`, then `CAL_MOVE` to 45 / 90 / 135 / 180° in turn. Read `pos_counts` after each step. Pass when |error| ≤ `POS_TOL` (default 1 count = 0.0625°, option A).
5. If it fails, reduce the bandwidth, recompute, and repeat up to N times.
6. `CAL_END(1)` → saves to flash, TUNED = 1, Calib LED on, 2 beeps. Or `CAL_END(2)` → FAULT CALIB_FAIL.
