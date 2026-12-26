# DangyDriver – GUI for the DangyDrv V1 driver

## Install and run

```bash
pip install -r requirements.txt
python main.py
```

Select the COM port at the top right (UART, 115200 by default) → **Connect**.
Without a USB-UART adapter: run `make rtt` in `firmware/` (OpenOCD + ST-Link), then select **localhost:9090 (RTT ST-Link)**.
CAN: **Settings → CAN connection** (python-can: slcan, pcan, socketcan…). CAN has not been tested with a real adapter, and the V1 firmware keeps CAN disabled until the HEXT crystal is enabled (see the main README).

## Pages

| Page | Content |
|---|---|
| **Home** | State (Running/Idle/Braking/Fault…), uptime, angle gauge (0–360° + turn count), velocity, current, 3 plots over 1 s/10 s/60 s, controls |
| **Telemetry** | Large plots (angle + setpoint, velocity, current, duty), stream rate, CSV recording |
| **Auto-PID** | Identify the transfer function → compute PI/PID → verify 45/90/135/180° (±POS_TOL counts, held for 200 ms) → save to flash |
| **Settings** | Parameter table (edit in place, write, save to flash, defaults, reboot), CAN connection, text command console |
| **About** | Version information |

**Control buttons:**
- **Start** = set mode and target, then ENABLE.
- **Pause** = BRAKE (both low sides on).
- **Stop** = DISABLE (coast).
- **Go To / Set** = change the target while running.
- **Zero** = set the current angle to 0.

When the driver is in FAULT, a red banner shows the fault name with a **Clear fault** button.

## Trying the GUI without a board

```bash
cd ../sim && make dangydrv_server
./dangydrv_server -l /tmp/dangydrv_tty -t 9090   # virtual COM port + emulated OpenOCD RTT at localhost:9090
python ../gui/main.py                            # select port /tmp/dangydrv_tty
```

(The simulator uses a pty, so it only runs on Linux/macOS/WSL.)

## Layout

```
dangydriver/protocol.py   binary frames, CRC16, telemetry structure
dangydriver/transport.py  UART (pyserial) / RTT over TCP / CAN (python-can)
dangydriver/device.py     send commands / receive replies + telemetry (Qt-independent)
dangydriver/autotune.py   auto-PID algorithm (usable without the GUI)
dangydriver/widgets.py    shared widgets (cards, angle gauge, logo)
dangydriver/theme.py      colours and stylesheet
dangydriver/app.py        PySide6 + pyqtgraph interface
```
