# Smart BMS Real-Time Dashboard
**STM32 NUCLEO-F401RE · FreeRTOS CMSIS-OS v1 · EKF SoC · Pulse-Based SoH**

A professional real-time web dashboard that reads actual UART telemetry from the STM32 BMS firmware (v15) and visualises it in the browser. No simulated data — all values come directly from the hardware.

---

## Project Structure

```
smart_bms_dashboard/
├── app.py                  ← Flask + Flask-SocketIO server (entry point)
├── serial_handler.py       ← Background UART reader thread, auto-reconnect
├── telemetry_parser.py     ← All message parsers with firmware field mappings
├── requirements.txt
├── README.md
├── templates/
│   └── index.html          ← Full dashboard UI
└── static/
    ├── css/style.css        ← Dark industrial theme
    └── js/
        ├── dashboard.js     ← WebSocket client + all UI logic
        └── charts.js        ← Chart.js real-time graph management
```

---

## Requirements

- Python 3.10 or later
- STM32 NUCLEO-F401RE connected via USB (ST-Link Virtual COM Port)
- Firmware compiled with `BMS_UART_LOG 1` (default)

---

## Installation

```powershell
cd smart_bms_dashboard
pip install -r requirements.txt
```

---

## Running

```powershell
python app.py
```

Then open **http://127.0.0.1:5000** in your browser.

---

## Connecting to the STM32

1. Connect the NUCLEO board via USB.
2. Wait for Windows to enumerate the ST-Link Virtual COM port (e.g. `COM3`).
3. In the dashboard, click **↻ Refresh** to populate the port dropdown.
4. Select the correct `COMx` port.
5. Click **🔗 Connect**.
6. Click **▶ Start** to begin monitoring.

The status indicator (top-right of the header) will turn green and start pulsing when connected.

---

## UART Configuration

| Parameter | Value |
|-----------|-------|
| Interface | USART2 via ST-Link USB |
| Baud rate | 115200 |
| Data bits | 8 |
| Parity    | None |
| Stop bits | 1 |

---

## Telemetry Format (from firmware)

### Main telemetry (every ~1 second)
```
#V=3.303 I=0.268 T=19.1 SoC=68.7 SoH=n/a R0=0.0 SoHrel=100.0 BAT=1 ST=1 BAL=1 FLT=0 STK=0/0/0
```

### Pulse test (3 pulses per test, every 30 seconds)
```
#PULSE Vpre=3.303 Ipre=0.268 Vp=2.935 Ip=0.472 dV=0.368 dI=0.204 Rtot_mOhm=1799
```

### Pulse result (median of 3 pulses)
```
#RESULT n=3 Rtot=1799 R0=0 SoH=n/a
```

---

## Field Mappings

### STK=A/B/C (RTOS Stack High-Water Marks)
| Position | Task | Stack Allocated |
|----------|------|-----------------|
| A (STK[0]) | Telemetry Task | 512 words (2048 B) |
| B (STK[1]) | Arbitration Task | 384 words (1536 B) |
| C (STK[2]) | CAN Task | 256 words (1024 B) |

> **Note:** All zeros when `INCLUDE_uxTaskGetStackHighWaterMark` is disabled in `FreeRTOSConfig.h`.

### BAL (Balancing Mask from `BMS_GetBalancingMask()`)
| Bit | Hardware | Cell |
|-----|----------|------|
| 0 (0x01) | BAL_BATT1 / PB5 | Cell 1 passive bleed |
| 1 (0x02) | BAL_BATT2 / PB4 | Cell 2 passive bleed |
| — | No hardware | Cell 3 — **not wired** |

### ST (BMS State)
| Value | State |
|-------|-------|
| 0 | Boot Safe |
| 1 | Battery 1 Active |
| 2 | Battery 2 Active |
| 3 | Battery 3 Active |
| 4 | Fault Isolated |

### FLT (Fault Bitmask)
| Bit | Fault |
|-----|-------|
| 0x01 | Overcurrent (> 1.20 A) |
| 0x02 | Overtemperature (> 45 °C) |
| 0x04 | Undervoltage (< 3.20 V) |
| 0x08 | Low SoC (< 20 %) |
| 0x10 | Injected Fault (button press) |
| 0x20 | Sensor Fault (INA219 or NTC fail) |
| 0x40 | All Batteries Depleted |

### R0 Values
- `R0=n/a` — No pulse test completed yet (firmware value: `-1.0f`)
- `R0=0.0` — Valid measurement: Rtot ≤ fixture resistance (1280 mΩ), clamped to 0
- `R0=x.y` — Cell internal resistance in mΩ (Rtot − 1280 mΩ fixture offset)

### SoH
- `SoH=n/a` — Invalid when: cell V < 3.30 V **or** R0 > 400 mΩ **or** no pulse yet
- `SoH=x.y` — Valid state-of-health percentage

---

## Data Integrity Rules

The dashboard strictly follows these rules:
- **Never** replaces `n/a` with zero
- **Never** invents individual cell voltages (not available simultaneously from the UART stream)
- **Never** fabricates task CPU load or timing (not reported by firmware)
- `R0=0.0` is displayed as `0.0 mΩ` (valid clamped measurement), not `N/A`
- Pulse `Rtot` is the **total path** resistance (cell + fixture). `R0` is cell-only.

---

## Troubleshooting

### "No COM ports found"
- Check Device Manager → Ports (COM & LPT) for the ST-Link Virtual COM Port
- Install ST-Link drivers from [st.com](https://www.st.com/en/development-tools/stsw-link009.html)
- Try a different USB cable (some cables are charge-only)

### "Failed to open COMx"
- Close any other serial terminals (STM32CubeIDE Monitor, PuTTY, etc.)
- Only one application can hold a COM port at a time

### Dashboard connects but shows no data
- Verify the firmware was compiled with `BMS_UART_LOG 1` (default)
- Check baud rate is 115200 in the firmware (`MX_USART2_UART_Init`)
- Look at the Serial Console section at the bottom of the dashboard for raw output

### All values show N/A
- `SoH`, `R0`, and `SoHrel` are legitimately `n/a` until the first pulse test (30 seconds after power-on)
- This is correct firmware behaviour, not a dashboard bug

### STK values all show 0
- Enable `INCLUDE_uxTaskGetStackHighWaterMark 1` in `FreeRTOSConfig.h`
- Recompile and reflash the firmware

---

## Architecture

```
STM32 UART  →  PySerial (serial_handler.py)  →  Flask-SocketIO  →  Browser (WebSocket)
                     ↓
             telemetry_parser.py
             (parse + decode all message types)
```

- **No polling**: the browser receives data the moment a new telemetry line arrives.
- **Thread-safe**: a single background thread reads serial; SocketIO handles broadcast.
- **Auto-reconnect**: if the USB cable is unplugged, the backend retries up to 5 times.
