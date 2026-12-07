# RTOS-Based Smart Battery Management System

A 3-cell battery management system (BMS) built on the **STM32 NUCLEO-F401RE** (ARM Cortex-M4) with **FreeRTOS**, plus a real-time **web dashboard** that shows live telemetry from the board.

Course project for *23ELC302 – Embedded Systems Design using ARM*, Amrita Vishwa Vidyapeetham, Coimbatore (November 2026).

## Features

- **Automatic cell switching:** three 18650 Li-ion cells power one load, one at a time. MOSFET switches with a short dead time move the load to the next cell on undervoltage, low SoC or an injected fault.
- **Sensing:** INA219 (I2C) measures cell voltage and load current. An NTC thermistor on the ADC measures temperature.
- **State of Charge (SoC):** a two-state Extended Kalman Filter (EKF) with an OCV–SoC model.
- **State of Health (SoH):** from capacity throughput and from internal resistance, measured with a pulse test.
- **Protection:** overcurrent, over-temperature and sensor faults isolate the pack. A task-level software watchdog feeds the hardware watchdog (IWDG).
- **Cell balancing:** passive bleed on cells 1 and 2.
- **Communication:** telemetry over CAN bus (MCP2515 on SPI, 500 kbps) and UART (115200 baud). Also answers a simple CAN diagnostic request.

## Repository structure

```
firmware/
  main.c          STM32 firmware: drivers, EKF, fault logic, FreeRTOS tasks
dashboard/
  app.py          Flask + Socket.IO server
  serial_handler.py, telemetry_parser.py
  templates/, static/   Dashboard UI (HTML, CSS, JS, Chart.js)
  README.md       Dashboard setup and telemetry format
```

## FreeRTOS tasks

| Task | Period | Job |
|------|--------|-----|
| Telemetry | 50 ms | Read sensors, run EKF, estimate SoH, pulse test, UART log |
| Arbitration | 10 ms | Check faults, switch cells, watchdog supervision |
| CAN Broadcast | 10 ms | Send telemetry frames, answer diagnostic requests |

A mutex protects the shared BMS state.

## Hardware

| Part | Use |
|------|-----|
| STM32 NUCLEO-F401RE | Main controller |
| INA219 | Voltage and current sensor (I2C) |
| MCP2515 | CAN controller (SPI) |
| N-channel MOSFETs | Cell switches, master switch, pulse load, bleed |
| NTC thermistor | Temperature |
| 3 × 18650 Li-ion cells | Power source |

## Getting started

**Firmware:** create an STM32CubeIDE project for the NUCLEO-F401RE with FreeRTOS (CMSIS-OS v1), replace `Core/Src/main.c` with `firmware/main.c`, then build and flash.

**Dashboard:**

```bash
cd dashboard
pip install -r requirements.txt
python app.py
```

Open http://127.0.0.1:5000, pick the board's COM port and click Connect. See `dashboard/README.md` for details.

## Team

Hasna Fathima, Chanjanaa, Tarunika R, Shridarshan V S
