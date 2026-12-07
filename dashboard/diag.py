"""
BMS Dashboard Diagnostics — run this BEFORE app.py to verify the full chain:
  1. Is COM8 visible to pyserial?
  2. Can pyserial open it?
  3. Are bytes arriving?
  4. Does the parser recognise what arrives?

Usage (close STM32 Serial Monitor first):
    python diag.py
"""

import sys
import time
import serial
import serial.tools.list_ports
from telemetry_parser import parse_line

PORT     = 'COM8'
BAUD     = 115200
DURATION = 15        # seconds to listen
LINES    = 20        # max lines to show

print('=' * 60)
print('  Smart BMS Dashboard — Serial Diagnostics')
print('=' * 60)

# ── Step 1: enumerate all ports ──────────────────────────────────
print('\n[1] Available COM ports:')
all_ports = list(serial.tools.list_ports.comports())
if not all_ports:
    print('    ✗ No COM ports found at all!')
else:
    for p in sorted(all_ports, key=lambda x: x.device):
        marker = '  <-- will try this' if p.device.upper() == PORT.upper() else ''
        print(f'    {p.device:10s}  {p.description}{marker}')

target = next((p for p in all_ports if p.device.upper() == PORT.upper()), None)
if target is None:
    print(f'\n    ✗ {PORT} is NOT in the list.')
    print(f'      • Make sure the STM32 USB cable is plugged in.')
    print(f'      • Check Device Manager for the actual port number.')
    print(f'      • If the port is correct, close STM32 CubeIDE Serial Monitor')
    print(f'        (only one application can own a COM port at a time).')
    # Still try to open it in case pyserial list missed it
    print(f'\n      Trying to open {PORT} anyway…')
else:
    print(f'\n    ✓ {PORT} found: {target.description}')

# ── Step 2: open the port ────────────────────────────────────────
print(f'\n[2] Opening {PORT} at {BAUD} baud …')
try:
    ser = serial.Serial(
        port=PORT, baudrate=BAUD,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
        timeout=1.0,
    )
    print(f'    ✓ Port opened successfully.')
except serial.SerialException as e:
    print(f'    ✗ FAILED to open {PORT}: {e}')
    print()
    print('  Common causes:')
    print('  • STM32 CubeIDE Serial Monitor (or another terminal) has the port open.')
    print('    Close it, then run this script again.')
    print('  • Wrong port number. Check Device Manager → Ports (COM & LPT).')
    print('  • STM32 not powered / USB cable not connected.')
    sys.exit(1)

# ── Step 3: read raw bytes ────────────────────────────────────────
print(f'\n[3] Reading raw bytes for {DURATION} seconds …')
print('    (If nothing appears the firmware may not be running or is not')
print('     printing to USART2.)\n')

t0        = time.time()
buf       = b''
raw_count = 0
tel_count = 0
parse_ok  = 0
parse_fail= 0
type_hits = {}

try:
    while time.time() - t0 < DURATION:
        chunk = ser.read(256)
        if not chunk:
            continue
        raw_count += len(chunk)
        buf += chunk

        while b'\n' in buf:
            idx  = buf.index(b'\n')
            line = buf[:idx]
            buf  = buf[idx+1:]

            try:
                text = line.decode('utf-8', errors='replace').strip()
            except Exception:
                continue
            if not text:
                continue

            tel_count += 1
            parsed = None
            try:
                parsed = parse_line(text)
            except Exception as ex:
                parse_fail += 1
                if tel_count <= LINES:
                    print(f'    [PARSE ERR] {text!r}  →  {ex}')
                continue

            if parsed is None:
                parse_fail += 1
                if tel_count <= LINES:
                    print(f'    [NONE    ] {text!r}')
                continue

            parse_ok += 1
            t = parsed['type']
            type_hits[t] = type_hits.get(t, 0) + 1

            if tel_count <= LINES:
                data_preview = ''
                if t == 'telemetry':
                    d = parsed['data']
                    data_preview = (
                        f"V={d['voltage']}  I={d['current']}  T={d['temp']}  "
                        f"SoC={d['soc']}  OVP={d['ovp']}  FLT=0x{d['flt']:02X}"
                    )
                elif t in ('system', 'error'):
                    data_preview = parsed['data'].get('message', '')
                elif t == 'pulse':
                    data_preview = f"Rtot={parsed['data']['rtot']}"
                elif t == 'result':
                    data_preview = f"n={parsed['data']['n']}  R0={parsed['data']['r0']}"
                print(f'    [{t.upper():10s}] {data_preview or text[:60]}')

except KeyboardInterrupt:
    print('\n    Interrupted by user.')
finally:
    ser.close()

# ── Summary ───────────────────────────────────────────────────────
print('\n' + '=' * 60)
print(f'  Raw bytes received : {raw_count}')
print(f'  Lines processed    : {tel_count}')
print(f'  Parse OK           : {parse_ok}')
print(f'  Parse fail / None  : {parse_fail}')
print(f'  Types seen         : {type_hits}')
print('=' * 60)

if raw_count == 0:
    print('\n  ✗ NO DATA received from STM32.')
    print('    → Firmware not running, wrong baud rate, or wrong COM port.')
elif parse_ok == 0 and tel_count > 0:
    print('\n  ✗ Data arrived but NONE of it was recognised by the parser.')
    print('    → The firmware format may have changed. Check the raw lines above.')
elif 'telemetry' not in type_hits:
    print('\n  ⚠  Data received but no #V= telemetry lines seen.')
    print('    → Firmware may still be in boot / survey phase.')
    print('    → Or the pack is isolated (ST=4) and telemetry is suppressed.')
else:
    print(f'\n  ✓ {type_hits.get("telemetry", 0)} telemetry frames received and parsed OK.')
    print('  The dashboard should display data correctly.')
    print('  Start the server: python app.py')
