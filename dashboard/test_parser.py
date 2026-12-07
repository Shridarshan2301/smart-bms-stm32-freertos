"""
Unit tests for telemetry_parser.py against new firmware format.

New firmware telemetry format:
  #V=3.303 I=0.268 T=19.1 SoC=68.7 SoH=n/a R0=0.0 SoHrel=100.0 BAT=1 ST=1 OVP=0 FLT=0
  (STK= field removed, BAL= replaced by OVP=)
"""

import sys
from telemetry_parser import parse_line

PASS = 0
FAIL = 0

def check(label, cond):
    global PASS, FAIL
    if cond:
        PASS += 1
    else:
        FAIL += 1
        print(f"  FAIL: {label}")

def section(title, line):
    print(f"[{'TELEMETRY':10}] {line[:80]}")
    r = parse_line(line)
    return r

# ── Test 1: standard telemetry line (new firmware, OVP field) ────────────────
r = section('TELEMETRY', '#V=3.303 I=0.268 T=19.1 SoC=68.7 SoH=n/a R0=0.0 SoHrel=100.0 BAT=1 ST=1 OVP=0 FLT=0')
check('type=telemetry',   r['type'] == 'telemetry')
check('voltage=3.303',    r['data']['voltage'] == 3.303)
check('current=0.268',    r['data']['current'] == 0.268)
check('soh=None (n/a)',   r['data']['soh'] is None)
check('r0=0.0 (valid)',   r['data']['r0'] == 0.0)
check('soh_rel=100.0',    r['data']['soh_rel'] == 100.0)
check('bat=1',            r['data']['bat'] == 1)
check('st=1',             r['data']['st'] == 1)
check('ovp=0',            r['data']['ovp'] == 0)
check('flt=0',            r['data']['flt'] == 0)
print(f"  voltage={r['data']['voltage']}  current={r['data']['current']}  SoH={r['data']['soh']}  R0={r['data']['r0']}  OVP={r['data']['ovp']}")

# ── Test 2: all n/a fields ───────────────────────────────────────────────────
r = section('TELEMETRY', '#V=3.307 I=0.266 T=18.9 SoC=30.2 SoH=n/a R0=n/a SoHrel=n/a BAT=1 ST=1 OVP=1 FLT=0x80')
check('type=telemetry',   r['type'] == 'telemetry')
check('r0=None (n/a)',    r['data']['r0'] is None)
check('soh_rel=None',     r['data']['soh_rel'] is None)
check('ovp=1 (cell1)',    r['data']['ovp'] == 1)
check('ovp_cell1=True',   r['data']['ovp_info']['cell1'] is True)
print(f"  OVP={r['data']['ovp']}  ovp_cell1={r['data']['ovp_info']['cell1']}")

# ── Test 3: negative current (INA219 noise, charging direction) ───────────────
r = section('TELEMETRY', '#V=0.020 I=-0.003 T=23.6 SoC=0.0 SoH=n/a R0=n/a SoHrel=n/a BAT=2 ST=2 OVP=0 FLT=4')
check('type=telemetry',   r['type'] == 'telemetry')
check('current=-0.003',   r['data']['current'] == -0.003)
check('flt=4 (UV)',       r['data']['flt'] == 4)
print(f"  I={r['data']['current']}  FLT=0x{r['data']['flt']:02X}")

# ── Test 4: negative temperature ─────────────────────────────────────────────
r = section('TELEMETRY', '#V=3.500 I=0.100 T=-2.5 SoC=50.0 SoH=n/a R0=n/a SoHrel=n/a BAT=1 ST=1 OVP=0 FLT=0')
check('type=telemetry',   r['type'] == 'telemetry')
check('temp=-2.5',        r['data']['temp'] == -2.5)
print(f"  T={r['data']['temp']}")

# ── Test 5: FAULT_OVERVOLT=0x80 ──────────────────────────────────────────────
r = section('TELEMETRY', '#V=3.350 I=0.050 T=25.0 SoC=90.0 SoH=n/a R0=n/a SoHrel=n/a BAT=1 ST=1 OVP=3 FLT=128')
check('type=telemetry',   r['type'] == 'telemetry')
check('flt=128 (OVP)',    r['data']['flt'] == 128)
check('ovp=3 (both)',     r['data']['ovp'] == 3)
check('ovp_cell2=True',   r['data']['ovp_info']['cell2'] is True)
active_faults = [f['name'] for f in r['data']['faults'] if f['active']]
check('Overvoltage in faults', 'Overvoltage' in active_faults)
print(f"  FLT=0x{r['data']['flt']:02X}  active_faults={active_faults}")

# ── Test 6: OVP= with numeric FLT using hex notation ─────────────────────────
r = section('TELEMETRY', '#V=3.303 I=0.268 T=19.1 SoC=68.7 SoH=n/a R0=0.0 SoHrel=100.0 BAT=1 ST=1 OVP=0 FLT=0')
check('no active faults', not any(f['active'] for f in r['data']['faults']))
print(f"  no faults: OK")

# ── Test 7: pulse measurement ─────────────────────────────────────────────────
line = '#PULSE Vpre=3.305 Ipre=0.266 Vp=2.938 Ip=0.469 dV=0.368 dI=0.203 Rtot_mOhm=1812'
print(f"[{'PULSE':10}] {line[:80]}")
r = parse_line(line)
check('type=pulse',       r['type'] == 'pulse')
check('vpre=3.305',       r['data']['vpre'] == 3.305)
check('rtot=1812',        r['data']['rtot'] == 1812.0)
print(f"  Vpre={r['data']['vpre']}  Rtot={r['data']['rtot']}")

# ── Test 8: pulse result ──────────────────────────────────────────────────────
line = '#RESULT n=3 Rtot=3700 R0=50'
print(f"[{'RESULT':10}] {line[:80]}")
r = parse_line(line)
check('type=result',      r['type'] == 'result')
check('n=3',              r['data']['n'] == 3)
check('rtot=3700',        r['data']['rtot'] == 3700.0)
check('r0=50',            r['data']['r0'] == 50.0)
print(f"  n={r['data']['n']}  Rtot={r['data']['rtot']}  R0={r['data']['r0']}")

# ── Test 9: system messages ───────────────────────────────────────────────────
for msg in ['BMS: init done', 'BMS: INA219 FOUND', 'BMS: survey cell 1', 'BMS: watchdog started']:
    print(f"[{'SYSTEM':10}] {msg}")
    r = parse_line(msg)
    check(f'type=system ({msg})', r['type'] == 'system')

# ── Test 10: #-prefixed error/unknown ────────────────────────────────────────
line = '#I2C FAIL - check INA219 wiring'
print(f"[{'ERROR':10}] {line}")
r = parse_line(line)
check('type=error', r['type'] == 'error')

# ── Test 11: #ISOLATED line must NOT parse as telemetry ──────────────────────
line = '#ISOLATED - V/I/SoC not valid (cells may still leak via MOSFET body diodes)'
print(f"[{'ERROR':10}] {line[:80]}")
r = parse_line(line)
check('not telemetry', r['type'] != 'telemetry')

# ── Test 12: backward compat — old firmware with BAL= and STK= ───────────────
# (Should still parse if OVP not present but BAL is; STK is ignored gracefully)
r = parse_line('#V=3.303 I=0.268 T=19.1 SoC=68.7 SoH=n/a R0=0.0 SoHrel=100.0 BAT=1 ST=1 BAL=1 FLT=0 STK=0/0/0')
# Old format still has BAL + STK — should parse OK (BAL is accepted as OVP fallback)
check('old BAL field parsed', r is not None and r['type'] == 'telemetry')
if r and r['type'] == 'telemetry':
    check('BAL fallback=OVP', r['data']['ovp'] == 1)
    print(f"  old-fw BAL->ovp={r['data']['ovp']}  OK")

# ── Summary ──────────────────────────────────────────────────────────────────
total = PASS + FAIL
print(f"\nAll {PASS}/{total} tests passed." if FAIL == 0 else f"\n{FAIL}/{total} TESTS FAILED.")
sys.exit(0 if FAIL == 0 else 1)
