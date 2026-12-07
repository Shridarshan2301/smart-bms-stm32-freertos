"""
Smart BMS Telemetry Parser
Parses UART output from STM32 NUCLEO-F401RE — built-in bare-metal RTOS firmware.

Telemetry format (new firmware, STK field removed):
    #V=3.303 I=0.268 T=19.1 SoC=68.7 SoH=n/a R0=n/a SoHrel=n/a BAT=1 ST=1 OVP=0 FLT=0

Field mappings confirmed from main.c firmware source:

OVP = s_ovp_mask (overvoltage protection, drives BAL1/BAL2 FETs):
    bit 0 (0x01) = Cell 1 OVP bleed active (PB5 / BAL1_PIN) — triggered when v_cell1 > 3.40 V
    bit 1 (0x02) = Cell 2 OVP bleed active (PB4 / BAL2_PIN) — triggered when v_cell2 > 3.40 V
    OVP clear threshold = 3.30 V.
    NOTE: In the new firmware the BAL pins are driven exclusively by OVP, not by a separate
          balancing algorithm. The field name in the UART stream is 'OVP', not 'BAL'.

ST = BMS_State_t enum value:
    0 = BMS_STATE_BOOT_SAFE
    1 = BMS_STATE_BATT1_ACTIVE
    2 = BMS_STATE_BATT2_ACTIVE
    3 = BMS_STATE_BATT3_ACTIVE
    4 = BMS_STATE_FAULT_ISOLATED

FLT = g_bms.fault_flags bitmask:
    0x01 = FAULT_OVERCURRENT
    0x02 = FAULT_OVERTEMP       (threshold: 27.0 °C in new firmware)
    0x04 = FAULT_UNDERVOLT      (threshold: 2.70 V)
    0x08 = FAULT_LOW_SOC
    0x10 = FAULT_INJECTED
    0x20 = FAULT_SENSOR
    0x40 = FAULT_ALL_DEPLETED
    0x80 = FAULT_OVERVOLT       (new in this firmware)

R0 in telemetry:
    r0_mOhm = -1.0f  -> printed as "n/a"
    r0_mOhm = 0.0f   -> printed as "0.0" (Rtot <= BMS_R0_FIXTURE_MOHM=3650, clamped)
    r0_mOhm > 0      -> valid cell internal resistance in mOhm

#RESULT R0 field:
    mOhm after fixture subtraction (BMS_R0_FIXTURE_MOHM=3650).
    R0=0 means Rtot was <= fixture resistance.
"""

import re
from datetime import datetime

# ─── Message patterns ────────────────────────────────────────────────────────
# Telemetry line: #V=3.303 I=0.268 T=19.1 SoC=68.7 SoH=n/a R0=0.0 SoHrel=100.0
#                 BAT=1 ST=1 BAL=1 FLT=0 STK=0/0/0
#
# IMPORTANT: The line is parsed with a key=value tokenizer (NOT a single regex).
# Reason: firmware fmt_fixed() can output negative numbers (e.g. I=-0.003 near zero).
# A rigid regex like [\d.]+ silently fails to match negative values, which caused
# every telemetry line to fall through to type:'error' when current/voltage was ≤ 0.

def _parse_tel_kvp(line):
    """
    Robust key=value parser for #V=... telemetry lines.
    Handles negative floats, any whitespace, and missing optional fields.
    New firmware uses OVP= instead of BAL= and no longer emits STK=.
    Returns a data dict on success, None on failure.
    """
    # Build a {key: raw_value_string} dict from the space-separated tokens
    kvp = {}
    for token in line[1:].split():   # skip the leading '#'
        if '=' in token:
            k, _, v = token.partition('=')
            kvp[k] = v

    # Minimum required keys (STK removed, OVP replaces BAL in new firmware)
    required = ('V', 'I', 'T', 'SoC', 'SoH', 'R0', 'BAT', 'ST', 'FLT')
    if not all(k in kvp for k in required):
        return None

    def _float(s):
        """Parse a float; return None if the value is 'n/a' or unparseable."""
        if s is None or s == 'n/a':
            return None
        try:
            return float(s)
        except ValueError:
            return None

    def _int(s):
        try:
            return int(s)
        except (ValueError, TypeError):
            return None

    flt = _int(kvp.get('FLT', '0')) or 0
    # OVP= is the new field (overvoltage protection mask); fall back to BAL= for old firmware
    ovp = _int(kvp.get('OVP', kvp.get('BAL', '0'))) or 0
    st  = _int(kvp.get('ST',  '0')) or 0
    bat = _int(kvp.get('BAT', '0')) or 0

    # r0=0.0 is a VALID clamped measurement — keep as 0.0, do NOT convert to None
    r0_raw = kvp.get('R0', 'n/a')
    r0_val = None if r0_raw == 'n/a' else _float(r0_raw)

    return {
        'voltage': _float(kvp.get('V')),
        'current': _float(kvp.get('I')),
        'temp':    _float(kvp.get('T')),
        'soc':     _float(kvp.get('SoC')),
        'soh':     _float(kvp.get('SoH')),          # None when n/a
        'r0':      r0_val,
        'soh_rel': _float(kvp.get('SoHrel')),       # None when n/a
        'bat':     bat,
        'st':      st,
        'st_name': BMS_STATES.get(st, 'Unknown (%d)' % st),
        'ovp':     ovp,
        'ovp_info': _decode_ovp(ovp),
        'flt':     flt,
        'faults':  _decode_faults(flt),
    }


# Pulse test line: #PULSE Vpre=3.303 Ipre=0.268 Vp=2.935 Ip=0.472
#                        dV=0.368 dI=0.204 Rtot_mOhm=1799
_PULSE = re.compile(
    r'#PULSE\s+Vpre=(?P<Vpre>[\d.]+)'
    r'\s+Ipre=(?P<Ipre>[\d.]+)'
    r'\s+Vp=(?P<Vp>[\d.]+)'
    r'\s+Ip=(?P<Ip>[\d.]+)'
    r'\s+dV=(?P<dV>[\d.]+)'
    r'\s+dI=(?P<dI>[\d.]+)'
    r'\s+Rtot_mOhm=(?P<Rtot>n/a|[\d.]+)'
)

# Result line: #RESULT n=3 Rtot=1799 R0=0 SoH=n/a  (SoH optional for older fw)
_RESULT = re.compile(
    r'#RESULT\s+n=(?P<n>\d+)'
    r'\s+Rtot=(?P<Rtot>[\d.]+)'
    r'\s+R0=(?P<R0>[\d.]+)'
    r'(?:\s+SoH=(?P<SoH>n/a|[\d.]+))?'
)

# ─── Firmware-defined constants ───────────────────────────────────────────────
FAULT_DEFS = {
    0x01: ('Overcurrent',            'critical'),
    0x02: ('Overtemperature',        'critical'),   # threshold: 27.0 °C
    0x04: ('Undervoltage',           'critical'),   # threshold: 2.70 V
    0x08: ('Low SoC',                'warning'),
    0x10: ('Injected Fault',         'warning'),
    0x20: ('Sensor Fault',           'critical'),
    0x40: ('All Batteries Depleted', 'critical'),
    0x80: ('Overvoltage',            'critical'),   # new: OVP_TRIP_V = 3.40 V
}

BMS_STATES = {
    0: 'Boot Safe',
    1: 'Battery 1 Active',
    2: 'Battery 2 Active',
    3: 'Battery 3 Active',
    4: 'Fault Isolated',
}

# Task configuration from xTaskCreate() calls in main.c (built-in bare-metal RTOS)
TASK_CONFIG = {
    'telemetry': {
        'label':       'Telemetry Task',
        'priority':    '2 (Normal)',
        'period_ms':   50,
        'stack_words': 512,
        'desc':        'INA219 V/I sampling · NTC temperature (ADC+DMA) · EKF SoC · SoH pulse tests (3-pulse median) · UART telemetry output every 1 s',
    },
    'arbitration': {
        'label':       'Arbitration Task',
        'priority':    '3 (High)',
        'period_ms':   10,
        'stack_words': 384,
        'desc':        'Safety watchdog · MOSFET cell switching (break-before-make) · overcurrent / OVP / undervoltage / low-SoC protection · IWDG kick',
    },
    'can': {
        'label':       'CAN Task',
        'priority':    '1 (Low)',
        'period_ms':   10,
        'stack_words': 320,
        'desc':        'MCP2515 10 Hz CAN broadcast (0x101) · diagnostic request/response (0x7E0 / 0x7E8) · UART \'D\' key diagnostic trigger',
    },
}


# ─── Helpers ─────────────────────────────────────────────────────────────────
def _na(s):
    """Return None for 'n/a', else float. None is the sentinel for unavailable."""
    if s is None or s == 'n/a':
        return None
    try:
        return float(s)
    except (ValueError, TypeError):
        return None


def _decode_faults(flt_int: int) -> list:
    out = []
    for bit, (name, severity) in FAULT_DEFS.items():
        out.append({
            'bit':    f'0x{bit:02X}',
            'name':   name,
            'active': bool(flt_int & bit),
            'severity': severity,
        })
    return out


def _decode_ovp(mask: int) -> dict:
    """
    OVP bitmask from BMS firmware (new code):
      bit 0 = Cell 1 OVP bleed (BAL1_PIN / PB5) — active when v_cell1 > OVP_TRIP_V (3.40 V)
      bit 1 = Cell 2 OVP bleed (BAL2_PIN / PB4) — active when v_cell2 > OVP_TRIP_V (3.40 V)
    OVP clears when voltage drops below OVP_CLEAR_V (3.30 V).
    Cell 3 has no OVP bleed FET.
    """
    return {
        'mask':       mask,
        'cell1':      bool(mask & 0x01),
        'cell2':      bool(mask & 0x02),
        'cell3':      False,
        'any_active': bool(mask & 0x03),
    }


def _ts() -> str:
    return datetime.now().isoformat(timespec='milliseconds')


# ─── Public API ───────────────────────────────────────────────────────────────
def parse_line(line: str):
    """
    Parse one raw UART line from the BMS firmware.

    Returns a dict:
      {
        type      : str   – 'telemetry' | 'pulse' | 'result' | 'system' | 'error' | 'unknown'
        timestamp : str   – ISO-8601
        raw       : str   – original stripped line
        simulated : bool  – True when firmware was built with BMS_SIM_SENSOR=1
        data      : dict  – type-specific payload (None values = n/a from firmware)
      }
    Returns None for empty input. Never raises.
    """
    line = line.strip()
    if not line:
        return None

    ts = _ts()

    # Strip optional simulated-mode prefix (#SIM #V=...)
    simulated = line.startswith('#SIM ')
    if simulated:
        line = line[5:].strip()

    # ── Telemetry ─────────────────────────────────────────────────────────────
    if line.startswith('#V='):
        data = _parse_tel_kvp(line)
        if data is not None:
            return {
                'type':      'telemetry',
                'timestamp': ts,
                'raw':       ('#SIM ' if simulated else '') + line,
                'simulated': simulated,
                'data':      data,
            }

    # ── Pulse measurement ─────────────────────────────────────────────────────
    m = _PULSE.match(line)
    if m:
        try:
            return {
                'type':      'pulse',
                'timestamp': ts,
                'raw':       line,
                'simulated': simulated,
                'data': {
                    'vpre': float(m.group('Vpre')),
                    'ipre': float(m.group('Ipre')),
                    'vp':   float(m.group('Vp')),
                    'ip':   float(m.group('Ip')),
                    'dV':   float(m.group('dV')),
                    'dI':   float(m.group('dI')),
                    # Rtot can be n/a when dI <= SOH_MIN_DELTA_I_A (0.08 A)
                    'rtot': _na(m.group('Rtot')),
                }
            }
        except Exception:
            pass

    # ── Pulse result ──────────────────────────────────────────────────────────
    m = _RESULT.match(line)
    if m:
        try:
            return {
                'type':      'result',
                'timestamp': ts,
                'raw':       line,
                'simulated': simulated,
                'data': {
                    'n':    int(m.group('n')),
                    # Rtot = median total path resistance (fixture + cell R0) in mOhm
                    'rtot': float(m.group('Rtot')),
                    # R0 = Rtot - BMS_R0_FIXTURE_MOHM (1280), clamped >= 0
                    'r0':   float(m.group('R0')),
                    # SoH may be absent in older firmware; None = n/a
                    'soh':  _na(m.group('SoH')),
                }
            }
        except Exception:
            pass

    # ── Sensor / I2C error (lines starting with #) ────────────────────────────
    if line.startswith('#'):
        return {
            'type':      'error',
            'timestamp': ts,
            'raw':       line,
            'simulated': False,
            'data':      {'message': line}
        }

    # ── BMS system messages (BMS: ...) ────────────────────────────────────────
    if line.startswith('BMS:'):
        return {
            'type':      'system',
            'timestamp': ts,
            'raw':       line,
            'simulated': False,
            'data':      {'message': line}
        }

    # ── Unrecognised ──────────────────────────────────────────────────────────
    return {
        'type':      'unknown',
        'timestamp': ts,
        'raw':       line,
        'simulated': False,
        'data':      {}
    }
