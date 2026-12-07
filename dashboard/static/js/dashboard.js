/**
 * dashboard.js — Smart BMS Real-Time Dashboard
 * WebSocket client, UI update logic, fault decoding, OVP panel, serial console.
 *
 * Firmware field mappings (new bare-metal RTOS firmware):
 *   OVP bit 0 = Cell 1 overvoltage bleed (BAL1_PIN / PB5) — trips at 3.40 V
 *   OVP bit 1 = Cell 2 overvoltage bleed (BAL2_PIN / PB4) — trips at 3.40 V
 *   Cell 3 has no OVP bleed FET.
 *   FAULT_OVERVOLT = 0x80 (new fault bit)
 *   FAULT_OVERTEMP threshold = 27.0 °C
 *   STK field removed from telemetry in this firmware.
 *
 * Data integrity rules:
 *   • null == n/a from firmware. Never display null as 0.
 *   • R0=0.0 is a valid measurement (fixture subtraction clamped). Display as 0.0 mΩ.
 *   • Individual cell voltages are NOT available simultaneously from the telemetry.
 */

'use strict';

// ── State ────────────────────────────────────────────────────────────────────
let socket            = null;
let isConnected       = false;
let isMonitoring      = true;
let consoleAutoScroll = true;
let consoleFilter     = 'all';

const pulseHistory    = [];   // last 3 pulse measurements
const MAX_PULSE       = 3;
const faultEvents     = [];   // timestamped fault events
const MAX_FAULT_EVENTS= 20;

// ── DOM refs (populated in init) ─────────────────────────────────────────────
const $ = id => document.getElementById(id);

// ── Helpers ──────────────────────────────────────────────────────────────────
function fmtVal(v, decimals = 1, suffix = '') {
  if (v === null || v === undefined) return 'N/A';
  return Number(v).toFixed(decimals) + suffix;
}

function fmtTime(isoStr) {
  const d = new Date(isoStr);
  return d.toLocaleTimeString('en-GB', { hour12: false });
}

function fmtTimeMs(isoStr) {
  const d = new Date(isoStr);
  return d.toLocaleTimeString('en-GB', { hour12: false }) +
         '.' + String(d.getMilliseconds()).padStart(3, '0');
}

function showToast(msg, type = 'info', duration = 4000) {
  const c = $('toast-container');
  const t = document.createElement('div');
  t.className = `toast ${type}`;
  t.textContent = msg;
  c.appendChild(t);
  setTimeout(() => { t.remove(); }, duration);
}

function appendToLog(container, entry, maxRows = 200) {
  container.appendChild(entry);
  while (container.children.length > maxRows) {
    container.removeChild(container.firstChild);
  }
}

// ── Connection management ────────────────────────────────────────────────────
async function refreshPorts() {
  try {
    const res  = await fetch('/api/ports');
    const data = await res.json();
    const dl   = $('port-datalist');
    const inp  = $('port-select');
    const prev = inp.value;          // preserve what the user already typed

    // Rebuild the datalist suggestions
    dl.innerHTML = '';
    data.ports.forEach(p => {
      const opt = document.createElement('option');
      opt.value = p.port;
      opt.label = p.description !== p.port ? p.description : '';
      dl.appendChild(opt);
    });

    // Auto-fill the input only when it is still empty
    if (!prev && data.ports.length === 1) {
      inp.value = data.ports[0].port;
    } else if (!prev) {
      // Pre-fill COM8 as a sensible default for this setup
      inp.value = 'COM8';
    }

    if (data.ports.length === 0) {
      showToast('No COM ports detected. You can still type the port name manually (e.g. COM8).', 'warning');
    } else {
      showToast(`Found ${data.ports.length} port(s). You can also type a port name manually.`, 'info', 2500);
    }
  } catch (e) {
    showToast(`Failed to list ports: ${e.message}`, 'error');
  }
}

async function connectPort() {
  // Value comes from the free-text input — works for detected ports AND
  // manually typed names like COM8 even when not in the datalist.
  const port = ($('port-select').value || '').trim().toUpperCase();
  if (!port) {
    showToast('Type or select a COM port first (e.g. COM8).', 'warning');
    $('port-select').focus();
    return;
  }
  $('btn-connect').disabled = true;
  try {
    const res  = await fetch('/api/connect', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ port }),
    });
    const data = await res.json();
    if (!data.success) {
      showToast(data.message, 'error');
      $('btn-connect').disabled = false;
    }
  } catch (e) {
    showToast(`Connection error: ${e.message}`, 'error');
    $('btn-connect').disabled = false;
  }
}

async function disconnectPort() {
  try {
    await fetch('/api/disconnect', { method: 'POST' });
  } catch (e) {
    showToast(`Disconnect error: ${e.message}`, 'error');
  }
}

// ── Status bar ───────────────────────────────────────────────────────────────
function setConnectionStatus(connected, port, message) {
  isConnected = connected;
  const dot   = $('status-dot');
  const txt   = $('status-text');
  dot.className = 'status-dot' + (connected ? ' online' : '');
  txt.textContent = message || (connected ? `Connected: ${port}` : 'Disconnected');

  $('btn-connect').disabled    =  connected;
  $('btn-disconnect').disabled = !connected;
  $('btn-start').disabled      = !connected;
  $('btn-stop').disabled       = !connected;

  if (!connected) {
    dot.className = message && message.includes('lost') ? 'status-dot error' : 'status-dot';
  }
}

// ── Metric card updates ──────────────────────────────────────────────────────
function updateMetricCard(id, value, decimals, suffix, colorFn) {
  const el = $(id);
  if (!el) return;
  if (value === null || value === undefined) {
    el.textContent = 'N/A';
    el.className   = 'metric-value na';
    return;
  }
  el.textContent = value.toFixed(decimals) + suffix;
  el.className   = 'metric-value';
  if (colorFn) {
    const col = colorFn(value);
    el.style.color = col;
  } else {
    el.style.color = '';
  }
}

function voltageColor(v) {
  if (v < 3.2)  return 'var(--red)';
  if (v < 3.5)  return 'var(--yellow)';
  return 'var(--cyan)';
}
function currentColor(i) {
  if (i > 1.0)  return 'var(--red)';
  if (i > 0.5)  return 'var(--yellow)';
  return 'var(--text)';
}
function tempColor(t) {
  if (t > 27)   return 'var(--red)';    // CELL_OVERTEMP_TRIP_C = 27.0 °C in new firmware
  if (t > 24)   return 'var(--yellow)';
  return 'var(--orange)';
}
function r0Color(r) {
  if (r > 200)  return 'var(--red)';
  if (r > 80)   return 'var(--yellow)';
  return 'var(--green)';
}
function sohColor(s) {
  if (s < 50)   return 'var(--red)';
  if (s < 80)   return 'var(--yellow)';
  return 'var(--green)';
}
function sohRelColor(s) {
  if (s < 60)   return 'var(--red)';
  if (s < 85)   return 'var(--yellow)';
  return 'var(--cyan)';
}

// ── SoC ring ────────────────────────────────────────────────────────────────
function updateSoCRing(soc) {
  const ring      = $('soc-ring-fill');
  const label     = $('soc-ring-label');
  const bar       = $('soc-bar-fill');
  const pct       = $('soc-pct');
  const CIRC      = 283;   // 2π × 45 ≈ 283

  if (soc === null || soc === undefined) {
    if (pct)   pct.textContent  = 'N/A';
    if (label) label.textContent = 'SoC';
    if (ring)  ring.style.strokeDashoffset = CIRC;
    if (bar)   bar.style.width = '0%';
    return;
  }

  const frac    = Math.max(0, Math.min(100, soc)) / 100;
  const offset  = CIRC * (1 - frac);
  const color   = soc < 20 ? 'var(--red)' : soc < 50 ? 'var(--yellow)' : 'var(--green)';

  if (ring) {
    ring.style.strokeDashoffset = offset;
    ring.style.stroke           = color;
    ring.style.filter           = `drop-shadow(0 0 6px ${color})`;
  }
  if (pct)   pct.textContent  = soc.toFixed(1);
  if (bar)   { bar.style.width = `${frac * 100}%`; bar.style.background = color; }
}

// ── Battery cell visualization ───────────────────────────────────────────────
function updateBatteryCells(bat, st, stName, ovpInfo) {
  // Reset ALL cells first — explicit remove+add avoids classList.toggle race
  [1, 2, 3].forEach(id => {
    const card = $(`cell-${id}`);
    if (!card) return;
    card.classList.remove('active');
    const badge = card.querySelector('.cell-badge');
    if (badge) {
      badge.className = 'cell-inactive-badge';
      badge.innerHTML = '○ Standby';
    }
  });

  // Activate ONLY the correct cell
  if (bat >= 1 && bat <= 3) {
    const activeCard = $(`cell-${bat}`);
    if (activeCard) {
      activeCard.classList.add('active');
      const badge = activeCard.querySelector('.cell-badge');
      if (badge) {
        badge.className = 'cell-active-badge';
        badge.innerHTML = '<span>●</span> ACTIVE';
      }
    }
  }

  // Update OVP bleed indicators (cells 1 & 2 only — cell 3 has no FET)
  [1, 2].forEach(id => {
    const dot  = $(`bal-dot-${id}`);
    const txt  = $(`bal-txt-${id}`);
    const active = id === 1 ? ovpInfo.cell1 : ovpInfo.cell2;
    if (dot) {
      dot.className = 'cell-bal-dot' + (active ? ' balancing' : '');
    }
    if (txt) {
      txt.textContent = active ? 'OVP Bleed…' : 'Idle';
      txt.style.color = active ? 'var(--red)' : 'var(--text-3)';
    }
  });

  // System state badge
  const stBadge = $('system-state-badge');
  if (stBadge) {
    stBadge.textContent = stName;
    const cls = { 0: 'boot', 1: 'ok', 2: 'ok', 3: 'ok', 4: 'crit' };
    stBadge.className = 'state-badge ' + (cls[st] || 'boot');
  }

  const batVal = $('active-bat-val');
  if (batVal) batVal.textContent = bat === 0 ? 'None' : `Cell ${bat}`;
}

// ── Fault monitor ────────────────────────────────────────────────────────────
function updateFaults(faults, flt, ts) {
  const anyFault = faults.some(f => f.active);
  const anyCrit  = faults.some(f => f.active && f.severity === 'critical');
  const anyWarn  = faults.some(f => f.active && f.severity === 'warning');

  const os = $('overall-status');
  if (os) {
    os.className = 'state-badge' + (anyCrit ? ' crit' : anyWarn ? ' warn' : ' ok');
    os.innerHTML = anyCrit ? '🔴 FAULT ACTIVE'
                 : anyWarn ? '🟡 WARNING'
                 : '🟢 No Active Faults';
  }

  faults.forEach(f => {
    const item = document.querySelector(`[data-fault-bit="${f.bit}"]`);
    if (!item) return;
    item.className = 'fault-item' + (f.active ? ` active ${f.severity}` : '');
  });

  // Log new fault events
  if (flt !== 0) {
    const activeFaults = faults.filter(f => f.active);
    const key = activeFaults.map(f => f.bit).join(',');
    const last = faultEvents[faultEvents.length - 1];
    if (!last || last.key !== key) {
      const evt = { ts, key, faults: activeFaults };
      faultEvents.push(evt);
      if (faultEvents.length > MAX_FAULT_EVENTS) faultEvents.shift();
      appendFaultEvent(evt);
    }
  }
}

function appendFaultEvent(evt) {
  const log = $('fault-events');
  if (!log) return;

  // Clear the placeholder on first real event
  const placeholder = log.querySelector('[style*="color:var(--text-3)"]');
  if (placeholder) placeholder.remove();

  const row = document.createElement('div');
  row.className = 'fault-event';

  const faultList = evt.faults.map(f =>
    `<span class="fault-event-name ${f.severity || ''}">${escapeHtml(f.name)} [${f.bit}]</span>`
  ).join(' · ');

  row.innerHTML = `
    <span class="fault-event-ts">${fmtTime(evt.ts)}</span>
    <span class="fault-event-msg">${faultList || 'Unknown fault'}</span>
  `;
  appendToLog(log, row);
  log.scrollTop = log.scrollHeight;
}

// ── RTOS task panel (stack bars) ─────────────────────────────────────────────
// STK field removed from new firmware telemetry; bars show static allocation info.
function updateRtosTasks(stk, stkValid) {
  // stk may be undefined/null in new firmware (STK field removed).
  // The task-stack-fill bars stay at their CSS default (100% free look).
  if (!stk) return;

  const tasks = [
    { key: 'telemetry',   stk: stk.telemetry   },
    { key: 'arbitration', stk: stk.arbitration  },
    { key: 'can',         stk: stk.can          },
  ];

  tasks.forEach(({ key, stk: s }) => {
    const freeEl  = $(`stk-free-${key}`);
    const barEl   = $(`stk-bar-${key}`);
    const labelEl = $(`stk-label-${key}`);
    if (!freeEl) return;

    if (!stkValid) {
      freeEl.textContent  = 'Not reported';
      if (barEl)   barEl.style.width = '100%';
      if (labelEl) labelEl.textContent = 'STK field removed in this firmware';
      return;
    }

    const freeWords  = s.free;
    const totalWords = s.total;
    const usedWords  = totalWords - freeWords;
    const freePct    = Math.max(0, Math.min(100, (freeWords / totalWords) * 100));
    freeEl.textContent = `${freeWords} words free / ${totalWords} total`;
    if (labelEl) {
      labelEl.textContent = `Peak used: ${usedWords * 4} B / ${totalWords * 4} B`;
    }
    if (barEl) {
      barEl.style.width = `${freePct}%`;
      barEl.className = 'task-stack-fill' +
        (freePct < 20 ? ' crit' : freePct < 40 ? ' warn' : '');
    }
  });
}

// ── Pulse test section ───────────────────────────────────────────────────────
function addPulseMeasurement(pulse) {
  pulseHistory.push(pulse);
  if (pulseHistory.length > MAX_PULSE) pulseHistory.shift();

  const tbody = $('pulse-tbody');
  if (!tbody) return;
  tbody.innerHTML = '';

  pulseHistory.forEach((p, idx) => {
    const tr = document.createElement('tr');
    tr.innerHTML = `
      <td>#${idx + 1}</td>
      <td>${p.vpre.toFixed(3)} V</td>
      <td>${p.ipre.toFixed(3)} A</td>
      <td>${p.vp.toFixed(3)} V</td>
      <td>${p.ip.toFixed(3)} A</td>
      <td>${p.dV.toFixed(3)} V</td>
      <td>${p.dI.toFixed(3)} A</td>
      <td class="${p.rtot === null ? 'na-cell' : ''}">${p.rtot !== null ? p.rtot.toFixed(0) + ' mΩ' : 'N/A'}</td>
    `;
    tbody.appendChild(tr);
  });
}

function updatePulseResult(result) {
  const box = $('pulse-result-box');
  if (!box) return;

  $('res-n').textContent    = `${result.n} pulses`;
  $('res-rtot').textContent = `${result.rtot.toFixed(0)} mΩ`;
  $('res-r0').textContent   = `${result.r0.toFixed(0)} mΩ`;

  const sohEl = $('res-soh');
  if (sohEl) {
    sohEl.textContent = result.soh !== null ? result.soh.toFixed(1) + ' %' : 'N/A';
    sohEl.style.color = result.soh === null ? 'var(--text-3)'
                      : result.soh < 50     ? 'var(--red)'
                      : result.soh < 80     ? 'var(--yellow)'
                      : 'var(--green)';
  }

  box.style.display = 'grid';
  const ts = $('pulse-result-ts');
  if (ts) ts.textContent = `Last result: ${fmtTime(result._ts || new Date().toISOString())}`;
}

// ── System log ───────────────────────────────────────────────────────────────
function appendSystemLog(ts, message, type) {
  const log = $('syslog');
  if (!log) return;

  const row   = document.createElement('div');
  row.className = 'log-entry';

  const typeMap = {
    telemetry: { cls: 'log-type-tel',    label: 'TEL' },
    system:    { cls: 'log-type-system', label: 'SYS' },
    error:     { cls: 'log-type-error',  label: 'ERR' },
    unknown:   { cls: 'log-type-info',   label: 'RX'  },
    result:    { cls: 'log-type-info',   label: 'RES' },
  };
  const t = typeMap[type] || { cls: 'log-type-info', label: type.toUpperCase().slice(0, 3) };

  row.innerHTML = `
    <span class="log-ts">${fmtTime(ts)}</span>
    <span class="log-type-badge ${t.cls}">${t.label}</span>
    <span class="log-msg">${escapeHtml(message)}</span>
  `;
  appendToLog(log, row, 300);

  // Auto-scroll
  log.scrollTop = log.scrollHeight;
}

// ── Serial console ───────────────────────────────────────────────────────────
function appendConsole(parsed) {
  const con = $('console-output');
  if (!con) return;

  const typeTag = {
    telemetry: { tag: 'TEL',  cls: 'con-tag-tel' },
    pulse:     { tag: 'PULSE',cls: 'con-tag-pulse' },
    result:    { tag: 'RES',  cls: 'con-tag-res' },
    system:    { tag: 'SYS',  cls: 'con-tag-sys' },
    error:     { tag: 'ERR',  cls: 'con-tag-err' },
    unknown:   { tag: 'UNK',  cls: 'con-tag-unk' },
  };

  const t = typeTag[parsed.type] || { tag: '???', cls: 'con-tag-unk' };

  // Apply filter
  if (consoleFilter !== 'all' && consoleFilter !== parsed.type) return;

  const row = document.createElement('div');
  row.className    = 'console-line';
  row.dataset.type = parsed.type;
  row.innerHTML = `
    <span class="con-ts">${fmtTimeMs(parsed.timestamp)}</span>
    <span class="con-tag ${t.cls}">[${t.tag}]</span>
    <span class="con-raw">${escapeHtml(parsed.raw || '')}</span>
  `;

  appendToLog(con, row, 500);
  if (consoleAutoScroll) con.scrollTop = con.scrollHeight;
}

function escapeHtml(s) {
  return String(s)
    .replace(/&/g, '&amp;')
    .replace(/</g, '&lt;')
    .replace(/>/g, '&gt;');
}

// ── Main telemetry handler ───────────────────────────────────────────────────
function handleTelemetry(d) {
  if (!isMonitoring) return;
  try {
    const data = d.data;

    // Metric cards
    updateMetricCard('val-voltage', data.voltage, 3, '', voltageColor);
    updateMetricCard('val-current', data.current, 3, '', currentColor);
    updateMetricCard('val-temp',    data.temp,    1, '', tempColor);
    updateMetricCard('val-soh',     data.soh,     1, '', sohColor);
    updateMetricCard('val-r0',      data.r0,      1, '', r0Color);
    updateMetricCard('val-sohrel',  data.soh_rel, 1, '', sohRelColor);

    // SoC
    updateSoCRing(data.soc);
    updateMetricCard('val-soc', data.soc, 1, '', v => v < 20 ? 'var(--red)' : v < 50 ? 'var(--yellow)' : 'var(--green)');

    // Active battery
    const batEl = $('val-bat');
    if (batEl) batEl.textContent = data.bat === 0 ? 'None' : 'Cell ' + data.bat;

    // FLT hex register
    const fltHex = $('flt-hex');
    if (fltHex) fltHex.textContent = '0x' + (data.flt >>> 0).toString(16).padStart(2, '0').toUpperCase();

    // OVP register
    const ovpHex = $('ovp-hex');
    if (ovpHex) ovpHex.textContent = '0x' + (data.ovp >>> 0).toString(16).padStart(2, '0').toUpperCase();

    // Battery cells + OVP indicators
    updateBatteryCells(data.bat, data.st, data.st_name, data.ovp_info || {cell1:false, cell2:false});

    // Faults
    updateFaults(data.faults, data.flt, d.timestamp);

    // Charts (null for n/a values — never pass 0 for n/a)
    addChartPoint(
      d.timestamp,
      data.voltage,
      data.current,
      data.temp,
      data.soc,
      data.soh       // null if n/a
    );

    // Simulated mode badge
    const sim = $('sim-badge');
    if (sim) sim.classList.toggle('visible', !!d.simulated);

    // Update last-seen time
    const lastEl = $('last-update');
    if (lastEl) lastEl.textContent = 'Last update: ' + fmtTimeMs(d.timestamp);

  } catch (err) {
    console.error('[handleTelemetry] JS error:', err, '\nRaw data:', d);
  }
}

// ── WebSocket setup ──────────────────────────────────────────────────────────
function initSocket() {
  socket = io({ transports: ['websocket'], reconnectionAttempts: 10 });

  socket.on('connect', () => {
    console.log('[WS] Connected to dashboard server');
  });

  socket.on('disconnect', () => {
    showToast('Lost connection to dashboard server. Reconnecting…', 'warning');
  });

  socket.on('connection_status', msg => {
    setConnectionStatus(msg.connected, msg.port, msg.message);
    appendSystemLog(new Date().toISOString(), msg.message, 'system');
    if (msg.connected) {
      showToast(`Connected to ${msg.port}`, 'success');
    } else if (msg.message && msg.message.includes('lost')) {
      showToast(msg.message, 'error');
    }
  });

  socket.on('serial_data', parsed => {
    // Always log to console
    appendConsole(parsed);

    switch (parsed.type) {
      case 'telemetry':
        handleTelemetry(parsed);
        // Log every telemetry line to the system log in raw format
        appendSystemLog(parsed.timestamp, parsed.raw, 'telemetry');
        break;

      case 'pulse':
        addPulseMeasurement(parsed.data);
        appendSystemLog(parsed.timestamp, `Pulse: Vpre=${parsed.data.vpre.toFixed(3)}V  Rtot=${parsed.data.rtot !== null ? parsed.data.rtot.toFixed(0) + ' mΩ' : 'N/A'}`, 'result');
        break;

      case 'result':
        parsed.data._ts = parsed.timestamp;
        updatePulseResult(parsed.data);
        appendSystemLog(parsed.timestamp, `Result: n=${parsed.data.n}  Rtot=${parsed.data.rtot.toFixed(0)} mΩ  R0=${parsed.data.r0.toFixed(0)} mΩ  SoH=${parsed.data.soh !== null ? parsed.data.soh.toFixed(1) + '%' : 'n/a'}`, 'result');
        break;

      case 'system':
        appendSystemLog(parsed.timestamp, parsed.data.message, 'system');
        break;

      case 'error':
        // Log to system log and console only — do NOT show a toast for every
        // firmware error message (e.g. #ISOLATED fires continuously and would
        // flood the screen with pop-ups).
        appendSystemLog(parsed.timestamp, parsed.data.message, 'error');
        break;

      case 'unknown':
        if (parsed.raw) appendSystemLog(parsed.timestamp, parsed.raw, 'unknown');
        break;
    }
  });

  socket.on('serial_error', err => {
    appendSystemLog(new Date().toISOString(), err.message, 'error');
    showToast(err.message, 'error');
  });
}

// ── UI wiring ────────────────────────────────────────────────────────────────
function wireUI() {
  $('btn-refresh').addEventListener('click', refreshPorts);
  $('btn-connect').addEventListener('click', connectPort);
  $('btn-disconnect').addEventListener('click', disconnectPort);

  $('btn-start').addEventListener('click', () => {
    isMonitoring = true;
    showToast('Monitoring started', 'success');
  });
  $('btn-stop').addEventListener('click', () => {
    isMonitoring = false;
    showToast('Monitoring paused', 'info');
  });

  $('btn-pause-graphs').addEventListener('click', () => {
    const paused = !isPaused();
    setPaused(paused);
    $('btn-pause-graphs').textContent = paused ? '▶ Resume Graphs' : '⏸ Pause Graphs';
    showToast(paused ? 'Graphs paused' : 'Graphs resumed', 'info');
  });

  $('btn-clear-log').addEventListener('click', () => {
    const log = $('syslog');
    if (log) log.innerHTML = '';
    showToast('System log cleared', 'info');
  });

  // Console toggle
  const toggle = document.querySelector('.console-toggle');
  const body   = document.querySelector('.console-body');
  toggle.addEventListener('click', () => {
    const open = body.classList.toggle('visible');
    toggle.classList.toggle('open', open);
  });

  // Console controls
  $('btn-clear-console').addEventListener('click', () => {
    $('console-output').innerHTML = '';
  });
  $('btn-autoscroll').addEventListener('click', () => {
    consoleAutoScroll = !consoleAutoScroll;
    $('btn-autoscroll').classList.toggle('active', consoleAutoScroll);
  });

  // Console type filters
  document.querySelectorAll('.filter-btn').forEach(btn => {
    btn.addEventListener('click', () => {
      document.querySelectorAll('.filter-btn').forEach(b => b.classList.remove('active'));
      btn.classList.add('active');
      consoleFilter = btn.dataset.filter;
    });
  });
}

// ── Init ─────────────────────────────────────────────────────────────────────
window.addEventListener('DOMContentLoaded', async () => {
  wireUI();
  initSocket();
  initCharts();

  // Initial state
  setConnectionStatus(false, null, 'Select a COM port and click Connect');
  await refreshPorts();
  setPaused(false);

  // Mark autoscroll active by default
  const asBtn = $('btn-autoscroll');
  if (asBtn) asBtn.classList.add('active');
});
