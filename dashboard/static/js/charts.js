/**
 * charts.js — Chart.js real-time graph management for Smart BMS Dashboard
 *
 * Five charts: Voltage, Current, Temperature, SoC, SoH (only when valid data arrives)
 * Rolling 60-second window, n/a values represented as null (Chart.js spans the gap).
 * Pause/resume functionality.
 */

'use strict';

const CHART_WINDOW = 60;   // data points (~60 seconds, one per telemetry frame)
const POINT_RADIUS = 0;    // no dots — clean line only
const TENSION      = 0.3;

// Colour palette
const COLORS = {
  voltage:     '#00d4ff',
  current:     '#a855f7',
  temperature: '#ff7c00',
  soc:         '#00e87a',
  soh:         '#1a6fff',
};

// Global pause state and chart refs
let _paused   = false;
let _charts   = {};
let _hasValidSoH = false;

// ── Chart defaults ──────────────────────────────────────────────────────────
Chart.defaults.color          = '#7a91b5';
Chart.defaults.font.family    = "'JetBrains Mono', monospace";
Chart.defaults.font.size      = 10;

function _makeDataset(label, color) {
  return {
    label,
    data:                [],
    borderColor:         color,
    backgroundColor:     color + '22',
    borderWidth:         2,
    pointRadius:         POINT_RADIUS,
    pointHoverRadius:    4,
    fill:                true,
    tension:             TENSION,
    spanGaps:            true,   // connect across null (n/a) values
  };
}

function _makeOptions(yLabel, yMin, yMax, yStepSize) {
  return {
    responsive:          true,
    maintainAspectRatio: false,
    animation:           { duration: 200 },
    interaction:         { intersect: false, mode: 'index' },
    plugins: {
      legend: { display: false },
      tooltip: {
        backgroundColor: '#0f1829',
        borderColor:     '#1a2d4a',
        borderWidth:     1,
        titleColor:      '#dde8f5',
        bodyColor:       '#7a91b5',
        callbacks: {
          label: ctx => ctx.raw === null ? 'N/A' : `${ctx.dataset.label}: ${ctx.raw}`,
        },
      },
    },
    scales: {
      x: {
        type:    'category',
        grid:    { color: '#1a2d4a55' },
        ticks:   {
          maxTicksLimit: 7,
          maxRotation:   0,
          color:         '#3d5278',
        },
      },
      y: {
        grid:    { color: '#1a2d4a55' },
        ticks:   { stepSize: yStepSize, color: '#3d5278' },
        title:   { display: true, text: yLabel, color: '#3d5278', font: { size: 10 } },
        min:     yMin,
        max:     yMax,
        suggestedMin: yMin,
        suggestedMax: yMax,
      },
    },
  };
}

// ── Public API ───────────────────────────────────────────────────────────────

/**
 * Initialise all charts.  Call once after DOM is ready.
 */
function initCharts() {
  _charts.voltage = new Chart(
    document.getElementById('chart-voltage'),
    {
      type:    'line',
      data:    { labels: [], datasets: [_makeDataset('Voltage (V)', COLORS.voltage)] },
      options: _makeOptions('V', 2.8, 4.3, 0.2),
    }
  );

  _charts.current = new Chart(
    document.getElementById('chart-current'),
    {
      type:    'line',
      data:    { labels: [], datasets: [_makeDataset('Current (A)', COLORS.current)] },
      options: _makeOptions('A', 0, 2.0, 0.2),
    }
  );

  _charts.temperature = new Chart(
    document.getElementById('chart-temp'),
    {
      type:    'line',
      data:    { labels: [], datasets: [_makeDataset('Temperature (°C)', COLORS.temperature)] },
      options: _makeOptions('°C', 0, 60, 10),
    }
  );

  _charts.soc = new Chart(
    document.getElementById('chart-soc'),
    {
      type:    'line',
      data:    { labels: [], datasets: [_makeDataset('SoC (%)', COLORS.soc)] },
      options: _makeOptions('%', 0, 105, 20),
    }
  );

  // SoH chart: visible only once valid SoH arrives
  _charts.soh = new Chart(
    document.getElementById('chart-soh'),
    {
      type:    'line',
      data:    { labels: [], datasets: [_makeDataset('SoH (%)', COLORS.soh)] },
      options: _makeOptions('%', 0, 105, 20),
    }
  );
}

/**
 * Add one telemetry data point to all charts.
 * soh value should be a number or null (null = n/a, do NOT pass 0 for n/a).
 */
function addChartPoint(ts, voltage, current, temp, soc, soh) {
  if (_paused) return;

  // Format timestamp as HH:MM:SS for the x-axis label
  const d = new Date(ts);
  const label = d.toLocaleTimeString('en-GB', { hour12: false });

  _pushPoint(_charts.voltage,     label, voltage);
  _pushPoint(_charts.current,     label, current);
  _pushPoint(_charts.temperature, label, temp);
  _pushPoint(_charts.soc,         label, soc);

  // Only add SoH if the value is not null; still push null to keep x-axis aligned
  if (soh !== null && soh !== undefined) {
    _hasValidSoH = true;
    // Show the SoH chart card
    const sohCard = document.getElementById('soh-chart-card');
    if (sohCard) sohCard.classList.remove('hidden');
  }
  _pushPoint(_charts.soh, label, soh !== null && soh !== undefined ? soh : null);

  // Update all charts
  Object.values(_charts).forEach(c => c.update('none'));
}

/**
 * Pause or resume all chart updates.
 */
function setPaused(paused) {
  _paused = paused;
  document.querySelectorAll('.chart-paused-overlay').forEach(el => {
    el.classList.toggle('visible', paused);
  });
}

function isPaused() { return _paused; }

/**
 * Clear all chart data.
 */
function clearCharts() {
  Object.values(_charts).forEach(c => {
    c.data.labels   = [];
    c.data.datasets.forEach(ds => { ds.data = []; });
    c.update('none');
  });
  _hasValidSoH = false;
  const sohCard = document.getElementById('soh-chart-card');
  if (sohCard) sohCard.classList.add('hidden');
}

// ── Internal helpers ─────────────────────────────────────────────────────────
function _pushPoint(chart, label, value) {
  const maxLen = CHART_WINDOW;
  chart.data.labels.push(label);
  chart.data.datasets[0].data.push(value);
  if (chart.data.labels.length > maxLen) {
    chart.data.labels.shift();
    chart.data.datasets[0].data.shift();
  }
}
