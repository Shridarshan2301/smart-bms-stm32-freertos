"""
Smart BMS Dashboard — Flask + Flask-SocketIO backend.

Start with:
    python app.py
Then open http://127.0.0.1:5000 in a browser.

This server is READ-ONLY with respect to the STM32.
It never transmits commands to the firmware.
"""

from flask import Flask, jsonify, render_template, request
from flask_socketio import SocketIO

from serial_handler import SerialHandler
from telemetry_parser import TASK_CONFIG, BMS_STATES, FAULT_DEFS

app = Flask(__name__)
app.config['SECRET_KEY'] = 'bms_dashboard_2024'

socketio     = SocketIO(app, cors_allowed_origins='*', async_mode='threading')
serial_hdlr  = SerialHandler(socketio)


# ─── REST endpoints ───────────────────────────────────────────────────────────
@app.route('/')
def index():
    return render_template('index.html')


@app.route('/api/ports')
def api_ports():
    return jsonify({'ports': SerialHandler.list_ports()})


@app.route('/api/connect', methods=['POST'])
def api_connect():
    data = request.get_json(force=True) or {}
    port = data.get('port', '').strip()
    if not port:
        return jsonify({'success': False, 'message': 'No COM port specified.'}), 400
    ok, msg = serial_hdlr.connect(port)
    return jsonify({'success': ok, 'message': msg}), (200 if ok else 500)


@app.route('/api/disconnect', methods=['POST'])
def api_disconnect():
    serial_hdlr.disconnect()
    return jsonify({'success': True, 'message': 'Disconnected.'})


@app.route('/api/status')
def api_status():
    return jsonify({
        'connected': serial_hdlr.connected,
        'port':      serial_hdlr.port_name,
    })


@app.route('/api/firmware_info')
def api_firmware_info():
    """Serve static firmware metadata for the dashboard RTOS panel."""
    return jsonify({
        'tasks':      TASK_CONFIG,
        'bms_states': BMS_STATES,
        'fault_defs': {f'0x{k:02X}': v for k, v in FAULT_DEFS.items()},
    })


# ─── WebSocket events ─────────────────────────────────────────────────────────
@socketio.on('connect')
def on_ws_connect():
    socketio.emit('connection_status', {
        'connected': serial_hdlr.connected,
        'port':      serial_hdlr.port_name,
        'message':   (
            f'STM32 connected on {serial_hdlr.port_name}'
            if serial_hdlr.connected
            else 'STM32 not connected — select a COM port and click Connect.'
        ),
    })


# ─── Entry point ──────────────────────────────────────────────────────────────
if __name__ == '__main__':
    print('=' * 60)
    print('  Smart BMS Real-Time Dashboard')
    print('  STM32 NUCLEO-F401RE · FreeRTOS · v15')
    print('=' * 60)
    print('  Open http://127.0.0.1:5000 in your browser')
    print('  Press Ctrl+C to stop')
    print('=' * 60)
    socketio.run(app, host='127.0.0.1', port=5000, debug=False)
