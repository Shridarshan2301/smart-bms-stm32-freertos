"""
Serial Handler — reads STM32 UART output in a background thread and
forwards parsed telemetry to connected WebSocket clients via Flask-SocketIO.

UART configuration (from MX_USART2_UART_Init in main.c):
    Baud:     115200
    DataBits: 8
    Parity:   None
    StopBits: 1
    Flow:     None
"""

import threading
import time
import serial
import serial.tools.list_ports

from telemetry_parser import parse_line


class SerialHandler:
    BAUD_RATE    = 115200
    MAX_RETRIES  = 5
    RETRY_DELAY  = 2.0   # seconds between reconnect attempts
    READ_TIMEOUT = 1.0   # serial read timeout

    def __init__(self, socketio):
        self._sio        = socketio
        self._port       = None          # serial.Serial object
        self._thread     = None
        self._lock       = threading.Lock()
        self.running     = False
        self.connected   = False
        self.port_name   = None

    # ── Public API ────────────────────────────────────────────────────────────
    @staticmethod
    def list_ports():
        """Return available COM ports sorted by device name."""
        ports = serial.tools.list_ports.comports()
        return sorted(
            [{'port': p.device, 'description': p.description or p.device}
             for p in ports],
            key=lambda x: x['port']
        )

    def connect(self, port):
        """Open *port* and start the reader thread.  Safe to call while already connected."""
        with self._lock:
            if self.connected:
                self._stop()

            try:
                s = serial.Serial(
                    port=port,
                    baudrate=self.BAUD_RATE,
                    bytesize=serial.EIGHTBITS,
                    parity=serial.PARITY_NONE,
                    stopbits=serial.STOPBITS_ONE,
                    timeout=self.READ_TIMEOUT,
                )
            except serial.SerialException as exc:
                msg = str(exc)
                self._emit_status(False, port, f'Failed to open {port}: {msg}')
                return False, msg

            self._port     = s
            self.port_name = port
            self.connected = True
            self.running   = True

            self._thread = threading.Thread(
                target=self._reader_loop, daemon=True, name='bms-serial-reader'
            )
            self._thread.start()

            self._emit_status(True, port, f'Connected to {port} at {self.BAUD_RATE} baud')
            return True, f'Connected to {port}'

    def disconnect(self) -> None:
        """Cleanly stop the reader thread and close the serial port."""
        with self._lock:
            self._stop()
        self._emit_status(False, self.port_name, f'Disconnected from {self.port_name}')

    # ── Internal helpers ──────────────────────────────────────────────────────
    def _stop(self):
        """Must be called while holding self._lock."""
        self.running   = False
        self.connected = False
        if self._port and self._port.is_open:
            try:
                self._port.close()
            except Exception:
                pass
        self._port = None

    def _emit_status(self, connected, port, message):
        self._sio.emit('connection_status', {
            'connected': connected,
            'port':      port,
            'message':   message,
        })

    def _open_port(self):
        """Try to (re-)open self.port_name.  Returns True on success."""
        try:
            self._port = serial.Serial(
                port=self.port_name,
                baudrate=self.BAUD_RATE,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=self.READ_TIMEOUT,
            )
            return True
        except serial.SerialException:
            return False

    def _reader_loop(self):
        """Background thread: read lines, parse, emit over WebSocket."""
        buf          = b''
        retry_count  = 0

        while self.running:
            # ── Ensure port is open ───────────────────────────────────────────
            if self._port is None or not self._port.is_open:
                if retry_count >= self.MAX_RETRIES:
                    self._sio.emit('connection_status', {
                        'connected': False,
                        'port':      self.port_name,
                        'message':   f'Reconnection failed after {self.MAX_RETRIES} attempts. '
                                     'Please reconnect manually.',
                    })
                    self.running   = False
                    self.connected = False
                    break

                retry_count += 1
                self._sio.emit('connection_status', {
                    'connected': False,
                    'port':      self.port_name,
                    'message':   f'Connection lost. Reconnecting… (attempt {retry_count}/{self.MAX_RETRIES})',
                })
                time.sleep(self.RETRY_DELAY)

                if self._open_port():
                    retry_count  = 0
                    self.connected = True
                    buf = b''
                    self._emit_status(True, self.port_name, f'Reconnected to {self.port_name}')
                continue

            # ── Read data ─────────────────────────────────────────────────────
            try:
                chunk = self._port.read(512)
            except serial.SerialException as exc:
                if self.running:
                    self.connected = False
                    self._sio.emit('serial_error', {'message': f'Read error: {exc}'})
                    try:
                        self._port.close()
                    except Exception:
                        pass
                    self._port = None
                continue
            except Exception as exc:
                if self.running:
                    self._sio.emit('serial_error', {'message': f'Unexpected error: {exc}'})
                time.sleep(0.05)
                continue

            if not chunk:
                continue  # timeout with no data — loop

            retry_count = 0
            buf += chunk

            # ── Extract complete lines ────────────────────────────────────────
            while b'\n' in buf:
                idx  = buf.index(b'\n')
                raw  = buf[:idx]
                buf  = buf[idx + 1:]

                try:
                    text = raw.decode('utf-8', errors='replace').strip()
                except Exception:
                    continue

                if not text:
                    continue

                try:
                    parsed = parse_line(text)
                except Exception as exc:
                    self._sio.emit('serial_error', {'message': f'Parse error: {exc}', 'raw': text})
                    continue

                if parsed is not None:
                    self._sio.emit('serial_data', parsed)
