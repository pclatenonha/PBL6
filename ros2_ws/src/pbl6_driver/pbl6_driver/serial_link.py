"""One serial port to one MCU, with a reader thread (no ROS).

- Opens the port, waits `boot_delay` s (Mega resets on open, ~2 s bootloader),
  flushes boot garbage, then reads '\n'-terminated ASCII lines.
- Reconnects automatically if the port disappears (USB unplug).
- Optional keepalive: sends 'PING' every `ping_period` s (firmware sends no
  reply to PING).
- Line callbacks: add_line_callback(prefix, cb). cb(line) runs on the reader
  thread, so keep it short.
- send(line) / send_and_wait(line, expect_prefix, timeout) for other modules
  (trajectory thread). This driver itself only sends PING.
"""

from __future__ import annotations

import threading
import time
from typing import Callable, List, Optional, Tuple

import serial


class SerialLinkError(RuntimeError):
    pass


LineCallback = Callable[[str], None]


class SerialLink:
    def __init__(self, name: str, port: str, baud: int = 115200,
                 boot_delay: float = 0.0, ping_period: float = 0.0,
                 reconnect_period: float = 1.0,
                 log: Optional[Callable[[str, str], None]] = None):
        self.name = name
        self.port = port
        self.baud = baud
        self.boot_delay = boot_delay
        self.ping_period = ping_period
        self.reconnect_period = reconnect_period
        self._log = log or (lambda level, msg: None)

        self._ser: Optional[serial.Serial] = None
        self._ser_lock = threading.Lock()      # guards _ser and writes
        self._cb_lock = threading.Lock()
        self._callbacks: List[Tuple[str, LineCallback]] = []
        self._waiters: List[dict] = []
        self._stop = threading.Event()
        self._connected = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self.lines_rx = 0
        self.last_rx_time: Optional[float] = None  # time.monotonic()

    # ------------------------------------------------------------------ API
    @property
    def connected(self) -> bool:
        return self._connected.is_set()

    def start(self) -> None:
        if self._thread is None:
            self._thread = threading.Thread(target=self._run, name=f'serial-{self.name}',
                                            daemon=True)
            self._thread.start()

    def stop(self) -> None:
        # Let the reader thread close the port itself (read timeout 0.1 s);
        # closing it from here races with an in-progress read.
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        self._close()

    def wait_connected(self, timeout: float) -> bool:
        return self._connected.wait(timeout)

    def add_line_callback(self, prefix: str, cb: LineCallback) -> None:
        """cb(line) for every received line whose upper-cased text starts with
        prefix.upper(). Empty prefix = every line."""
        with self._cb_lock:
            self._callbacks.append((prefix.upper(), cb))

    def send(self, line: str) -> None:
        data = (line.rstrip('\r\n') + '\n').encode('ascii')
        with self._ser_lock:
            if self._ser is None or not self._connected.is_set():
                raise SerialLinkError(f'{self.name}: not connected')
            try:
                self._ser.write(data)
            except (serial.SerialException, OSError) as e:
                raise SerialLinkError(f'{self.name}: write failed: {e}') from e

    def send_and_wait(self, line: str, expect_prefix: str, timeout: float = 1.0) -> str:
        """Send line, return the first received line starting with expect_prefix.
        Raises SerialLinkError if an 'E,' line arrives first, TimeoutError on timeout."""
        w = {'prefix': expect_prefix.upper(), 'event': threading.Event(), 'line': None}
        with self._cb_lock:
            self._waiters.append(w)
        try:
            self.send(line)
            if not w['event'].wait(timeout):
                raise TimeoutError(f'{self.name}: no {expect_prefix!r} reply to {line!r}')
            got = w['line']
            if got.upper().startswith('E,') and not w['prefix'].startswith('E,'):
                raise SerialLinkError(f'{self.name}: {line!r} -> {got}')
            return got
        finally:
            with self._cb_lock:
                if w in self._waiters:
                    self._waiters.remove(w)

    # ------------------------------------------------------------- internals
    def _open(self) -> bool:
        try:
            ser = serial.Serial(self.port, self.baud, timeout=0.1, write_timeout=0.5)
        except (serial.SerialException, OSError) as e:
            self._log('debug', f'{self.name}: cannot open {self.port}: {e}')
            return False
        if self.boot_delay > 0:
            self._log('info', f'{self.name}: opened {self.port}, waiting '
                              f'{self.boot_delay:.1f} s for MCU boot')
            if self._stop.wait(self.boot_delay):
                ser.close()
                return False
        try:
            ser.reset_input_buffer()
        except (serial.SerialException, OSError):
            pass
        with self._ser_lock:
            self._ser = ser
        self._connected.set()
        self._log('info', f'{self.name}: connected on {self.port} @ {self.baud}')
        return True

    def _close(self) -> None:
        self._connected.clear()
        with self._ser_lock:
            ser, self._ser = self._ser, None
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass

    def _dispatch(self, line: str) -> None:
        up = line.upper()
        with self._cb_lock:
            cbs = [cb for p, cb in self._callbacks if up.startswith(p)]
            for w in self._waiters:
                if w['line'] is None and (up.startswith(w['prefix']) or up.startswith('E,')):
                    w['line'] = line
                    w['event'].set()
        for cb in cbs:
            try:
                cb(line)
            except Exception as e:  # never kill the reader thread
                self._log('error', f'{self.name}: callback error on {line!r}: {e!r}')

    def _run(self) -> None:
        warned = False
        while not self._stop.is_set():
            if not self._open():
                if not warned:
                    self._log('warn', f'{self.name}: waiting for port {self.port}')
                    warned = True
                self._stop.wait(self.reconnect_period)
                continue
            warned = False
            buf = bytearray()
            next_ping = time.monotonic()
            try:
                while not self._stop.is_set():
                    if self.ping_period > 0 and time.monotonic() >= next_ping:
                        next_ping = time.monotonic() + self.ping_period
                        try:
                            self.send('PING')
                        except SerialLinkError:
                            raise serial.SerialException('ping write failed')
                    with self._ser_lock:
                        ser = self._ser
                    if ser is None:
                        break
                    chunk = ser.read(ser.in_waiting or 1)
                    if not chunk:
                        continue
                    buf.extend(chunk)
                    while True:
                        i = buf.find(b'\n')
                        if i < 0:
                            break
                        raw, buf = bytes(buf[:i]), buf[i + 1:]
                        line = raw.decode('ascii', errors='replace').strip()
                        if not line:
                            continue
                        self.lines_rx += 1
                        self.last_rx_time = time.monotonic()
                        self._dispatch(line)
                    if len(buf) > 4096:  # no newline for too long: garbage
                        buf.clear()
            except (serial.SerialException, OSError) as e:
                if not self._stop.is_set():
                    self._log('warn', f'{self.name}: connection lost: {e}')
            self._close()
            if not self._stop.is_set():
                self._stop.wait(self.reconnect_period)
