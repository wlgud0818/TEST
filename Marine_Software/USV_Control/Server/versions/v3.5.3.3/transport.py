"""TCP client for original USV server, with one send writer and recv worker."""
from __future__ import annotations

import queue
import socket
import threading
import time
from typing import Callable

from protocol import TelemetryParser, stop_packet, PrecisePosition


class TcpTransport:
    """Nonblocking GUI connection, latest-state commands, regular heartbeat.

    All network work is off the Tk main thread. poll_events() is called from Tk.
    """
    def __init__(self, interval_ms: int = 100) -> None:
        self.interval_s = interval_ms / 1000.0
        self.events: queue.Queue = queue.Queue(maxsize=200)
        self._lock = threading.Lock()
        self._socket: socket.socket | None = None
        self._outgoing = stop_packet()
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._closing = False
        self._connected = False
        self._worker: threading.Thread | None = None
        self._send_thread: threading.Thread | None = None
        self._recv_thread: threading.Thread | None = None
        self._generation = 0

    @property
    def connected(self) -> bool:
        with self._lock:
            return self._connected

    def _event(self, kind: str, value: object, generation: int) -> None:
        with self._lock:
            if self._generation != generation:
                return
        try:
            self.events.put_nowait((kind, value))
        except queue.Full:
            if kind != 'telemetry':
                try:
                    self.events.get_nowait()
                    self.events.put_nowait((kind, value))
                except queue.Empty:
                    pass

    def connect(self, host: str, port: int) -> None:
        with self._lock:
            if self._connected or (self._worker is not None and self._worker.is_alive()):
                raise RuntimeError('이미 연결 또는 접속 중입니다.')
            self._generation += 1
            generation = self._generation
            self._stop = threading.Event()
            self._wake = threading.Event()
            self._outgoing = stop_packet()
            self._closing = False
            self._worker = threading.Thread(target=self._connection_worker,
                                            args=(host, port, generation), daemon=True)
            self._worker.start()

    def _connection_worker(self, host: str, port: int, generation: int) -> None:
        try:
            sock = socket.create_connection((host, port), timeout=3.0)
            sock.settimeout(0.4)
        except OSError as ex:
            self._event('error', f'접속 실패: {ex}', generation)
            return
        with self._lock:
            if self._generation != generation or self._stop.is_set():
                sock.close()
                return
            self._socket = sock
            self._connected = True
        self._event('connected', (host, port), generation)
        self._send_thread = threading.Thread(target=self._sender, args=(sock, generation), daemon=True)
        self._recv_thread = threading.Thread(target=self._receiver, args=(sock, generation), daemon=True)
        self._send_thread.start()
        self._recv_thread.start()

    def publish(self, packet: bytes, immediate: bool = False) -> None:
        with self._lock:
            if not self._connected or self._closing:
                return
            self._outgoing = packet
        if immediate:
            self._wake.set()

    def close(self) -> None:
        """Graceful disconnect: sends opcode 00 STOP before socket close."""
        with self._lock:
            if not self._connected:
                self._stop.set()
                return
            self._closing = True
            self._outgoing = stop_packet()
        self._wake.set()

    def _sender(self, sock: socket.socket, generation: int) -> None:
        next_send = time.monotonic()
        try:
            while not self._stop.is_set():
                remain = max(0.0, next_send - time.monotonic())
                self._wake.wait(remain)
                self._wake.clear()
                if self._stop.is_set():
                    break
                with self._lock:
                    packet = self._outgoing
                    closing = self._closing
                sock.sendall(packet)
                if closing:
                    break
                next_send = time.monotonic() + self.interval_s
        except OSError as ex:
            self._event('error', f'전송 오류: {ex}', generation)
        finally:
            self._terminate(sock, generation)

    def _receiver(self, sock: socket.socket, generation: int) -> None:
        parser = TelemetryParser()
        try:
            while not self._stop.is_set():
                try:
                    data = sock.recv(4096)
                except socket.timeout:
                    continue
                if not data:
                    break
                for message in parser.feed_messages(data):
                    kind = 'precise' if isinstance(message,PrecisePosition) else 'telemetry'
                    self._event(kind, message, generation)
        except OSError as ex:
            if not self._stop.is_set():
                self._event('error', f'수신 오류: {ex}', generation)
        finally:
            self._terminate(sock, generation)

    def _terminate(self, sock: socket.socket, generation: int) -> None:
        with self._lock:
            if self._generation != generation or self._socket is not sock:
                return
            self._stop.set()
            self._connected = False
            self._socket = None
            self._closing = False
        try:
            sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        sock.close()
        self._wake.set()
        self._event('disconnected', None, generation)

    def poll_events(self, limit: int = 100) -> list[tuple[str, object]]:
        result = []
        for _ in range(limit):
            try:
                result.append(self.events.get_nowait())
            except queue.Empty:
                break
        return result
