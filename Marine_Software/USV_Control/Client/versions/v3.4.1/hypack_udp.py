"""Minimal, one-way NMEA-over-UDP fanout for HYPACK on the SAME Windows PC.

The sender never opens the real COM port. It only forwards complete NMEA
lines already read from COM5 by SerialHub. All bytes (including checksum and
CRLF) remain unchanged. No VNINS/HDT conversions or navigation processing.
"""
from __future__ import annotations
import socket
import threading
import time


class NMEAUdpForwarder:
    def __init__(self, host: str = '127.0.0.1', port: int = 50000,
                 enabled: bool = True):
        if not (1 <= int(port) <= 65535):
            raise ValueError('UDP destination port must be in 1..65535')
        self.destination = (host, int(port))
        self.enabled = bool(enabled)
        self.packets_sent = 0
        self.bytes_sent = 0
        self.send_errors = 0
        self.last_sent_at = None
        self.last_error = ''
        self._lock = threading.RLock()
        self._sock = None

    def set_enabled(self, enabled: bool):
        with self._lock:
            self.enabled = bool(enabled)

    def forward(self, sentence: bytes) -> bool:
        """Nonblocking exact-byte forwarding of a complete NMEA sentence.

        The NMEA talker may be GP/GN/VN/etc. We deliberately DO NOT parse
        or transform GPHDT. HYPACK can choose the sentences it understands.
        Return True means OS accepted a UDP send, NOT HYPACK acknowledgement.
        """
        if not isinstance(sentence, bytes) or not (1 <= len(sentence) <= 1024):
            return False
        if not sentence.startswith((b'$', b'!')) or not sentence.endswith(b'\n'):
            return False
        with self._lock:
            if not self.enabled:
                return False
            try:
                if self._sock is None:
                    self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                    self._sock.setblocking(False)
                sent = self._sock.sendto(sentence, self.destination)
                if sent != len(sentence):
                    raise OSError(f'incomplete UDP datagram ({sent}/{len(sentence)})')
                self.packets_sent += 1
                self.bytes_sent += sent
                self.last_sent_at = time.monotonic()
                self.last_error = ''
                return True
            except (OSError, ValueError) as exc:
                self.send_errors += 1
                self.last_error = str(exc)
                # UDP errors never interrupt GNSS parsing or motor / TCP control.
                if self._sock is not None:
                    try: self._sock.close()
                    except OSError: pass
                    self._sock = None
                return False

    def status(self) -> dict:
        with self._lock:
            return {
                'enabled': self.enabled,
                'destination': self.destination,
                'packets_sent': self.packets_sent,
                'bytes_sent': self.bytes_sent,
                'send_errors': self.send_errors,
                'last_sent_at': self.last_sent_at,
                'last_error': self.last_error,
            }

    def close(self):
        with self._lock:
            if self._sock is not None:
                try: self._sock.close()
                except OSError: pass
                self._sock = None
