"""OPTIONAL local-only simulated vehicle TCP server. NEVER drives hardware.

Run this script in terminal 1 and app.py in terminal 2. Set GUI host=127.0.0.1,
port=1001. Prints decoded commands, periodically emits sample telemetry.
"""
from __future__ import annotations

import argparse
import socket
import struct
import time

from protocol import HEADER, TRAILER, COMMAND_SIZE
from receiver_mixer import from_manual_packet


def telemetry_packet() -> bytes:
    data = struct.pack('>11f',
                       35.0753, 129.0846, 0.0, 45.0, 0.0, 0.0,
                       100.0, 24.3, 1.2, 28.1, 0.5)
    return HEADER + b'\xb1' + data + bytes([11, 0]) + TRAILER


def serve(host: str = '127.0.0.1', port: int = 1001) -> None:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as listener:
        listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        listener.bind((host, port))
        listener.listen(1)
        print(f'SIMULATION ONLY — listening on {host}:{port}', flush=True)
        while True:
            conn, peer = listener.accept()
            print('Connected:', peer, flush=True)
            with conn:
                conn.settimeout(0.2)
                buffer = bytearray()
                last = 0.0
                try:
                    while True:
                        if time.monotonic() - last >= 0.2:
                            conn.sendall(telemetry_packet())
                            last = time.monotonic()
                        try:
                            data = conn.recv(4096)
                        except socket.timeout:
                            continue
                        if not data:
                            break
                        buffer.extend(data)
                        while len(buffer) >= COMMAND_SIZE:
                            if buffer[:3] != HEADER or buffer[42:47] != TRAILER:
                                del buffer[0]
                                continue
                            frame = bytes(buffer[:COMMAND_SIZE])
                            del buffer[:COMMAND_SIZE]
                            if frame[3] == 0:
                                print('STOP', flush=True)
                            elif frame[3] == 1:
                                surge, sway, yaw = struct.unpack_from('>iii', frame, 4)
                                relay, esc = frame[21], frame[22]
                                yaw_reference = struct.unpack_from('>f', frame, 16)[0]
                                t1, t2, t3, t4 = from_manual_packet(frame)
                                print(f'Surge={surge:6} Sway={sway:6} Yaw={yaw:6} '
                                      f'YawWire={yaw_reference:.1f} Relay={relay} ESC={esc} '
                                      f'expected words T1={t1} T2={t2} T3={t3} T4={t4}', flush=True)
                except (OSError, ConnectionError) as exc:
                    print('Connection ended:', exc, flush=True)
            print('Disconnected', flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='Manual TCP vehicle simulation')
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=1001)
    args = parser.parse_args()
    serve(args.host, args.port)
