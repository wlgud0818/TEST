import socket
import struct
import threading
import time
import unittest

from protocol import HEADER, TRAILER, manual_packet
from transport import TcpTransport


class LocalServerTest(unittest.TestCase):
    def test_loopback_tcp_connect_send_receive_stop(self):
        listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        listener.bind(('127.0.0.1', 0))
        port = listener.getsockname()[1]
        listener.listen(1)
        commands = []
        ready = threading.Event()
        done = threading.Event()

        def mock_server():
            ready.set()
            connection, _ = listener.accept()
            connection.settimeout(1)
            try:
                tel = (HEADER + b'\xb1' + struct.pack('>11f',
                       35, 129, 1, 2, 3, 4, 5, 6, 7, 8, 9) + bytes([10, 0]) + TRAILER)
                connection.sendall(tel[:7])
                connection.sendall(tel[7:])
                buff = bytearray()
                end = time.monotonic() + 3
                while time.monotonic() < end:
                    try:
                        data = connection.recv(4096)
                    except socket.timeout:
                        break
                    if not data:
                        break
                    buff.extend(data)
                    while len(buff) >= 47:
                        commands.append(bytes(buff[:47]))
                        del buff[:47]
            finally:
                connection.close()
                listener.close()
                done.set()

        threading.Thread(target=mock_server, daemon=True).start()
        self.assertTrue(ready.wait(2))
        transport = TcpTransport(interval_ms=30)
        transport.connect('127.0.0.1', port)
        events = []
        end = time.monotonic() + 2
        while time.monotonic() < end:
            events.extend(transport.poll_events())
            if any(x[0] == 'connected' for x in events):
                break
            time.sleep(.02)
        self.assertTrue(any(x[0] == 'connected' for x in events))
        command = manual_packet(200, 0, -50, 2000, 100)
        transport.publish(command, immediate=True)
        time.sleep(.18)
        transport.close()
        self.assertTrue(done.wait(3))
        events.extend(transport.poll_events())
        self.assertTrue(any(x[0] == 'telemetry' for x in events), events)
        self.assertIn(command, commands)
        self.assertEqual(commands[-1][3], 0)  # STOP before disconnect
        self.assertTrue(all(len(c) == 47 and c.endswith(TRAILER) for c in commands))


if __name__ == '__main__':
    unittest.main()
