"""Exact original motor-controller and auxiliary serial wire protocols."""
from __future__ import annotations
from dataclasses import dataclass, field
import threading

NEUTRAL = 0x7FFF


def clamp(x, low, high):
    return min(max(x, low), high)


def mix(surge: int, sway: int, heading: int, limit: int) -> tuple[int, int, int, int]:
    """Manual thrust allocation: only the bow-side thruster is reduced in a turn.

    The existing operator sends negative heading for Q (port turn) and positive
    heading for E (starboard turn). The C# physical-location comment identifies
    Th1=bow port and Th4=bow starboard (Th3=stern port, Th2=stern starboard).
    For a simultaneous longitudinal + yaw command, attenuate ONLY the selected
    bow unit, keeping all three other longitudinal commands intact.

    Standalone yaw and lateral-only commands retain the validated v1 allocation.
    Percent meters are based on the incoming speed limit, not motor rated output.
    """
    cap = min(32767, abs(int(limit)))
    s = clamp(int(surge), -cap, cap)
    w = clamp(int(sway), -cap, cap)
    h = clamp(int(heading), -cap, cap)
    if s != 0 and h != 0:
        # Preserve the old lateral axis's per-motor polarity, but do not
        # subtract heading from both motors on the turning side.
        delta = [s - w, s + w, s - w, s + w]
        bow_index = 0 if h < 0 else 3  # Q -> Th1 (port bow), E -> Th4 (stbd bow)
        # Reduce magnitude towards neutral, not reverse motor direction.
        reduction = min(abs(s), abs(h))
        delta[bow_index] -= (1 if s > 0 else -1) * reduction
    else:
        delta = [s - w + h, s + w + h, s - w - h, s + w - h]
    return tuple(clamp(NEUTRAL + value, NEUTRAL - cap, NEUTRAL + cap) for value in delta)


def thrust_percent(value: int, limit: int) -> float:
    """Signed percent relative to the CURRENT command speed limit (+/-100%)."""
    cap = min(32767, abs(int(limit)))
    if cap == 0:
        return 0.0
    return float(clamp((int(value) - NEUTRAL) * 100.0 / cap, -100.0, 100.0))


def thruster_frames(values: tuple[int, int, int, int]) -> bytes:
    """Original command: e000[5..8]00656[hex16]00000000 CR for each channel."""
    if len(values) != 4 or any(not 0 <= v <= 65535 for v in values):
        raise ValueError('Four unsigned 16-bit thruster values required')
    return ''.join(f'e000{address}00656{v:04x}00000000\r' for address, v in zip('5678', values)).encode('ascii')


def esc_frames(enable: bool) -> bytes:
    # Same ASCII protocol as original ESC_SW().
    return ''.join(f'e000{address}006410{int(enable)}\r' for address in '5678').encode('ascii')


@dataclass
class MotorState:
    rpm: float = 0.
    voltage: float = 0.
    current: float = 0.
    status: int = 0
    motor_temp: float = 0.
    controller_temp: float = 0.
    di_input: int = 0
    ad_input: int = 0
    battery_current: float = 0.


class MotorParser:
    """Original JSerial: 27 ASCII bytes containing 8 hex telemetry bytes."""
    def __init__(self):
        self.data = bytearray()
        self.state = MotorState()

    def feed(self, chunk: bytes) -> list[MotorState]:
        self.data.extend(chunk)
        out = []
        while len(self.data) >= 27:
            if self.data[0] != 0x65 or self.data[26] != 13:
                del self.data[0]
                continue
            frame = bytes(self.data[:27]); del self.data[:27]
            if frame[4] != ord('5') or frame[9] != ord('8') or frame[8] not in (ord('6'), ord('7')):
                continue
            try:
                # byte_hex reverse in original, then UInt16 little-endian reads.
                raw = bytes.fromhex(frame[10:26].decode('ascii'))[::-1]
                def u16(o): return int.from_bytes(raw[o:o+2], 'little')
                st = self.state
                if frame[8] == ord('6'):
                    st.rpm = (u16(6) - 32767) * .305
                    st.voltage = u16(4) * .003
                    st.current = (u16(2) - 32767) * .01875
                    st.status = u16(0)
                else:
                    st.motor_temp = raw[7] - 55
                    st.controller_temp = raw[6] - 55
                    st.di_input = u16(4)
                    st.ad_input = u16(2)
                    st.battery_current = u16(0)
                out.append(MotorState(**vars(st)))
            except (UnicodeError, ValueError):
                continue
        if len(self.data) > 4096:
            del self.data[:-26]
        return out


class SerialHub:
    """One serial owner per device; any I/O error is visible to caller."""
    def __init__(self, ports=None, on_gnss=None, on_motor=None, on_log=None):
        self.port_names = ports or {'gnss': 'COM5', 'motor': 'COM3', 'winch': 'COM4', 'relay': 'COM8'}
        self.ports = {}
        self.locks = {k: threading.Lock() for k in self.port_names}
        self.reader_threads = []
        self.stop = threading.Event()
        self.on_gnss = on_gnss or (lambda line: None)
        self.on_motor = on_motor or (lambda state: None)
        self.log = on_log or (lambda msg: None)

    def open(self):
        try:
            import serial
        except ImportError as exc:
            self.log("pyserial is required: run_windows.bat installs it")
            return
        for name, port_name in self.port_names.items():
            try:
                baud = 9600 if name in ('relay', 'winch') else 115200
                self.ports[name] = serial.Serial(port_name, baudrate=baud, timeout=.15, write_timeout=.5,
                                                  dsrdtr=False, rtscts=False)
                if name == 'gnss':
                    self.ports[name].dtr = True  # Original GNSS DtrEnable
                self.log(f'{name}: {port_name} connected')
            except (serial.SerialException, OSError, ValueError) as exc:
                self.log(f'{name}: {port_name} ERROR: {exc}')
        for name in ('gnss', 'motor'):
            if name in self.ports:
                t = threading.Thread(target=self._read, args=(name,), daemon=True)
                t.start(); self.reader_threads.append(t)

    def _read(self, name):
        port = self.ports[name]
        parser = MotorParser() if name == 'motor' else None
        while not self.stop.is_set():
            try:
                if name == 'gnss':
                    line = port.readline().decode('ascii', errors='replace').strip()
                    if line: self.on_gnss(line)
                else:
                    chunk = port.read(max(1, min(2048, port.in_waiting)))
                    for state in parser.feed(chunk): self.on_motor(state)
            except (OSError, Exception) as exc:
                if not self.stop.is_set(): self.log(f'{name} read error: {exc}')
                break

    def write(self, device: str, data: bytes, required=False) -> bool:
        port = self.ports.get(device)
        if port is None or not port.is_open:
            if required: self.log(f'{device} NOT CONNECTED; output rejected')
            return False
        try:
            with self.locks[device]:
                if port.write(data) != len(data):
                    raise OSError('incomplete serial write')
            return True
        except (OSError, Exception) as exc:
            self.log(f'{device} serial write failed: {exc}')
            return False

    def close(self):
        self.stop.set()
        for port in self.ports.values():
            try: port.close()
            except Exception: pass
