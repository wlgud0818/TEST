"""Exact original motor-controller and auxiliary serial wire protocols."""
from __future__ import annotations
from dataclasses import dataclass, field
import threading
import time
from can_diagnostics import Diagnostics
from can_tx_guard import CAN_FRAME_GAP, validated_frames
from sac4_config import BATTERY_CURRENT_A_PER_COUNT, BATTERY_CURRENT_ZERO_RAW

NEUTRAL = 0x7FFF
# Only reverse after physical low-speed calibration if W+A/W+D lateral
# direction is opposite to the requested direction for this installation.
DIAGONAL_PAIR_INVERTED = False


def clamp(x, low, high):
    return min(max(x, low), high)


def mix(surge: int, sway: int, heading: int, limit: int) -> tuple[int, int, int, int]:
    """Allocate W/S+A/D to *diagonal* rather than same-side thruster pairs.

    Physical map from original C# comment:
        T1 = bow port, T2 = stern starboard, T3 = stern port, T4 = bow starboard.
    The diagonal pairs (T1,T2) and (T3,T4) are balanced fore/aft and port/stbd.
    This preserves the previously validated W+Q / W+E single-bow yaw behavior.

    Assumes symmetric 45-degree thruster azimuth and matched drive polarities.
    A real vessel must verify left/right sign and zero-yaw under load. An
    open-loop allocation alone cannot guarantee zero yaw in current/wind.
    """
    cap = min(32767, abs(int(limit)))
    s = clamp(int(surge), -cap, cap)
    w = clamp(int(sway), -cap, cap)
    h = clamp(int(heading), -cap, cap)
    if s != 0:
        delta = [s, s, s, s]
        if w:
            reduction = min(abs(s), abs(w))
            # Moving astern reverses the effective lateral direction of a
            # particular physical thruster group, hence swap diagonal group.
            pair = (0, 1) if ((s > 0) == (w < 0)) else (2, 3)
            if DIAGONAL_PAIR_INVERTED:
                pair = (2, 3) if pair == (0, 1) else (0, 1)
            for index in pair:
                delta[index] -= (1 if s > 0 else -1) * reduction
        if h:
            # Preserve single bow-only turn correction for Q/E and INS hold.
            index = 0 if h < 0 else 3
            delta[index] -= (1 if s > 0 else -1) * min(abs(s), abs(h))
    else:
        # Keep validated pure-sway and pure-yaw behavior unchanged.
        delta = [-w + h, w + h, -w - h, w - h]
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
    battery_current: float | None = None  # Estimated DC battery current in amperes; None until valid frame
    battery_current_raw: int | None = None  # raw CAN 16-bit BaseID+3 bytes 7-8
    has_motor_feedback: bool = False  # BaseID+2 / COM3 code 6 valid
    has_aux_feedback: bool = False  # BaseID+3 / COM3 code 7 valid


class MotorParser:
    """Original JSerial 27-byte ASCII protocol with SAC4 CAN scale decoding.

    SAC4 BaseID+3 frame: byte 7/8 = estimated battery current, unsigned
    16-bit with configurable zero offset and A/count conversion. 0xFFFF
    signifies an invalid/unavailable measurement per SAC user manual.
    """
    def __init__(self, *, battery_a_per_count=None, battery_zero_raw=None):
        self.data = bytearray()
        self.state = MotorState()
        self.battery_a_per_count = (BATTERY_CURRENT_A_PER_COUNT if battery_a_per_count is None
                                    else float(battery_a_per_count))
        self.battery_zero_raw = (BATTERY_CURRENT_ZERO_RAW if battery_zero_raw is None
                                 else int(battery_zero_raw))
        if not (0 < self.battery_a_per_count < 10 and 0 <= self.battery_zero_raw <= 65534):
            raise ValueError('invalid SAC4 battery-current scaling')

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
                    st.has_motor_feedback = True
                else:
                    st.motor_temp = raw[7] - 55
                    st.controller_temp = raw[6] - 55
                    st.di_input = u16(4)
                    st.ad_input = u16(2)
                    # Keep the original v3 field reads intact. Decoding SAC4
                    # battery current is optional and cannot reject other readings.
                    battery_raw = u16(0)
                    st.has_aux_feedback = True
                    st.battery_current_raw = None if battery_raw == 0xffff else battery_raw
                    try:
                        st.battery_current = (None if battery_raw == 0xffff else
                            (battery_raw - self.battery_zero_raw) * self.battery_a_per_count)
                    except (ArithmeticError, TypeError, ValueError, OverflowError):
                        st.battery_current = None
                out.append(MotorState(**vars(st)))
            except (UnicodeError, ValueError):
                continue
        if len(self.data) > 4096:
            del self.data[:-26]
        return out


# GNSS connection profiles. Motor / auxiliary COM assignments never depend on this.
GNSS_PROFILES = {
    'ins': ('COM5', 115200),
    'gps': ('COM10', 4800),
    'none': (None, None),
}


class SerialHub:
    """Hardware serial connections with independently selectable GNSS source.

    GNSS failure/missing port never prevents motor, winch or relay serials
    from opening. Switching GNSS closes only the GNSS port and reader.
    """
    def __init__(self, ports=None, on_gnss=None, on_motor=None, on_log=None,
                 gnss_mode='ins', on_gnss_raw=None):
        if gnss_mode not in GNSS_PROFILES:
            raise ValueError(f'unknown GNSS profile: {gnss_mode}')
        defaults = {'motor': 'COM3', 'winch': 'COM4', 'relay': 'COM8'}
        if ports:
            defaults.update({k: v for k, v in ports.items() if k != 'gnss'})
        self.port_names = defaults
        self.ports = {}
        self.locks = {k: threading.Lock() for k in ('gnss', *defaults.keys())}
        self.reader_threads = []
        self._gnss_reader = None
        self._gnss_stop = threading.Event()
        self._active = False
        self._lock = threading.RLock()
        self.stop = threading.Event()
        self.gnss_mode = gnss_mode
        self.gnss_status = '대기'
        self.on_gnss = on_gnss or (lambda line: None)
        self.on_gnss_raw = on_gnss_raw or (lambda raw: None)
        self.on_motor = on_motor or (lambda state: None)
        self.log = on_log or (lambda msg: None)
        # Passive COM3 diagnostics; independent of Manual command loop.
        self.motor_rx_bytes = 0
        self.motor_rx_frames = 0
        self.motor_last_frame_at = None
        self.motor_rx_error = None
        self.can_diagnostics = None
        # One non-queued normal group; urgent writes cancel its unsent tail.
        self._tx_state = threading.Lock()
        self._tx_ready = threading.Event()
        self._tx_worker = None
        self._tx_job = None
        self._tx_busy = False
        self._tx_cancel = None
        self._tx_last_end = None
        self._tx_fault = False  # uncertain byte boundary; no automatic retry/reset

    def _open_serial(self, port_name, baud, *, gnss=False):
        import serial
        device = serial.Serial(port_name, baudrate=baud, timeout=.15,
                               write_timeout=.5, dsrdtr=False, rtscts=False)
        if gnss:
            try:
                device.dtr = True  # Same as original GNSS DtrEnable
            except (OSError, ValueError, AttributeError):
                pass
        return device

    def open(self):
        if self._active:
            return
        self.stop.clear()
        self._active = True
        try:
            self.can_diagnostics = Diagnostics(self.log)
            self.can_diagnostics.start()
        except Exception as exc:
            self.can_diagnostics = None
            self.log(f'CAN diagnostics unavailable: {exc}')
        try:
            import serial  # noqa: F401
        except ImportError:
            self.log('pyserial 미설치: run_windows.bat 으로 설치')
            self.gnss_status = 'pyserial 없음'
            return
        for name, port_name in self.port_names.items():
            baud = 9600 if name in ('relay', 'winch') else 115200
            try:
                self.ports[name] = self._open_serial(port_name, baud)
                self.log(f'{name}: {port_name} ({baud}) connected')
            except (OSError, ValueError, Exception) as exc:
                if name == 'motor':
                    self._measure_can('open_error', exc)
                self.log(f'{name}: {port_name} ERROR: {exc}')
        if 'motor' in self.ports:
            t = threading.Thread(target=self._read_motor, name='MotorReader', daemon=True)
            t.start()
            self.reader_threads.append(t)
        self.set_gnss_mode(self.gnss_mode)

    def set_gnss_mode(self, mode: str) -> bool:
        """Hot-switch only GNSS. Returns whether selected GNSS port opened.

        'none' is considered a successful configuration, and opens nothing.
        All motor and auxiliary serials remain untouched.
        """
        if mode not in GNSS_PROFILES:
            raise ValueError(f'unknown GNSS profile: {mode}')
        with self._lock:
            self._gnss_stop.set()
            previous = self.ports.pop('gnss', None)
            if previous is not None:
                try:
                    previous.close()
                except Exception:
                    pass
            if self._gnss_reader is not None and self._gnss_reader.is_alive():
                self._gnss_reader.join(timeout=1.0)
            self._gnss_reader = None
            self.gnss_mode = mode
            port_name, baud = GNSS_PROFILES[mode]
            if mode == 'none':
                self.gnss_status = '미사용 (정상)'
                self.log('GNSS: 미사용 — TCP 및 추진기 제어는 계속 동작')
                return True
            if not self._active:
                self.gnss_status = '연결 대기'
                return False
            try:
                port = self._open_serial(port_name, baud, gnss=True)
            except (OSError, ValueError, ImportError, Exception) as exc:
                self.gnss_status = '포트 연결 실패'
                self.log(f'GNSS {port_name} ({baud}) unavailable: {exc}; TCP/제어 계속 운용')
                return False
            self.ports['gnss'] = port
            self._gnss_stop = threading.Event()
            self.gnss_status = f'{port_name} 수신 대기'
            self._gnss_reader = threading.Thread(target=self._read_gnss,
                                                  args=(port, self._gnss_stop, mode),
                                                  name='GNSSReader', daemon=True)
            self._gnss_reader.start()
            self.log(f'GNSS {port_name} ({baud}) connected')
            return True

    def _read_gnss(self, port, stop_token, source_mode):
        """Parse legacy INS/RMC and fan out untouched COM5 NMEA lines.

        Serial.readline() with timeout can return incomplete fragments. Keep
        them until LF to avoid sending broken NMEA to HYPACK. Never append,
        remove or recompute the original checksum / CRLF bytes.
        """
        pending = bytearray()
        try:
            while not (self.stop.is_set() or stop_token.is_set()):
                try:
                    piece = port.readline()
                    if not piece:
                        continue
                    pending.extend(piece)
                    if len(pending) > 8192:
                        # Serial noise or unexpected binary mode: bounded memory.
                        pending.clear()
                        continue
                    while b'\n' in pending:
                        end = pending.index(10) + 1
                        raw = bytes(pending[:end]); del pending[:end]
                        if not raw.strip():
                            continue
                        if source_mode == 'ins':
                            # Fanout errors must never kill INS / TCP / motors.
                            try:
                                self.on_gnss_raw(raw)
                            except Exception as exc:
                                self.log(f'HYPACK UDP callback error: {exc}')
                        line = raw.decode('ascii', errors='replace').strip()
                        if source_mode == 'gps' and not _is_rmc_sentence(line):
                            continue
                        self.on_gnss(line)  # Existing v3.2 RMC/VNINS parser only.
                        self.gnss_status = f'{GNSS_PROFILES[source_mode][0]} 수신 중'
                except Exception as exc:
                    if not (self.stop.is_set() or stop_token.is_set()):
                        self.gnss_status = '수신 오류'
                        self.log(f'GNSS serial read error: {exc}; TCP/제어 계속 운용')
                    break
        finally:
            # Do not clear a newer GNSS device after an in-place source swap.
            if self.ports.get('gnss') is port and not stop_token.is_set():
                self.ports.pop('gnss', None)
                try:
                    port.close()
                except Exception:
                    pass

    def _measure_can(self, method, *args):
        diag = self.can_diagnostics
        if diag is not None:
            try:
                getattr(diag.meter, method)(*args)
            except Exception as exc:
                self.can_diagnostics = None
                diag.stop.set()
                self.log(f'CAN diagnostics disabled (control unchanged): {exc}')

    def _read_motor(self):
        """Keep SAC4 feedback alive even if optional battery decoding fails.

        The command writer and feedback reader share COM3 as in v3. No wire
        protocol change. Warnings distinguish no bytes from unmatched frames.
        """
        port = self.ports.get('motor')
        if port is None:
            self.log('SAC4: COM3 not open; feedback unavailable')
            return
        try:
            parser = MotorParser()
        except Exception as exc:
            # Recovery ensures an optional scaling setting cannot kill RPM/V.
            self.log(f'SAC4 battery scale ignored: {exc}; use default scale')
            try:
                parser = MotorParser(battery_a_per_count=0.01875,
                                     battery_zero_raw=32767)
            except Exception as exc2:
                self.motor_rx_error = str(exc2)
                self.log(f'SAC4 parser failed: {exc2}')
                return
        last_warning = time.monotonic()
        announced = False
        first_bytes = None
        while not self.stop.is_set():
            try:
                chunk = port.read(max(1, min(2048, port.in_waiting)))
            except Exception as exc:
                if not self.stop.is_set():
                    self.motor_rx_error = str(exc)
                    self._measure_can('read_error', exc)
                    self.log(f'SAC4 COM3 read failed: {exc}')
                break
            now = time.monotonic()
            if chunk:
                self.motor_rx_bytes += len(chunk)
                self._measure_can('rx', chunk)
                if first_bytes is None:
                    first_bytes = chunk[:24]
                try:
                    states = parser.feed(chunk)
                except Exception as exc:
                    # Do not permanently kill the motor reader on one bad frame.
                    self.log(f'SAC4 frame parse error: {exc}')
                    parser.data.clear()
                    states = []
                if states:
                    self.motor_rx_frames += len(states)
                    self.motor_last_frame_at = now
                    if not announced:
                        self.log(f'SAC4 COM3 feedback OK (first valid frame, {self.motor_rx_bytes} bytes received)')
                        announced = True
                    for state in states:
                        try:
                            self.on_motor(state)
                        except Exception as exc:
                            self.log(f'SAC4 telemetry callback failed: {exc}')
            # Throttled warnings; never flood GUI log or slow command writing.
            if now - last_warning >= 5.0:
                if self.motor_rx_bytes == 0:
                    self.log('SAC4 COM3: no response bytes yet. Check COM3, driver power and reply routing.')
                elif self.motor_rx_frames == 0:
                    self.log('SAC4 COM3: bytes arrived but 0 valid 27-byte feedback frames; '
                             f'first bytes={first_bytes.hex(" ") if first_bytes else "--"}')
                elif self.motor_last_frame_at is not None and now - self.motor_last_frame_at > 5:
                    self.log(f'SAC4 COM3: feedback stale for {now - self.motor_last_frame_at:.1f}s; '
                             'check serial read path')
                last_warning = now

    def _check_motor(self, data):
        try:
            return validated_frames(data)
        except ValueError as exc:
            self._measure_can('guard_event', 'tx_validation_rejects', exc)
            self.log(f'CAN TX validation rejected group: {exc}')
            return None

    def submit_motor(self, data, on_done):
        """Accept one normal group without blocking TCP; no FIFO or catch-up."""
        frames = self._check_motor(data)
        if frames is None:
            return False
        with self._tx_state:
            if self.stop.is_set() or self._tx_fault:
                return False
            if self._tx_busy:
                self._measure_can('guard_event', 'tx_busy_drops')
                return False
            cancel = threading.Event()
            self._tx_cancel = cancel
            self._tx_busy = True
            self._tx_job = (frames, cancel, on_done)
            if self._tx_worker is None:
                self._tx_worker = threading.Thread(target=self._motor_writer,
                                                   name='CANPacedWriter', daemon=True)
                self._tx_worker.start()
            self._tx_ready.set()
        return True

    def cancel_motor(self):
        with self._tx_state:
            if self._tx_cancel is not None:
                self._tx_cancel.set()

    def _motor_writer(self):
        while True:
            self._tx_ready.wait()
            with self._tx_state:
                job = self._tx_job
                self._tx_job = None
                self._tx_ready.clear()
            if job is not None:
                frames, cancel, done = job
                try:
                    # Complete callback before an urgent group can update the GUI.
                    with self.locks['motor']:
                        ok = self._write_motor_frames(frames, cancel)
                        if ok and not cancel.is_set():
                            done()
                except Exception as exc:
                    self.log(f'CAN paced worker error: {exc}')
                finally:
                    with self._tx_state:
                        self._tx_busy = False
                        self._tx_cancel = None
            if self.stop.is_set():
                break

    def _write_motor_frames(self, frames, cancel=None):
        """Called with motor lock. Gap is measured after each write returns.

        No claim that host timing equals physical CAN timing. Never enqueue
        another frame after an uncertain write; the adapter parser may contain
        a partial record. Recovery requires a verified external reset.
        """
        if self._tx_fault:
            return False
        port = self.ports.get('motor')
        if port is None or not port.is_open:
            self._measure_can('tx', b''.join(frames), 0, 'port not connected')
            self.log('motor NOT CONNECTED; output rejected')
            return False
        for frame in frames:
            if cancel is not None and cancel.is_set():
                self._measure_can('guard_event', 'tx_cancelled_groups')
                return False
            if self._tx_last_end is not None:
                # Recheck monotonic time after wakeup; no catch-up bursts.
                while True:
                    delay = CAN_FRAME_GAP - (time.monotonic() - self._tx_last_end)
                    if delay <= 0:
                        break
                    if cancel is not None:
                        if cancel.wait(delay):
                            self._measure_can('guard_event', 'tx_cancelled_groups')
                            return False
                    else:
                        time.sleep(delay)
            if cancel is not None and cancel.is_set():
                self._measure_can('guard_event', 'tx_cancelled_groups')
                return False
            written = None
            try:
                written = port.write(frame)
                self._tx_last_end = time.monotonic()
                if written != len(frame):
                    raise OSError('incomplete serial write')
                self._measure_can('tx', frame, written)
            except Exception as exc:
                self._tx_last_end = time.monotonic()
                self._tx_fault = True
                self._measure_can('tx', frame, written, exc)
                self._measure_can('guard_event', 'tx_boundary_faults', exc)
                self.log(f'CAN TX INHIBITED: uncertain serial write ({exc}); '
                         'stop using independent safety procedure; verify uCAN reset before restart')
                return False
        return True

    def write(self, device: str, data: bytes, required=False) -> bool:
        if device == 'motor':
            frames = self._check_motor(data)
            if frames is None:
                return False
            # Urgent neutral/ESC path: discard remaining ordinary frames.
            self.cancel_motor()
            with self.locks['motor']:
                return self._write_motor_frames(frames)
        port = self.ports.get(device)
        if port is None or not port.is_open:
            if required:
                self.log(f'{device} NOT CONNECTED; output rejected')
            return False
        try:
            with self.locks[device]:
                if port.write(data) != len(data):
                    raise OSError('incomplete serial write')
            return True
        except Exception as exc:
            self.log(f'{device} serial write failed: {exc}')
            return False

    def close(self):
        self.stop.set()
        self.cancel_motor()
        self._tx_ready.set()
        if self._tx_worker is not None:
            self._tx_worker.join(timeout=1.0)
        self._gnss_stop.set()
        for port in list(self.ports.values()):
            try:
                port.close()
            except Exception:
                pass
        if self._gnss_reader is not None and self._gnss_reader.is_alive():
            self._gnss_reader.join(timeout=1.0)
        for t in self.reader_threads:
            t.join(timeout=.5)
        if self.can_diagnostics is not None:
            self.can_diagnostics.close()
            self.can_diagnostics = None
        self.ports.clear()
        if self._tx_worker is not None and not self._tx_worker.is_alive():
            self._tx_worker = None
        self._active = False
        self.gnss_status = '연결 종료'


def _is_rmc_sentence(line):
    label = line.partition(',')[0].strip().upper()
    return len(label) == 6 and label.startswith('$') and label[3:] == 'RMC'
