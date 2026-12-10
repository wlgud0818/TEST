"""USV-side TCP listener and hardware command owner (not the operator GUI)."""
from __future__ import annotations
import socket
import threading
import time
from dataclasses import dataclass, field
from protocol import Command, CommandFramer, encode_status, encode_precise_position
from hardware import SerialHub, MotorState, NEUTRAL, mix, thruster_frames, esc_frames, GNSS_PROFILES
from sensors import Navigation, update_nav
from hypack_udp import NMEAUdpForwarder


@dataclass
class Snapshot:
    nav: Navigation = field(default_factory=Navigation)
    motor: MotorState = field(default_factory=MotorState)
    thrust: tuple[int, int, int, int] = (NEUTRAL,)*4
    thrust_limit: int = 3600
    relay: bool = False
    esc: bool = False
    winch: bool = False
    last_command: float = 0.
    connected: bool = False
    wp_active: bool = False


class Receiver:
    def __init__(self, host='192.168.1.1', port=1001, ports=None, log=None, on_update=None,
                 watchdog_seconds=1.0, hub=None, gnss_mode="ins",
                 hypack_udp_host='127.0.0.1', hypack_udp_port=50000,
                 hypack_udp_enabled=True):
        if gnss_mode not in GNSS_PROFILES:
            raise ValueError(f"unknown GNSS mode: {gnss_mode}")
        self.gnss_mode = gnss_mode
        self.last_ins_at = None
        self.last_rmc_at = None
        self.host, self.port = host, int(port)
        self.log = log or (lambda x: None)
        self.on_update = on_update or (lambda x: None)
        self.snapshot = Snapshot()
        self.lock = threading.RLock()
        self.stop_event = threading.Event()
        self.server = None
        self.client = None
        self.watchdog_seconds = watchdog_seconds
        self.hypack_udp = NMEAUdpForwarder(hypack_udp_host, hypack_udp_port,
                                             hypack_udp_enabled)
        self.hub = hub if hub is not None else SerialHub(
            ports, self._gnss, self._motor, self.log, gnss_mode=gnss_mode,
            on_gnss_raw=self._gnss_raw)
        self.thread = None

    def _gnss_raw(self, raw: bytes):
        """COM5-only raw NMEA fanout; no GPHDT parsing or conversion."""
        if self.gnss_mode == 'ins':
            self.hypack_udp.forward(raw)

    def set_hypack_udp_enabled(self, enabled: bool):
        self.hypack_udp.set_enabled(enabled)
        self.on_update('hypack')

    def _gnss(self, line):
        with self.lock:
            mode = self.gnss_mode
            if mode == 'none':
                return
            accepted = update_nav(self.snapshot.nav, line, allow_ins=(mode == 'ins'))
        if accepted:
            if line.strip().upper().startswith(('$GPRMC', '$GNRMC', '$GARMC')):
                with self.lock:
                    self.last_rmc_at = time.monotonic()
            if mode == 'ins' and line.strip().upper().startswith('$VNINS'):
                with self.lock:
                    self.last_ins_at = time.monotonic()
            self.on_update('nav')

    def set_gnss_mode(self, mode: str) -> bool:
        """Change navigation source without disrupting the TCP or motor path."""
        if mode not in GNSS_PROFILES:
            raise ValueError(f"unknown GNSS mode: {mode}")
        # Clear stale coordinates/attitude even if the requested port is absent.
        with self.lock:
            self.gnss_mode = mode
            self.snapshot.nav = Navigation()
            self.last_ins_at = None
            self.last_rmc_at = None
        success = self.hub.set_gnss_mode(mode) if hasattr(self.hub, 'set_gnss_mode') else (mode == 'none')
        self.on_update('nav')
        self.on_update('gnss')
        return success

    def _motor(self, reading):
        with self.lock:
            self.snapshot.motor = reading
        self.on_update('motor')

    def start(self, open_hardware=True):
        if self.thread is not None: return
        if open_hardware: self.hub.open()
        self.stop_event.clear()
        self.thread = threading.Thread(target=self._serve, daemon=True)
        self.thread.start()

    def set_relay(self, enabled):
        if self._toggle('relay', bool(enabled)):
            with self.lock: self.snapshot.relay = bool(enabled)
            self.on_update('relay')
            return True
        return False

    def set_esc(self, enabled):
        if self.hub.write('motor', esc_frames(bool(enabled)), required=True):
            with self.lock: self.snapshot.esc = bool(enabled)
            self.on_update('esc')
            return True
        return False

    def set_winch(self, enabled):
        # Local UI auxiliary only: original C# winch checkbox has no wire field.
        if self.hub.write('winch', b'n' if enabled else b'd', required=True):
            with self.lock: self.snapshot.winch = enabled
            self.on_update('winch')
            return True
        return False

    def _toggle(self, device, enable):
        return self.hub.write(device, b'n' if enable else b'd', required=True)

    def _apply_switches(self, cmd):
        with self.lock:
            old_relay, old_esc = self.snapshot.relay, self.snapshot.esc
        # The C# checkBox.CheckedChanged only wrote on transitions.
        if cmd.relay != old_relay:
            if self._toggle('relay', cmd.relay):
                with self.lock: self.snapshot.relay = cmd.relay
        if cmd.esc != old_esc:
            if self.hub.write('motor', esc_frames(cmd.esc), required=True):
                with self.lock: self.snapshot.esc = cmd.esc

    def _thrust(self, values):
        if self.hub.write('motor', thruster_frames(values), required=True):
            with self.lock: self.snapshot.thrust = values
            self.on_update('thrust')
            return True
        return False

    def neutral(self):
        self._thrust((NEUTRAL,)*4)

    def apply(self, cmd: Command):
        if cmd.mode == 0:
            with self.lock: self.snapshot.wp_active = False
            self.neutral()
            with self.lock: self.snapshot.last_command = time.monotonic()
            return
        if cmd.mode != 1:
            return
        if cmd.wp_active:
            # Independent USV-side sensor interlock; TCP may be live while GNSS
            # is absent. Do not allow a remote stale command to move motors.
            with self.lock:
                nav = self.snapshot.nav
                safe = (self.gnss_mode == 'ins' and nav.has_rmc and nav.has_ins and
                        nav.valid == ord('A') and self.last_ins_at is not None and
                        self.last_rmc_at is not None and
                        time.monotonic()-self.last_ins_at < 1.0 and
                        time.monotonic()-self.last_rmc_at < 1.0)
            if not safe:
                self.neutral()
                with self.lock:
                    self.snapshot.wp_active = False
                    self.snapshot.last_command = time.monotonic()
                self.on_update('command')
                return
        self._apply_switches(cmd)
        with self.lock: self.snapshot.wp_active = cmd.wp_active
        target = mix(cmd.surge, cmd.sway, cmd.yaw_rate, cmd.limit)
        self._thrust(target)
        with self.lock: self.snapshot.thrust_limit = min(32767, abs(int(cmd.limit)))
        with self.lock: self.snapshot.last_command = time.monotonic()
        self.on_update('command')

    def telemetry(self):
        with self.lock:
            nav, motor = self.snapshot.nav, self.snapshot.motor
            # B1 format stays 55 bytes. NaN means INS heading unavailable,
            # not a true measured yaw of 0°. Auto heading-hold must fail open.
            valid_ins = (self.gnss_mode == 'ins' and nav.has_ins
                         and self.last_ins_at is not None
                         and time.monotonic() - self.last_ins_at <= 2.0)
            yaw = nav.yaw if valid_ins else float('nan')
            return encode_status(nav.latitude, nav.longitude, nav.speed, yaw, nav.pitch, nav.roll,
                                 motor.rpm, motor.voltage, motor.current, motor.controller_temp,
                                 motor.battery_current if motor.battery_current is not None else 0.0, nav.valid, 0)

    def precise_telemetry(self) -> bytes:
        """Optional B2; independent of existing 55-byte B1, no INS yaw conversion."""
        with self.lock:
            nav = self.snapshot.nav
            fresh = (self.gnss_mode=='ins' and nav.has_rmc and nav.valid==ord('A')
                     and self.last_rmc_at is not None
                     and time.monotonic()-self.last_rmc_at < 1.0)
            if not fresh:
                return b''
            try:
                return encode_precise_position(nav.latitude, nav.longitude,
                                               nav.speed, nav.valid)
            except (ValueError, OverflowError):
                # A broken GNSS sentence must never break the TCP/motor loop.
                return b'' 

    def _serve(self):
        while not self.stop_event.is_set():
            try:
                with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as srv:
                    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                    srv.bind((self.host, self.port))
                    srv.listen(1)
                    srv.settimeout(.5)
                    self.server = srv
                    self.log(f'TCP listen {self.host}:{srv.getsockname()[1]}')
                    while not self.stop_event.is_set():
                        try: sock, peer = srv.accept()
                        except socket.timeout: continue
                        except OSError: break
                        self._session(sock, peer)
            except OSError as exc:
                self.log(f'TCP binding error: {exc}; retrying')
                self.stop_event.wait(2)
            finally:
                self.server = None

    def _session(self, sock, peer):
        self.client = sock
        with self.lock:
            self.snapshot.connected = True
            self.snapshot.last_command = time.monotonic()
        self.log(f'Client connected {peer}')
        self.on_update('connection')
        framer = CommandFramer()
        try:
            sock.settimeout(.2)
            while not self.stop_event.is_set():
                try: data = sock.recv(4096)
                except socket.timeout:
                    with self.lock: since = time.monotonic() - self.snapshot.last_command
                    if since > self.watchdog_seconds:
                        # C# had no watchdog; this prevents stale sustained thrust.
                        with self.lock: self.snapshot.last_command = time.monotonic()
                        self.log('Watchdog: neutral thrust (missing commands)')
                        self.neutral()
                        with self.lock: self.snapshot.wp_active = False
                    continue
                if not data: break
                for cmd in framer.feed(data):
                    self.apply(cmd)
                    sock.sendall(self.telemetry() + self.precise_telemetry())  # B1 unchanged + optional B2
        except (OSError, ConnectionError) as exc:
            self.log(f'TCP session ended: {exc}')
        finally:
            try: sock.close()
            except OSError: pass
            self.client = None
            self.neutral()
            with self.lock:
                self.snapshot.wp_active = False
                self.snapshot.connected = False
            self.log('TCP disconnected; thrust neutral')
            self.on_update('connection')

    def close(self):
        self.stop_event.set()
        for sock in (self.client, self.server):
            if sock:
                try: sock.close()
                except OSError: pass
        self.neutral()
        self.hub.close()
        self.hypack_udp.close()
        if self.thread:
            self.thread.join(timeout=1.5)
            self.thread = None
