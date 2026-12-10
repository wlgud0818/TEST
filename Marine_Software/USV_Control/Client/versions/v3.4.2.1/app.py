"""Compact USV Manual receiver UI, matching operator GUI's navy/white palette.

GNSS selection is independent of TCP and the motor/auxiliary serial devices.
The working 47-byte command and 55-byte telemetry protocols are unchanged.
"""
from __future__ import annotations
import os
import queue
import time
import tkinter as tk
from tkinter import ttk

from hardware import NEUTRAL, thrust_percent
from service import Receiver

NAVY = '#101f33'
BG = '#f1f5f9'
WHITE = '#ffffff'
TEXT = '#14263e'
DIM = '#64748b'
BORDER = '#d9e2ed'
BLUE = '#2563eb'
TEAL = '#0f766e'
TEAL_PALE = '#d1fae5'
AMBER = '#c2410c'
AMBER_PALE = '#ffedd5'
RED = '#b91c1c'
GRAY_BAR = '#e2e8f0'
FONT = '맑은 고딕'

GNSS_OPTIONS = {
    'INS  |  COM5 · 115200': 'ins',
    'GPS  |  COM10 · 4800': 'gps',
    '미사용  |  GNSS 없음': 'none',
}


def label(parent, text='', size=10, *, color=TEXT, bg=WHITE, bold=False, **kw):
    return tk.Label(parent, text=text, fg=color, bg=bg,
                    font=(FONT, size, 'bold' if bold else 'normal'), **kw)


def small_button(parent, title, command, *, blue=False):
    return tk.Button(parent, text=title, command=command,
                     bg=BLUE if blue else '#e9eef5', fg=WHITE if blue else TEXT,
                     activebackground='#dbeafe', activeforeground=TEXT,
                     relief='flat', bd=0, padx=10, pady=5, cursor='hand2',
                     font=(FONT, 9, 'bold'))


class ThrustGauge(tk.Canvas):
    """Compact bipolar bar. Zero centered, -100% left, +100% right.

    Value shows command relative to *current received speed limit*;
    it is not measured output nor rated motor power.
    """
    def __init__(self, parent, name):
        super().__init__(parent, bg=WHITE, highlightthickness=0,
                         bd=0, height=77)
        self.name = name
        self.percent = 0.0
        self.raw = NEUTRAL
        self.bind('<Configure>', lambda _: self.draw())

    def set_value(self, pct, raw):
        pct = max(-100., min(100., float(pct)))
        raw = int(raw)
        if self.percent != pct or self.raw != raw:
            self.percent, self.raw = pct, raw
            self.draw()

    def draw(self):
        w = max(self.winfo_width(), 180)
        self.delete('all')
        self.create_text(11, 17, text=self.name, font=(FONT, 10, 'bold'),
                         fill=TEXT, anchor='w')
        pct_color = TEAL if self.percent > 0 else AMBER if self.percent < 0 else DIM
        self.create_text(w-11, 17, text=f'{self.percent:+.0f}%',
                         font=(FONT, 10, 'bold'), fill=pct_color, anchor='e')
        x0, x1 = 17, w-17
        center = (x0+x1)/2
        top, bottom = 30, 42
        self.create_rectangle(x0, top, x1, bottom, outline='', fill=GRAY_BAR)
        dx = (x1-x0)/2 * self.percent/100
        if dx >= 0:
            self.create_rectangle(center, top, center+dx, bottom, fill=TEAL, outline='')
        else:
            self.create_rectangle(center+dx, top, center, bottom, fill='#e27a36', outline='')
        self.create_line(center, top-4, center, bottom+4, fill=NAVY, width=2)
        self.create_text(x0, 54, text='-100', font=(FONT, 8), fill=DIM, anchor='w')
        self.create_text(center, 54, text='0', font=(FONT, 8, 'bold'), fill=DIM)
        self.create_text(x1, 54, text='+100', font=(FONT, 8), fill=DIM, anchor='e')
        self.create_text(w-12, 69, text=f'CMD  {self.raw}',
                         font=(FONT, 8), fill=DIM, anchor='e')


class Application:
    def __init__(self, start_hardware=True, receiver=None):
        self.root = tk.Tk()
        self.root.title('USV | NAVIGATION MANUAL RECEIVER v3.4.2.1')
        self.root.geometry('1050x790')
        self.root.minsize(920, 790)
        self.root.configure(bg=BG)
        self.root.protocol('WM_DELETE_WINDOW', self.close)
        self.events = queue.Queue(maxsize=1000)
        self.status_values = {}
        self.toggle_vars = {}
        self.setting_flags = False
        self._closing = False
        self._style()
        self.build_ui()
        self.receiver = receiver or Receiver(
            host=os.environ.get('USV_BIND_IP', '192.168.1.1'),
            port=int(os.environ.get('USV_BIND_PORT', '1001')),
            ports={'motor':'COM3', 'winch':'COM4', 'relay':'COM8'},
            gnss_mode='ins',
            hypack_udp_host=os.environ.get('HYPACK_UDP_HOST', '127.0.0.1'),
            hypack_udp_port=int(os.environ.get('HYPACK_UDP_PORT', '50000')),
            log=lambda s: self.push(('log', s)),
            on_update=lambda kind: self.push(('update', kind)))
        if hasattr(self.receiver, 'hypack_udp'):
            self.hypack_enabled.set(self.receiver.hypack_udp.status()['enabled'])
        if start_hardware:
            self.receiver.start()
        self.refresh()
        self._after_id = self.root.after(150, self.update)

    def _load_brand_photo(self):
        from pathlib import Path
        import sys
        base = Path(getattr(sys, '_MEIPASS', Path(__file__).resolve().parent))
        return tk.PhotoImage(master=self.root, file=str(base / 'assets' / 'kiost_header.png'))

    def _style(self):
        style = ttk.Style(self.root)
        style.theme_use('clam')
        style.configure('Source.TCombobox', font=(FONT, 10), padding=5,
                        fieldbackground=WHITE, background=WHITE, foreground=TEXT,
                        selectbackground=WHITE, selectforeground=TEXT)
        style.map('Source.TCombobox', fieldbackground=[('readonly', WHITE)],
                  selectbackground=[('readonly', WHITE)],
                  selectforeground=[('readonly', TEXT)])
        style.configure('Control.TCheckbutton', background=WHITE, foreground=TEXT,
                        font=(FONT, 10), padding=3)
        style.map('Control.TCheckbutton', background=[('active', WHITE)],
                  foreground=[('active', TEXT)])

    def card(self, parent, title, subtitle=''):
        frame = tk.Frame(parent, bg=WHITE, highlightbackground=BORDER,
                         highlightthickness=1)
        header = tk.Frame(frame, bg=WHITE)
        header.pack(fill='x', padx=13, pady=(9, 5))
        label(header, title, 11, bold=True).pack(side='left')
        if subtitle:
            label(header, subtitle, 8, color=DIM).pack(side='right')
        return frame

    def cell(self, parent, key, title, unit=''):
        cell = tk.Frame(parent, bg='#f7f9fc', padx=9, pady=3)
        label(cell, title, 8, color=DIM, bg='#f7f9fc').pack(anchor='w')
        val = label(cell, '--', 11, bg='#f7f9fc', bold=True, anchor='w')
        val.pack(anchor='w')
        self.status_values[key] = val
        return cell

    def build_ui(self):
        # Header — same navy as operator program; compact, not ornamental.
        head = tk.Frame(self.root, bg=NAVY, padx=17, pady=10)
        head.pack(fill='x')
        self._brand_photo = self._load_brand_photo()
        tk.Label(head, image=self._brand_photo, bg=WHITE, bd=0).pack(side='left', padx=(0, 12))
        label(head, 'USV  |  NAVIGATION', 17, color=WHITE,
              bg=NAVY, bold=True).pack(side='left')
        self.wp_label = label(head, 'MANUAL RECEIVER', 10, color='#c4d1e2',
              bg=NAVY)
        self.wp_label.pack(side='left', padx=15)
        self.conn_label = label(head, '● TCP 대기', 10, color='#fca5a5',
                                bg=NAVY, bold=True)
        self.conn_label.pack(side='right')

        strip = tk.Frame(self.root, bg=WHITE, padx=17, pady=8,
                         highlightthickness=1, highlightbackground=BORDER)
        strip.pack(fill='x')
        label(strip, '장치 연결', 9, bold=True).pack(side='left', padx=(0, 17))
        for caption in ('THRUSTER  COM3 / 115200', 'WINCH  COM4 / 9600',
                        'RELAY  COM8 / 9600'):
            label(strip, caption, 9, color=DIM).pack(side='left', padx=(0, 21))
        self.binding_label = label(strip, 'TCP 192.168.1.1:1001', 9, color=DIM)
        self.binding_label.pack(side='right')

        main = tk.Frame(self.root, bg=BG, padx=12, pady=10)
        main.pack(fill='both', expand=True)
        main.grid_columnconfigure(0, weight=4, minsize=360)
        main.grid_columnconfigure(1, weight=6, minsize=515)
        main.grid_rowconfigure(0, weight=1)
        left = tk.Frame(main, bg=BG)
        left.grid(row=0, column=0, sticky='nsew', padx=(0, 6))
        right = tk.Frame(main, bg=BG)
        right.grid(row=0, column=1, sticky='nsew', padx=(6, 0))

        # GNSS selection is always available, even with no serial sensor.
        gnss = self.card(left, 'GNSS / INS', '실시간 소스 선택')
        gnss.pack(fill='x', pady=(0, 9))
        select = tk.Frame(gnss, bg=WHITE)
        select.pack(fill='x', padx=12, pady=(2, 6))
        self.gnss_value = tk.StringVar(value=next(iter(GNSS_OPTIONS)))
        self.gnss_combo = ttk.Combobox(select, textvariable=self.gnss_value,
                                       values=list(GNSS_OPTIONS),
                                       state='readonly', width=24,
                                       style='Source.TCombobox')
        self.gnss_combo.pack(side='left', fill='x', expand=True)
        self.gnss_combo.bind('<<ComboboxSelected>>', self.change_gnss)
        small_button(select, '재연결', self.change_gnss).pack(side='left', padx=(8, 0))
        self.gnss_status = label(gnss, '● 장치 확인 중', 9, color=DIM, anchor='w')
        self.gnss_status.pack(fill='x', padx=13, pady=(1, 6))
        # Lightweight status row; does not start another COM reader or thread.
        udp_row = tk.Frame(gnss, bg=WHITE)
        udp_row.pack(fill='x', padx=12, pady=(0, 6))
        self.hypack_enabled = tk.BooleanVar(value=True)
        ttk.Checkbutton(udp_row, text='HYPACK UDP 공유',
                        variable=self.hypack_enabled,
                        command=self.change_hypack,
                        style='Control.TCheckbutton').pack(side='left')
        self.hypack_status = label(udp_row, '127.0.0.1:50000  ·  대기',
                                   8, color=DIM, anchor='e')
        self.hypack_status.pack(side='right')

        gdata = tk.Frame(gnss, bg=WHITE)
        gdata.pack(fill='x', padx=9, pady=(0, 10))
        for i, (name, key) in enumerate((
                ('위도', 'lat'), ('경도', 'lon'), ('속력 (kn)', 'speed'),
                ('Yaw', 'yaw'), ('Pitch', 'pitch'), ('Roll', 'roll'))):
            self.cell(gdata, key, name).grid(row=i//2, column=i%2,
                                             sticky='ew', padx=3, pady=2)
        gdata.grid_columnconfigure(0, weight=1)
        gdata.grid_columnconfigure(1, weight=1)

        telemetry = self.card(left, 'THRUSTER TELEMETRY', 'Piktronik SAC4 / COM3')
        telemetry.pack(fill='x', pady=(0, 9))
        # Reuse the subtitle slot (no extra UI height).
        self.motor_rx_label = telemetry.winfo_children()[0].winfo_children()[-1]
        tm = tk.Frame(telemetry, bg=WHITE)
        tm.pack(fill='x', padx=9, pady=(0, 10))
        for i, (name, key) in enumerate((
                ('RPM', 'rpm'), ('전압', 'voltage'), ('전류', 'current'),
                ('모터 온도', 'motor_temp'), ('제어기 온도', 'controller_temp'),
                ('배터리 전류', 'batt'), ('상태', 'status'), ('AD 입력', 'ad'))):
            self.cell(tm, key, name).grid(row=i//2, column=i%2,
                                          sticky='ew', padx=3, pady=2)
        tm.grid_columnconfigure(0, weight=1)
        tm.grid_columnconfigure(1, weight=1)

        thruster = self.card(right, 'THRUSTER OUTPUT',
                             '명령값 / Speed Limit 기준 ±100%')
        thruster.pack(fill='x', pady=(0, 9))
        tilearea = tk.Frame(thruster, bg=WHITE)
        tilearea.pack(fill='x', padx=10, pady=(0, 4))
        tilearea.grid_columnconfigure(0, weight=1, uniform='thruster')
        tilearea.grid_columnconfigure(1, weight=1, uniform='thruster')
        label(tilearea, '▲   선수  /  BOW', 9, color=TEAL, bold=True).grid(
            row=0, column=0, columnspan=2, pady=(0, 2))
        self.gauges = {}
        layout = (
            (1, 1, 0, 'TH1  ·  선수 좌현'),
            (4, 1, 1, 'TH4  ·  선수 우현'),
            (3, 3, 0, 'TH3  ·  선미 좌현'),
            (2, 3, 1, 'TH2  ·  선미 우현'),
        )
        label(tilearea, '▼   선미  /  STERN', 9, color=DIM, bold=True).grid(
            row=2, column=0, columnspan=2, pady=(5, 3))
        for channel, r, c, name in layout:
            frame = tk.Frame(tilearea, bg=WHITE, highlightbackground=BORDER,
                             highlightthickness=1)
            frame.grid(row=r, column=c, sticky='ew', padx=4, pady=3)
            gauge = ThrustGauge(frame, name)
            gauge.pack(fill='x')
            self.gauges[channel] = gauge
        self.thrust_info = label(thruster,
                                 'NEUTRAL 32767   ·   LIMIT 2000',
                                 8, color=DIM)
        self.thrust_info.pack(fill='x', padx=13, pady=(4, 10))

        # Compact single-row auxiliaries: reclaim the right column for live events.
        aux = tk.Frame(right, bg=WHITE, highlightbackground=BORDER,
                       highlightthickness=1)
        aux.pack(fill='x', pady=(0, 7))
        label(aux, 'AUX', 10, bold=True).pack(side='left', padx=(12, 13), pady=7)
        label(aux, '│', 10, color=BORDER).pack(side='left', padx=(0, 10))
        for key, title in (('relay', 'Relay'), ('esc', 'ESC'), ('winch', 'Winch')):
            v = tk.BooleanVar(value=False)
            self.toggle_vars[key] = v
            ttk.Checkbutton(aux, text=title, variable=v,
                            style='Control.TCheckbutton',
                            command=lambda k=key: self.local_toggle(k)).pack(
                                side='left', padx=(0, 16), pady=4)

        events = self.card(right, 'EVENT LOG', '최근 통신 / 장치 이벤트  ·  확장 보기')
        events.pack(fill='both', expand=True)
        self.log_widget = tk.Text(events, height=12, wrap='word', state='disabled',
                                  bg='#f7f9fc', fg=TEXT, relief='flat', bd=0,
                                  font=('Consolas', 9), padx=8, pady=6)
        self.log_widget.pack(fill='both', expand=True, padx=12, pady=(2, 11))

    def push(self, item):
        try:
            self.events.put_nowait(item)
        except queue.Full:
            pass

    def change_gnss(self, _event=None):
        if self._closing or not hasattr(self, 'receiver'):
            return
        mode = GNSS_OPTIONS[self.gnss_value.get()]
        success = self.receiver.set_gnss_mode(mode)
        self.log(('GNSS 미사용' if mode == 'none' else
                  f'GNSS {mode.upper()} 연결 변경 ' + ('성공' if success else '실패 (제어는 계속 동작)')))
        self.refresh()

    def change_hypack(self):
        if self._closing or not hasattr(self, 'receiver'):
            return
        enabled = self.hypack_enabled.get()
        self.receiver.set_hypack_udp_enabled(enabled)
        self.log('HYPACK UDP 공유 ' + ('사용' if enabled else '중지'))
        self.refresh()

    def local_toggle(self, key):
        if self.setting_flags or not hasattr(self, 'receiver'):
            return
        value = self.toggle_vars[key].get()
        function = {'relay': self.receiver.set_relay,
                    'esc': self.receiver.set_esc,
                    'winch': self.receiver.set_winch}[key]
        if not function(value):
            self.log(f'{key.upper()}: 시리얼 포트 사용 불가, 명령 거절')
            self.refresh()

    def refresh(self):
        with self.receiver.lock:
            s = self.receiver.snapshot
            n, m = s.nav, s.motor
            mode = self.receiver.gnss_mode
            position_ok = n.has_rmc and n.valid == ord('A') and mode != 'none'
            attitude_ok = mode == 'ins' and n.has_ins
            data = {
                'lat': f'{n.latitude:.7f}°' if position_ok else '--',
                'lon': f'{n.longitude:.7f}°' if position_ok else '--',
                'speed': f'{n.speed:.3f} kn' if position_ok else '--',
                'yaw': f'{n.yaw:.3f}°' if attitude_ok else '--',
                'pitch': f'{n.pitch:.3f}°' if attitude_ok else '--',
                'roll': f'{n.roll:.3f}°' if attitude_ok else '--',
                'rpm': f'{m.rpm:.3f}' if m.has_motor_feedback else '--',
                'voltage': f'{m.voltage:.3f} V' if m.has_motor_feedback else '--',
                'current': f'{m.current:.3f} A' if m.has_motor_feedback else '--',
                'motor_temp': f'{m.motor_temp:.3f} °C' if m.has_aux_feedback else '--',
                'controller_temp': f'{m.controller_temp:.3f} °C' if m.has_aux_feedback else '--',
                'batt': (f'{m.battery_current:+.3f} A'
                         if m.battery_current is not None else '--'),
                'status': str(m.status) if m.has_motor_feedback else '--',
                'ad': str(m.ad_input) if m.has_aux_feedback else '--',
            }
            connected = s.connected
            wp_active = getattr(s, 'wp_active', False)
            toggles = (s.relay, s.esc, s.winch)
            values = tuple(s.thrust)
            speed_limit = s.thrust_limit
        for key, value in data.items():
            self.status_values[key].config(text=value)
        hub = self.receiver.hub
        last_motor_at = getattr(hub, 'motor_last_frame_at', None)
        frame_count = getattr(hub, 'motor_rx_frames', 0)
        byte_count = getattr(hub, 'motor_rx_bytes', 0)
        if last_motor_at is not None and time.monotonic() - last_motor_at <= 5:
            rx_text, rx_color = f'COM3 수신 정상 · {frame_count} frames', TEAL
        elif last_motor_at is not None:
            rx_text, rx_color = 'COM3 데이터 갱신 중단', RED
        elif byte_count > 0:
            rx_text, rx_color = 'COM3 프레임 해석 대기', AMBER
        elif hasattr(hub, 'ports') and 'motor' not in hub.ports:
            rx_text, rx_color = 'COM3 연결 확인 필요', RED
        else:
            rx_text, rx_color = 'COM3 데이터 수신 대기', DIM
        self.motor_rx_label.config(text=rx_text, fg=rx_color)
        self.wp_label.config(text='● WP COMMAND' if wp_active else 'MANUAL RECEIVER',
                             fg='#6ee7b7' if wp_active else '#c4d1e2')
        self.conn_label.config(text='● TCP 연결' if connected else '● TCP 대기',
                               fg='#6ee7b7' if connected else '#fca5a5')
        gnss_status = getattr(self.receiver.hub, 'gnss_status', '')
        if mode == 'none':
            msg, color = '● GNSS 미사용  ·  제어/통신 운용 가능', DIM
        elif '실패' in gnss_status or '오류' in gnss_status or '없음' in gnss_status:
            msg, color = '● ' + gnss_status + '  ·  제어/통신 운용 가능', RED
        elif position_ok:
            msg, color = '● GPS 위치 유효  ·  ' + gnss_status, TEAL
        elif attitude_ok:
            msg, color = '● INS 자세 수신  ·  RMC 위치 대기', TEAL
        else:
            msg, color = '● ' + (gnss_status or 'GNSS 수신 대기'), DIM
        self.gnss_status.config(text=msg, fg=color)
        if hasattr(self.receiver, 'hypack_udp'):
            udp = self.receiver.hypack_udp.status()
            age = (time.monotonic() - udp['last_sent_at']
                   if udp['last_sent_at'] is not None else float('inf'))
            if not udp['enabled']:
                udp_text, udp_color = 'UDP 공유 꺼짐', DIM
            elif mode != 'ins':
                udp_text, udp_color = 'INS(COM5) 선택 시 전송', DIM
            elif udp['last_error']:
                udp_text, udp_color = 'UDP 전송 오류', RED
            elif age < 3.0:
                udp_text, udp_color = f"127.0.0.1:50000  ·  {udp['packets_sent']}건 송신", TEAL
            else:
                udp_text, udp_color = '127.0.0.1:50000  ·  INS 대기', DIM
            self.hypack_status.config(text=udp_text, fg=udp_color)
        self.setting_flags = True
        for key, value in zip(('relay','esc','winch'), toggles):
            self.toggle_vars[key].set(value)
        self.setting_flags = False
        for index, val in enumerate(values, 1):
            self.gauges[index].set_value(thrust_percent(val, speed_limit), val)
        self.thrust_info.config(text=f'NEUTRAL {NEUTRAL}   ·   LIMIT {speed_limit}')

    def log(self, message):
        box = self.log_widget
        box.config(state='normal')
        box.insert('end', str(message) + '\n')
        if int(box.index('end-1c').split('.')[0]) > 160:
            box.delete('1.0', '30.0')
        box.see('end')
        box.config(state='disabled')

    def update(self):
        if self._closing:
            return
        needs_refresh = False
        for _ in range(80):
            try:
                kind, data = self.events.get_nowait()
            except queue.Empty:
                break
            if kind == 'log':
                self.log(data)
                needs_refresh = True
            elif kind == 'update':
                needs_refresh = True
        if needs_refresh:
            self.refresh()
        # Refresh GNSS / UDP status even when only raw HDT is arriving.
        if not needs_refresh:
            self.refresh()
        self._after_id = self.root.after(250, self.update)

    def close(self):
        if self._closing:
            return
        self._closing = True
        if hasattr(self, '_after_id'):
            try:
                self.root.after_cancel(self._after_id)
            except tk.TclError:
                pass
        self.receiver.close()
        self.root.destroy()

    def run(self):
        self.root.mainloop()


if __name__ == '__main__':
    Application().run()
