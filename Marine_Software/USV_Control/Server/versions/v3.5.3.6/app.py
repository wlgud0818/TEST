"""USV Manual Control v3.5.3.6: TCP client, multi-key, operator route and 10 Hz logger.

WP route navigation added; DP and manual target-heading remain disabled. All machine commands continue to
use the exact original 47-byte wire protocol (and 55-byte B1 telemetry with optional 30-byte B2 position).
"""
from __future__ import annotations

from datetime import datetime
from dataclasses import replace
import threading
import queue
import math
import os
import sys
import subprocess
import time
import tkinter as tk
from tkinter import ttk, messagebox, filedialog, simpledialog

from control import CONTROL_KEYS, ManualController, Settings
from data_logger import DataLogger
from map_view import MapCanvas
from chart_layers import load_chart
from waypoints import parse_ordered_coordinates
from protocol import display_float, stop_packet, manual_packet
from transport import TcpTransport
from wp_guidance import WPController, WPGains, NavSample
from heading_calibration import HeadingCalibration, parse_offset
from camera_stream import CameraSettings, CameraManager, RTSP_MODES, LABELS, CAMERA_MODEL, MAX_SOURCE_FPS, QUALITY_PRESETS, FPS_OPTIONS, CODEC_OPTIONS, BACKENDS
from camera_api import apply_camera_profile, CameraConfigError

NAVY = '#101f33'
BG = '#f1f5f9'
WHITE = '#ffffff'
TEXT = '#14263e'
DIM = '#64748b'
TEAL = '#0f766e'
BLUE = '#2563eb'
DANGER = '#b91c1c'
BORDER = '#d9e2ed'


def lbl(parent: tk.Misc, text: str = '', *, size: int = 10,
        bold: bool = False, color: str = TEXT, bg: str = WHITE,
        textvariable: tk.StringVar | None = None, **kwargs) -> tk.Label:
    return tk.Label(parent, text=text, textvariable=textvariable,
                    fg=color, bg=bg, font=('맑은 고딕', size, 'bold' if bold else 'normal'),
                    **kwargs)


def button(parent: tk.Misc, text: str, command, *, color=WHITE, fg=TEXT,
           width: int | None = None) -> tk.Button:
    kw = {'width': width} if width else {}
    return tk.Button(parent, text=text, command=command, bg=color, fg=fg,
                     activebackground='#e2e8f0', activeforeground=TEXT,
                     relief='flat', cursor='hand2', padx=11, pady=7,
                     font=('맑은 고딕', 10, 'bold'), **kw)


class OperatorApp:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        root.title('USV MANUAL CONTROL  |  v3.5.3.6')
        root.configure(bg=BG)
        root.geometry(f'{min(root.winfo_screenwidth()-40, 1870)}x{min(root.winfo_screenheight()-85, 995)}')
        root.minsize(1430, 790)
        self.settings = Settings()
        self.controller = ManualController(self.settings)
        self.wp = WPController()
        self.wp_kp = tk.StringVar(value='1.00')
        self.wp_kd = tk.StringVar(value='0.20')
        self.wp_hkp = tk.StringVar(value='1.25')
        self.wp_hkd = tk.StringVar(value='0.32')
        self.wp_align_pct = tk.StringVar(value='80')
        self.wp_status_text = tk.StringVar(value='WP OFF / 수동 조종')
        self.wp_state_text = tk.StringVar(value='거리 -- m  |  XTE -- m  |  SOG -- kn')
        self.wp_transition_text = tk.StringVar(value='WP 미설정 · Manual 운항')
        self._wp_transition_until = 0.0
        self._wp_last_index = None
        self._wp_last_phase = None
        self._wp_choice_popup = False
        self._last_wp_step = None

        self.precise_position = None
        self.last_precise_at = None
        self.transport = TcpTransport(self.settings.interval_ms)
        self.host = tk.StringVar(value='192.168.1.1')
        self.port = tk.StringVar(value='1001')
        self.speed_limit = tk.StringVar(value=str(self.settings.speed_limit))
        self.speed_gain = tk.StringVar(value=str(self.settings.speed_gain))
        self.yaw_ratio = tk.StringVar(value=str(round(self.settings.combined_yaw_ratio * 100)))
        self.hold_enabled = tk.BooleanVar(value=True)
        self.hold_strength = tk.StringVar(value=f'{self.settings.hold_kp_ratio_per_degree * 100:.1f}')
        self.hold_info = tk.StringVar(value='헤딩 유지: INS 수신 대기')
        # Session-only operator correction. Do not alter the wire sensor stream.
        self.heading_calibration = HeadingCalibration()
        self.heading_offset_input = tk.StringVar(value='+0.000')
        self.heading_offset_info = tk.StringVar(value='INS 원본 --°  →  보정 --° · 적용 +0.000°')
        self.conn_text = tk.StringVar(value='미연결')
        self.manual_text = tk.StringVar(value='MANUAL OFF')
        self.axis_vars = {name: tk.StringVar(value='0') for name in ('surge', 'sway', 'heading')}
        self.telemetry_vars = {name: tk.StringVar(value='--') for name in
                               ('latitude', 'longitude', 'speed', 'yaw', 'pitch', 'roll',
                                'thruster_rpm', 'voltage', 'current', 'esc_temperature',
                                'battery_current', 'satellites')}
        self.last_telemetry_at: float | None = None
        self.latest_telemetry = None
        self.recorder = DataLogger()
        self.log_status = tk.StringVar(value='● 기록 대기  /  10 Hz')
        self.waypoint_status = tk.StringVar(value='선택점 0개')
        self.chart_status = tk.StringVar(value='기본지도: OpenStreetMap / GPS 궤적 최대 60분')
        self.valid_yaw = False
        self._connected = False
        self._exiting = False
        self._log_count = 0
        self._key_panels: dict[str, tk.Label] = {}
        self._buttons: dict[str, tk.Button] = {}
        self.camera_manager = CameraManager()
        self.cam_host = tk.StringVar(value='192.168.1.100')
        self.cam_port = tk.StringVar(value='554')
        self.cam_user = tk.StringVar(value='admin')
        # Password is deliberately not embedded in the project or its EXE.
        self.cam_password = tk.StringVar(value=os.environ.get('USV_CAMERA_PASSWORD', ''))
        self.cam_mode = tk.StringVar(value=RTSP_MODES[0])
        self.cam_profile = tk.StringVar(value='2')
        self.cam_custom_template = tk.StringVar(value='rtsp://{host}:{port}/{channel}/profile{profile}/media.smp')
        self.cam_quality = tk.StringVar(value='중간')
        self.cam_codec = tk.StringVar(value='H.264')
        self.cam_target_fps = tk.StringVar(value='30')
        self.cam_decoder = tk.StringVar(value='자동')
        self.cam_status = tk.StringVar(value='● 소스 FPS는 카메라 프로필 설정에 따름 · 최대 30 fps')
        self._camera_last_settings = None
        self._camera_apply_pending = False
        self._camera_results = queue.Queue()
        self.cam_display_count = [0] * 4
        self.cam_display_fps = [0.0] * 4
        self._camera_display_last = time.monotonic()
        self.cam_fps_vars = [tk.StringVar(value='대기') for _ in range(4)]
        self.cam_canvases = []
        self.cam_canvas_items = []
        self.cam_images = [None] * 4
        self.cam_last_sequences = [-1] * 4
        self.cam_last_status = [''] * 4
        self._camera_ui_last_status_time = 0.0
        self._build()
        self._update_widgets()
        root.bind_all('<KeyPress>', self._key_down, add='+')
        root.bind_all('<KeyRelease>', self._key_up, add='+')
        root.bind('<FocusOut>', self._focus_out, add='+')
        root.protocol('WM_DELETE_WINDOW', self._exit)
        root.after(self.settings.interval_ms, self._control_tick)
        root.after(70, self._poll_network)
        root.after(40, self._logging_tick)
        root.after(33, self._camera_tick)
        self._log('준비 완료. TCP 연결 → 텔레메트리 수신 → Manual ON → 키보드 운용')

    def _brand_logo(self, parent, *, connection: bool = False):
        """Render alpha-transparent bundled KIOST CI for the original UI layout."""
        from pathlib import Path
        base = Path(getattr(sys, '_MEIPASS', Path(__file__).resolve().parent))
        asset = base / 'assets' / ('kiost_connection.png' if connection else 'kiost_header.png')
        img = tk.PhotoImage(master=self.root, file=str(asset))
        if connection:
            self._brand_connection_image = img
        else:
            self._brand_image = img
        return tk.Label(parent, image=img, bg=WHITE if connection else NAVY, bd=0,
                        highlightthickness=0)

    def _build(self) -> None:
        outer = tk.Frame(self.root, bg=BG)
        outer.pack(fill='both', expand=True)

        top = tk.Frame(outer, bg=NAVY, padx=18, pady=8)
        top.pack(fill='x')
        logo = self._brand_logo(top)
        logo.pack(side='left', padx=(0, 16))
        lbl(top, 'USV  |  MANUAL CONTROL', size=17, bold=True, color=WHITE, bg=NAVY).pack(side='left')
        self.status_badge = lbl(top, textvariable=self.conn_text, size=10,
                                bold=True, color='#fca5a5', bg=NAVY)
        self.status_badge.pack(side='right', padx=(12, 0))

        connection = tk.Frame(outer, bg=WHITE, padx=17, pady=6,
                              highlightbackground=BORDER, highlightthickness=1)
        connection.pack(fill='x')
        lbl(connection, '제어 TCP', bold=True, size=9).pack(side='left')
        self.host_entry = ttk.Entry(connection, width=16, textvariable=self.host)
        self.host_entry.pack(side='left', padx=(12, 5))
        lbl(connection, ':', size=9).pack(side='left')
        self.port_entry = ttk.Entry(connection, width=6, textvariable=self.port)
        self.port_entry.pack(side='left', padx=(4, 10))
        self._buttons['connect'] = button(connection, 'TCP 연결', self._connect, color=BLUE, fg=WHITE)
        self._buttons['connect'].pack(side='left', padx=3)
        self._buttons['disconnect'] = button(connection, '연결 해제', self._disconnect, color='#e2e8f0')
        self._buttons['disconnect'].pack(side='left', padx=3)
        # Small CI on the white bar, below the top-right connection status.
        self._brand_logo(connection, connection=True).pack(side='right', padx=(6, 2))

        main = tk.Frame(outer, bg=BG, padx=10, pady=9)
        main.pack(fill='both', expand=True)
        main.grid_columnconfigure(0, weight=36, minsize=540)
        main.grid_columnconfigure(1, weight=18, minsize=320)
        main.grid_columnconfigure(2, weight=37, minsize=555)
        main.grid_rowconfigure(0, weight=1)

        # Keep v3.2 GIS map and overlays intact; only panel geometry changes.
        map_card = tk.Frame(main, bg=WHITE, highlightbackground=BORDER,
                            highlightthickness=1)
        map_card.grid(row=0, column=0, sticky='nsew', padx=(0, 7))
        map_card.grid_columnconfigure(0, weight=1)
        map_card.grid_rowconfigure(4, weight=1)
        map_title = tk.Frame(map_card, bg=WHITE, padx=10, pady=5)
        map_title.grid(row=0, column=0, sticky='ew')
        lbl(map_title, '실시간 플랫폼 위치 / 자세', size=11, bold=True).pack(side='left')
        lbl(map_title, textvariable=self.waypoint_status, size=9,
            color='#9a3412').pack(side='right')
        map_actions = tk.Frame(map_card, bg=WHITE, padx=8, pady=1)
        map_actions.grid(row=1, column=0, sticky='ew')
        for title, command, color, fg in (
            ('마지막 점 취소', lambda: self.map.undo_waypoint(), '#ffedd5', '#9a3412'),
            ('경로 전체 삭제', lambda: self.map.clear_waypoints(), '#fee2e2', '#9f1239'),
            ('GPS 따라가기', lambda: self.map.set_follow(True), '#dbeafe', '#1d4ed8'),
            ('GPS 궤적 삭제', lambda: self.map.clear_path(), '#e2e8f0', TEXT)):
            b = button(map_actions, title, command, color=color, fg=fg)
            b.configure(font=('맑은 고딕', 8, 'bold'), padx=7, pady=5)
            b.pack(side='left', padx=(0, 3))
        chart_bar = tk.Frame(map_card, bg='#eef6fc', padx=9, pady=4)
        chart_bar.grid(row=2, column=0, sticky='ew')
        b = button(chart_bar, '지도/해도 불러오기', self._import_chart,
                   color='#dbeafe', fg='#1d4ed8')
        b.configure(font=('맑은 고딕', 8, 'bold'), padx=7, pady=5)
        b.pack(side='left')
        b = button(chart_bar, '기본지도(OSM)', self._restore_osm, color=WHITE)
        b.configure(font=('맑은 고딕', 8, 'bold'), padx=7, pady=5)
        b.pack(side='left', padx=(5, 8))
        lbl(chart_bar, textvariable=self.chart_status, size=8, color=DIM,
            bg='#eef6fc').pack(side='left')
        # WP is an explicitly-armed, independently bounded route-control mode.
        # Existing map, video, logger and all manual command controls are intact.
        wp_bar = tk.Frame(map_card, bg='#eef6fc', padx=7, pady=3)
        wp_bar.grid(row=3, column=0, sticky='ew')
        lbl(wp_bar, 'WP · PD', size=9, bold=True, bg='#eef6fc').pack(side='left', padx=(0, 5))
        for caption,var in [('P',self.wp_kp),('D',self.wp_kd),('Yaw P',self.wp_hkp),('Yaw D',self.wp_hkd)]:
            lbl(wp_bar,caption,size=8,bg='#eef6fc',color=DIM).pack(side='left',padx=(3,1))
            ttk.Entry(wp_bar,textvariable=var,width=5).pack(side='left')
        lbl(wp_bar,'정렬 최대%',size=8,bg='#eef6fc',color=DIM).pack(side='left',padx=(4,1))
        ttk.Entry(wp_bar,textvariable=self.wp_align_pct,width=4).pack(side='left')
        b=button(wp_bar,'게인 적용',self._wp_apply_gains,color='#dbeafe',fg='#1d4ed8')
        b.configure(font=('맑은 고딕',8,'bold'),padx=4,pady=4)
        b.pack(side='left',padx=(5,2))
        self._buttons['wp_start']=button(wp_bar,'▶ WP 시작',self._wp_start,color='#dcfce7',fg='#166534')
        self._buttons['wp_start'].configure(font=('맑은 고딕',8,'bold'),padx=4,pady=4)
        self._buttons['wp_start'].pack(side='left',padx=(2,2))
        self._buttons['wp_stop']=button(wp_bar,'■ WP 중지',self._wp_stop,color='#fee2e2',fg='#b91c1c')
        self._buttons['wp_stop'].configure(font=('맑은 고딕',8,'bold'),padx=4,pady=4)
        self._buttons['wp_stop'].pack(side='left',padx=(2,0))
        self.map = MapCanvas(map_card, on_waypoint_change=self._waypoint_changed)
        self.map.grid(row=4, column=0, sticky='nsew')
        plus = button(self.map, '+', lambda: self.map.set_zoom(self.map.zoom + 1),
                      color=WHITE, width=2)
        minus = button(self.map, '−', lambda: self.map.set_zoom(self.map.zoom - 1),
                       color=WHITE, width=2)
        plus.place(relx=1, x=-10, y=10, anchor='ne')
        minus.place(relx=1, x=-10, y=48, anchor='ne')
        # Keep map/card geometry, but make active WP progress unmistakable.
        map_foot = tk.Frame(map_card, bg=WHITE, padx=9, pady=4)
        map_foot.grid(row=5, column=0, sticky='ew')
        map_status = tk.Frame(map_foot, bg=WHITE)
        map_status.pack(fill='x')
        self.wp_status_label = lbl(map_status, textvariable=self.wp_status_text,
                                   size=11,bold=True,color=TEAL)
        self.wp_status_label.pack(side='left')
        lbl(map_status, textvariable=self.wp_state_text, size=8,color=TEXT).pack(side='right')
        map_hint = tk.Frame(map_foot, bg=WHITE)
        map_hint.pack(fill='x', pady=(2,0))
        lbl(map_hint, '클릭: 점 추가 · 빨강: 경로 · 파랑: GPS 궤적',
            size=8, color=DIM).pack(side='left')
        self.wp_transition_label = lbl(map_hint, textvariable=self.wp_transition_text,
                                       size=8, bold=True, color='#b45309')
        self.wp_transition_label.pack(side='right')

        side = tk.Frame(main, bg=WHITE, highlightbackground=BORDER,
                        highlightthickness=1, padx=10, pady=9)
        side.grid(row=0, column=1, sticky='nsew', padx=(0, 7))
        lbl(side, 'MANUAL / 직접 조종', size=12, bold=True).pack(anchor='w')
        lbl(side, 'W/S 전후진   A/D 횡이동   Q/E 선회', size=8, color=DIM).pack(anchor='w', pady=(2, 8))
        action_row = tk.Frame(side, bg=WHITE)
        action_row.pack(fill='x', pady=(2, 6))
        self._buttons['arm'] = button(action_row, 'MANUAL ON', self._arm,
                                     color=TEAL, fg=WHITE)
        self._buttons['arm'].pack(side='left', expand=True, fill='x', padx=(0, 3))
        self._buttons['stop'] = button(action_row, 'STOP', self._emergency_stop,
                                      color=DANGER, fg=WHITE)
        self._buttons['stop'].pack(side='left', expand=True, fill='x', padx=(3, 0))
        switch_row = tk.Frame(side, bg=WHITE)
        switch_row.pack(fill='x', pady=(0, 6))
        self._buttons['relay'] = button(switch_row, 'Relay OFF', self._toggle_relay,
                                       color='#e2e8f0')
        self._buttons['relay'].pack(side='left', fill='x', expand=True, padx=(0, 3))
        self._buttons['esc'] = button(switch_row, 'ESC OFF', self._toggle_esc,
                                     color='#e2e8f0')
        self._buttons['esc'].pack(side='left', fill='x', expand=True)

        config = tk.Frame(side, bg='#f6f9fc', padx=8, pady=8)
        config.pack(fill='x', pady=(2, 8))
        lbl(config, '속도 / 복합 보정', size=9, bold=True, bg='#f6f9fc').grid(
            row=0, column=0, columnspan=4, sticky='w', pady=(0, 4))
        for col, (heading, var, width) in enumerate((('Limit', self.speed_limit, 7),
                                                   ('Gain', self.speed_gain, 5),
                                                   ('보정 %', self.yaw_ratio, 6))):
            slot = tk.Frame(config, bg='#f6f9fc')
            slot.grid(row=1, column=col, sticky='w', padx=(0, 4))
            lbl(slot, heading, bg='#f6f9fc', size=8, color=DIM).pack(anchor='w')
            ttk.Entry(slot, textvariable=var, width=width).pack(anchor='w', pady=2)
        config.grid_columnconfigure(3, weight=1)
        b = button(config, '적용', self._apply_settings, color='#dbeafe', fg='#1d4ed8')
        b.configure(font=('맑은 고딕', 8, 'bold'), padx=6)
        b.grid(row=1, column=3, sticky='se')
        hold_line = tk.Frame(config, bg='#f6f9fc')
        hold_line.grid(row=2, column=0, columnspan=4, sticky='ew', pady=(6, 0))
        tk.Checkbutton(hold_line, text='INS 직진 헤딩 유지', variable=self.hold_enabled,
                       command=self._set_hold_mode, bg='#f6f9fc', fg=TEAL,
                       activebackground='#f6f9fc', selectcolor=WHITE,
                       font=('맑은 고딕', 8, 'bold'), padx=0, pady=0).pack(side='left')
        lbl(hold_line, 'P %/°', size=8, bg='#f6f9fc', color=DIM).pack(side='left', padx=(8,3))
        ttk.Entry(hold_line, width=5, textvariable=self.hold_strength).pack(side='left')
        lbl(config, textvariable=self.hold_info, size=8, bg='#f6f9fc', color=DIM).grid(
            row=3, column=0, columnspan=4, sticky='w', pady=(3, 0))
        # Keep v3.5.3.1's existing operator layout. Place heading trim in
        # the same settings card without moving the map/camera panels.
        heading_row = tk.Frame(config, bg='#f6f9fc')
        heading_row.grid(row=4, column=0, columnspan=4, sticky='ew', pady=(6, 0))
        lbl(heading_row, 'INS 헤딩 보정 (°)', size=8, bold=True,
            bg='#f6f9fc', color=TEXT).pack(side='left', padx=(0, 6))
        self.heading_offset_entry = ttk.Entry(heading_row, width=9,
                                              textvariable=self.heading_offset_input)
        self.heading_offset_entry.pack(side='left', padx=(0, 6))
        self._buttons['heading_apply'] = button(
            heading_row, '보정 적용', self._apply_heading_offset,
            color='#dbeafe', fg='#1d4ed8')
        self._buttons['heading_apply'].configure(font=('맑은 고딕', 8, 'bold'), padx=6, pady=3)
        self._buttons['heading_apply'].pack(side='left')
        lbl(config, textvariable=self.heading_offset_info, size=8,
            bg='#f6f9fc', color=TEAL).grid(row=5, column=0, columnspan=4,
                                          sticky='w', pady=(3, 0))

        keys = tk.Frame(side, bg=WHITE)
        keys.pack(fill='x', pady=(6, 7))
        for col in range(3):
            keys.grid_columnconfigure(col, weight=1, uniform='control_keys')
        for key, (r, c) in {'Q':(0,0), 'W':(0,1), 'E':(0,2),
                             'A':(1,0), 'S':(1,1), 'D':(1,2)}.items():
            sub = tk.Frame(keys, bg='#e2e8f0', padx=1, pady=1)
            sub.grid(row=r, column=c, padx=3, pady=3, sticky='nsew')
            k = lbl(sub, key, size=19, bold=True, color=TEXT, bg='#eef2f7',
                    height=1, pady=10)
            k.pack(fill='both', expand=True)
            self._key_panels[key] = k
        lbl(side, 'W/S+Q/E: 선회  ·  W/S+A/D: 대각',
            size=8, color=TEAL).pack(anchor='center', pady=(0, 3))

        axes = tk.Frame(side, bg='#f6f9fc', padx=7, pady=8)
        axes.pack(fill='x')
        for col, (name, title) in enumerate((('surge','SURGE'), ('sway','SWAY'),
                                            ('heading','YAW'))):
            axes.grid_columnconfigure(col, weight=1)
            node = tk.Frame(axes, bg='#f6f9fc')
            node.grid(row=0, column=col, sticky='ew')
            lbl(node, title, color=DIM, bg='#f6f9fc', size=8).pack()
            lbl(node, textvariable=self.axis_vars[name], bold=True, size=12,
                bg='#f6f9fc').pack()
        self.man_indicator = lbl(side, textvariable=self.manual_text,
                                 size=9, bold=True, color=DIM)
        self.man_indicator.pack(anchor='center', pady=(10, 0))

        camera = tk.Frame(main, bg=WHITE, highlightbackground=BORDER,
                          highlightthickness=1, padx=8, pady=7)
        camera.grid(row=0, column=2, sticky='nsew')
        camera.grid_columnconfigure(0, weight=1)
        camera.grid_rowconfigure(3, weight=0)
        camera.grid_rowconfigure(4, weight=1)
        camera_header = tk.Frame(camera, bg=WHITE)
        camera_header.grid(row=0, column=0, sticky='ew', pady=(0, 5))
        lbl(camera_header, 'CAMERA  /  PNM-9085RQZ1 · 4CH', size=11, bold=True).pack(side='left')
        lbl(camera_header, textvariable=self.cam_status, size=8, color=DIM).pack(side='right')
        cam_config = tk.Frame(camera, bg='#f6f9fc', padx=7, pady=5)
        cam_config.grid(row=1, column=0, sticky='ew')
        for col, (title, variable, width, show) in enumerate((
                ('카메라 IP', self.cam_host, 15, None),
                ('RTSP 포트', self.cam_port, 6, None),
                ('계정', self.cam_user, 8, None),
                ('비밀번호', self.cam_password, 11, '●'))):
            slot = tk.Frame(cam_config, bg='#f6f9fc')
            slot.grid(row=0, column=col, padx=(0, 6), sticky='w')
            lbl(slot, title, size=8, color=DIM, bg='#f6f9fc').pack(anchor='w')
            ttk.Entry(slot, width=width, textvariable=variable,
                      show=show or '').pack(anchor='w')
        cam_settings = tk.Frame(camera, bg='#f6f9fc', padx=7, pady=3)
        cam_settings.grid(row=2, column=0, sticky='ew', pady=(0, 6))
        lbl(cam_settings, 'RTSP 타입', bg='#f6f9fc', size=8, color=DIM).pack(side='left')
        choice = ttk.Combobox(cam_settings, textvariable=self.cam_mode, values=RTSP_MODES,
                              state='readonly', width=12)
        choice.pack(side='left', padx=(4, 7))
        choice.bind('<<ComboboxSelected>>', self._mode_changed)
        lbl(cam_settings, '프로필', bg='#f6f9fc', size=8, color=DIM).pack(side='left')
        ttk.Entry(cam_settings, textvariable=self.cam_profile, width=3).pack(side='left', padx=(4, 7))
        self._buttons['camera_start'] = button(cam_settings, '4CH 영상 연결', self._start_cameras,
                                               color=BLUE, fg=WHITE)
        self._buttons['camera_start'].configure(font=('맑은 고딕', 8, 'bold'), padx=8, pady=5)
        self._buttons['camera_start'].pack(side='left', padx=(0, 4))
        self._buttons['camera_stop'] = button(cam_settings, '중지', self._stop_cameras,
                                              color='#e2e8f0')
        self._buttons['camera_stop'].configure(font=('맑은 고딕', 8, 'bold'), padx=8, pady=5)
        self._buttons['camera_stop'].pack(side='left')
        # Video stream selection changes application decoding immediately only on Connect.
        # Encoder quality / codec / bitrate / real source FPS requires explicit SUNAPI Apply.
        tuning = tk.Frame(camera, bg='#eef5fb', padx=7, pady=3)
        tuning.grid(row=3, column=0, sticky='ew', pady=(0, 5))
        for title, var, values, width in (
                ('화질', self.cam_quality, tuple(QUALITY_PRESETS), 5),
                ('FPS', self.cam_target_fps, FPS_OPTIONS, 4),
                ('코덱', self.cam_codec, CODEC_OPTIONS, 6),
                ('디코더', self.cam_decoder, BACKENDS, 6)):
            lbl(tuning, title, size=8, color=DIM, bg='#eef5fb').pack(side='left', padx=(0, 2))
            ttk.Combobox(tuning, textvariable=var, values=values,
                         state='readonly', width=width).pack(side='left', padx=(0, 5))
        self._buttons['camera_apply'] = button(tuning, '카메라 설정 적용', self._apply_camera_encoder,
                                               color='#dbeafe', fg=TEXT)
        self._buttons['camera_apply'].configure(font=('맑은 고딕', 8, 'bold'), padx=5, pady=4)
        self._buttons['camera_apply'].pack(side='right')
        cameras_grid = tk.Frame(camera, bg=WHITE)
        cameras_grid.grid(row=4, column=0, sticky='nsew')
        for i in range(2):
            cameras_grid.grid_columnconfigure(i, weight=1, uniform='camera_cols')
            cameras_grid.grid_rowconfigure(i, weight=1, uniform='camera_rows')
        for idx, position in enumerate(LABELS):
            r,c = divmod(idx, 2)
            card = tk.Frame(cameras_grid, bg='#14263e', highlightbackground=BORDER,
                            highlightthickness=1)
            card.grid(row=r, column=c, sticky='nsew', padx=3, pady=3)
            card.grid_columnconfigure(0, weight=1)
            card.grid_rowconfigure(1, weight=1)
            ch_head = tk.Frame(card, bg='#21344e', padx=7, pady=4)
            ch_head.grid(row=0, column=0, sticky='ew')
            lbl(ch_head, f'CH{idx+1}   {position}', size=9, bold=True,
                bg='#21344e', color=WHITE).pack(side='left')
            lbl(ch_head, textvariable=self.cam_fps_vars[idx], size=8,
                bg='#21344e', color='#afc4d8').pack(side='right')
            canvas = tk.Canvas(card, bg='#111c2a', bd=0, highlightthickness=0,
                               width=280, height=164)
            canvas.grid(row=1, column=0, sticky='nsew')
            canvas.bind('<Configure>', lambda e, i=idx: self._resize_camera_canvas(i))
            img = canvas.create_image(0, 0, anchor='center')
            canvas.create_text(8, 12, anchor='nw', text='영상 연결 대기',
                               font=('맑은 고딕', 10), fill='#9aafc5', tags='placeholder')
            self.cam_canvases.append(canvas)
            self.cam_canvas_items.append(img)

        lower = tk.Frame(outer, bg=BG, padx=10, pady=5)
        lower.pack(fill='x')
        lower.grid_columnconfigure(0, weight=3)
        lower.grid_columnconfigure(1, weight=2)
        telemetry = tk.Frame(lower, bg=WHITE, padx=10, pady=7,
                              highlightbackground=BORDER, highlightthickness=1)
        telemetry.grid(row=0, column=0, sticky='nsew', padx=(0, 7))
        lbl(telemetry, 'PLATFORM  /  수신 데이터', bold=True, size=10).grid(
            row=0, column=0, columnspan=6, sticky='w', pady=(0, 3))
        items = [('latitude','위도'), ('longitude','경도'), ('yaw','Yaw (°)'),
                 ('speed','속도'), ('pitch','Pitch (°)'), ('roll','Roll (°)'),
                 ('thruster_rpm','RPM'), ('voltage','전압 (V)'),
                 ('current','전류 (A)'), ('esc_temperature','ESC 온도'),
                 ('battery_current','배터리 전류'), ('satellites','GNSS 위성')]
        for i, (key, name) in enumerate(items):
            r, c = divmod(i, 6)
            slot = tk.Frame(telemetry, bg=WHITE)
            slot.grid(row=r+1, column=c, sticky='ew', padx=(0, 6), pady=3)
            telemetry.grid_columnconfigure(c, weight=1)
            lbl(slot, name, size=9, color=DIM).pack(anchor='w')
            lbl(slot, textvariable=self.telemetry_vars[key], size=12,
                bold=True).pack(anchor='w')
        logs = tk.Frame(lower, bg=WHITE, padx=9, pady=6,
                        highlightbackground=BORDER, highlightthickness=1)
        logs.grid(row=0, column=1, sticky='nsew')
        log_header = tk.Frame(logs, bg=WHITE)
        log_header.pack(fill='x')
        lbl(log_header, '운용 로그 / 데이터 기록', bold=True, size=10).pack(side='left')
        self._buttons['record'] = button(log_header, '● LOG 시작', self._toggle_recording,
                                         color='#dcfce7', fg='#166534')
        self._buttons['record'].configure(font=('맑은 고딕', 8, 'bold'), padx=8, pady=4)
        self._buttons['record'].pack(side='right', padx=(4, 0))
        b = button(log_header, '폴더', self._open_log_directory, color='#e2e8f0')
        b.configure(font=('맑은 고딕', 8), padx=8, pady=4)
        b.pack(side='right')
        lbl(logs, textvariable=self.log_status, size=8, color=DIM).pack(anchor='w')
        entry_line = tk.Frame(logs, bg=WHITE)
        entry_line.pack(fill='x', pady=(3, 1))
        lbl(entry_line, '좌표 일괄 입력  (1:위도,경도;2:위도,경도;...)',
            size=8, color=DIM).pack(side='left')
        insert_button = button(entry_line, '좌표 적용', self._apply_coordinate_route,
                               color='#fee2e2', fg='#b91c1c')
        insert_button.configure(font=('맑은 고딕', 8, 'bold'), padx=6, pady=2)
        insert_button.pack(side='right')
        self.coord_input = tk.Text(logs, height=2, wrap='word', font=('Consolas', 9),
                                   borderwidth=1, relief='solid', bg='#f8fafc', fg=TEXT)
        self.coord_input.pack(fill='x', pady=(1, 2))
        self.log_text = tk.Text(logs, height=3, wrap='word', font=('Consolas', 8),
                                borderwidth=0, relief='flat', bg='#f8fafc',
                                fg=TEXT, state='disabled')
        self.log_text.pack(fill='both', expand=True, pady=(3, 0))

    def _mode_changed(self, _event=None) -> None:
        if self.cam_mode.get() == '사용자 지정':
            value = simpledialog.askstring('RTSP 주소 템플릿',
                '채널 번호: {channel}=0~3, {channel1}=1~4\n'
                '호스트: {host}, 포트: {port}, 프로필: {profile}\n'
                '비밀번호는 넣지 마세요(로그인 입력란 값을 자동 적용).',
                initialvalue=self.cam_custom_template.get(), parent=self.root)
            if value:
                self.cam_custom_template.set(value)

    def _camera_settings(self) -> CameraSettings:
        preset = QUALITY_PRESETS[self.cam_quality.get()]
        pw, ph = preset['preview']
        config = CameraSettings(host=self.cam_host.get().strip(),
                                port=int(self.cam_port.get()),
                                username=self.cam_user.get().strip(),
                                password=self.cam_password.get(),
                                mode=self.cam_mode.get(),
                                profile=int(self.cam_profile.get()),
                                custom_template=self.cam_custom_template.get(),
                                preview_width=pw, preview_height=ph,
                                quality=self.cam_quality.get(),
                                codec=self.cam_codec.get(),
                                target_fps=int(self.cam_target_fps.get()),
                                backend=self.cam_decoder.get())
        config.validate()
        return config

    def _start_cameras(self) -> None:
        try:
            config = self._camera_settings()
            self.camera_manager.start(config)
        except (ValueError, OSError) as exc:
            messagebox.showerror('카메라 설정 오류', str(exc), parent=self.root)
            return
        self._camera_last_settings = config
        self.cam_last_sequences = [-1] * 4
        self.cam_last_status = [''] * 4
        self.cam_images = [None] * 4
        self._camera_display_last = time.monotonic()
        self.cam_display_count = [0]*4
        self.cam_display_fps = [0.0]*4
        self.cam_status.set('● 4CH 연결 중 · 실측 fps 확인')
        self._log(f'RTSP 4CH 접속 · {config.host} · 프로필 {config.profile} · '
                  f'{config.quality}/{config.codec}/{config.target_fps}fps · {config.backend}')
        self.root.focus_set()

    def _apply_camera_encoder(self) -> None:
        """Explicit destructive camera-side change, never applied on UI selection alone."""
        if self._camera_apply_pending:
            return
        try:
            config = self._camera_settings()
        except (ValueError, OSError) as exc:
            messagebox.showerror('카메라 설정 오류', str(exc), parent=self.root)
            return
        if config.mode != '한화 멀티센서':
            messagebox.showwarning('SUNAPI 지원 범위', '카메라 직접 설정은 한화 멀티센서 모드에서만 지원합니다.', parent=self.root)
            return
        preset = QUALITY_PRESETS[config.quality]
        size = '×'.join(map(str, preset['source']))
        txt = (f'원격 카메라 CH1~CH4의 프로필 {config.profile}를 변경합니다.\n'
               f'영상: {config.codec} / {size} / {config.target_fps}fps / '
               f'{preset["bitrate_kbps"]}kbps(CBR, CH당)\n\n'
               '설정은 카메라에 저장되며 다른 녹화기/사용자의 영상에도 영향을 줄 수 있습니다.\n'
               '실패할 경우 일부 채널만 변경될 수 있습니다. 진행하시겠습니까?')
        if not messagebox.askyesno('카메라 프로필 실제 변경', txt, parent=self.root):
            return
        self._camera_apply_pending = True
        self._buttons['camera_apply'].configure(state='disabled')
        self._log('카메라 원격 비디오 프로필 변경 요청 (USV TCP/Manual 제어는 유지)')
        def task():
            try:
                channels = apply_camera_profile(config)
                result = ('ok', f'{len(channels)}개 채널 카메라 설정 요청 성공. 실제 수신 FPS/해상도를 확인하세요.')
            except CameraConfigError as exc:
                result = ('error', str(exc))
            except Exception:
                result = ('error', 'SUNAPI 접속 또는 설정 실패 (카메라 웹 설정을 확인하세요).')
            self._camera_results.put(result)
        threading.Thread(target=task, daemon=True, name='SUNAPI-profile',).start()
        self.root.focus_set()

    def _encoder_apply_finished(self, result) -> None:
        self._camera_apply_pending = False
        self._buttons['camera_apply'].configure(state='normal')
        status, text = result
        self._log(text)
        if status == 'ok':
            messagebox.showinfo('카메라 설정', text + '\n영상 연결 버튼으로 다시 연결하세요.', parent=self.root)
        else:
            messagebox.showwarning('카메라 설정 실패', text, parent=self.root)

    def _stop_cameras(self) -> None:
        self.camera_manager.stop()
        self.cam_status.set('● 영상 중지')
        for i, canvas in enumerate(self.cam_canvases):
            self.cam_fps_vars[i].set('중지')
            canvas.itemconfigure(self.cam_canvas_items[i], image='')
            canvas.delete('overlay')
            canvas.itemconfigure('placeholder', text='영상 중지')
            self.cam_images[i] = None
        self._log('4채널 영상 중지 (TCP 제어는 유지)')
        self.root.focus_set()

    def _resize_camera_canvas(self, index: int) -> None:
        canvas = self.cam_canvases[index]
        canvas.coords(self.cam_canvas_items[index], canvas.winfo_width()/2, canvas.winfo_height()/2)

    def _paint_camera_frame(self, index: int, frame) -> None:
        """Main Tk thread: reuse PhotoImage via paste; skip PhotoImage allocation/frame."""
        from PIL import Image, ImageTk
        canvas = self.cam_canvases[index]
        width = max(1, canvas.winfo_width())
        height = max(1, canvas.winfo_height())
        img = Image.fromarray(frame, mode='RGB')
        ratio = min(width/img.width, height/img.height)
        out_w = max(1, round(img.width*ratio))
        out_h = max(1, round(img.height*ratio))
        if (img.width,img.height) != (out_w,out_h):
            img = img.resize((out_w,out_h), Image.Resampling.BILINEAR)
        old = self.cam_images[index]
        if old is not None and old.width() == out_w and old.height() == out_h:
            old.paste(img)  # far less Tk allocation/churn than creating a new photo
        else:
            photo = ImageTk.PhotoImage(img, master=self.root)
            self.cam_images[index] = photo
            canvas.itemconfigure(self.cam_canvas_items[index], image=photo)
        canvas.coords(self.cam_canvas_items[index], width/2, height/2)
        canvas.itemconfigure('placeholder', text='')
        self.cam_display_count[index] += 1

    def _camera_tick(self) -> None:
        if self._exiting:
            return
        now = time.monotonic()
        while True:
            try:
                outcome = self._camera_results.get_nowait()
            except queue.Empty:
                break
            self._encoder_apply_finished(outcome)
        if self.camera_manager.workers:
            for idx, worker in enumerate(self.camera_manager.workers):
                frame, seq, state, fps, source_fps = worker.snapshot(self.cam_last_sequences[idx])
                # A slow GUI displays the newest available frame; intermediate frames
                # are dropped without backlog, never delaying Manual commands.
                diag = worker.diagnostics()
                if state == '영상 수신 중' and diag['age_s'] is not None and diag['age_s'] > 2.0:
                    state = '영상 지연 · 재수신 대기'
                if frame is not None and state == '영상 수신 중':
                    self.cam_last_sequences[idx] = seq
                    self._paint_camera_frame(idx, frame)
                elif state != '영상 수신 중' and state != self.cam_last_status[idx]:
                    canvas = self.cam_canvases[idx]
                    canvas.itemconfigure(self.cam_canvas_items[idx], image='')
                    canvas.itemconfigure('placeholder', text=state)
                    self.cam_images[idx] = None
                self.cam_last_status[idx] = state
            if now - self._camera_display_last >= 1.0:
                elapsed = now - self._camera_display_last
                self.cam_display_fps = [v/elapsed for v in self.cam_display_count]
                self.cam_display_count = [0]*4
                self._camera_display_last = now
            if now - self._camera_ui_last_status_time >= 0.6:
                self._camera_ui_last_status_time = now
                active = 0
                parts = []
                for i, worker in enumerate(self.camera_manager.workers):
                    diag = worker.diagnostics()
                    if diag['state'] == '영상 수신 중':
                        active += 1
                        self.cam_fps_vars[i].set(f"수신 {diag['decoded_fps']:.0f} · 표시 {self.cam_display_fps[i]:.0f}fps")
                        parts.append(diag['source_size'])
                    else:
                        self.cam_fps_vars[i].set(diag['state'])
                first = next((w.diagnostics() for w in self.camera_manager.workers
                              if w.diagnostics()['state'] == '영상 수신 중'), None)
                source = (f"{first['source_size']} {first['codec']}" if first else '스트림 대기')
                total_mbps = sum(w.diagnostics()['bitrate_kbps'] for w in self.camera_manager.workers) / 1000
                rate = f' · 영상 데이터 약 {total_mbps:.1f}Mbps' if total_mbps > 0 else ''
                self.cam_status.set(f'● {active}/4 · {source}{rate}')
        self.root.after(33, self._camera_tick)

    def _import_chart(self) -> None:
        """Open only formats actually interpreted by chart_layers, with no CRS guesses."""
        file=filedialog.askopenfilename(
            parent=self.root, title='지리참조 지도 / 해도 선택 (HYPACK 호환 형식)',
            filetypes=[('지원 해도', '*.tif *.tiff *.png *.jpg *.jpeg *.shp *.dxf'),
                       ('GeoTIFF', '*.tif *.tiff'), ('지리참조 이미지', '*.png *.jpg *.jpeg'),
                       ('ESRI Shapefile', '*.shp'), ('DXF 해도', '*.dxf'),
                       ('모든 파일', '*.*')])
        if not file:
            self.root.focus_set()
            return
        def ask_crs(filename: str):
            return simpledialog.askstring('해도 좌표계 확인',
                f'{filename}에 좌표계 정보(.prj / GeoTIFF EPSG)가 없습니다.\n'
                '해도의 실제 좌표계 EPSG 코드를 입력하세요.\n'
                '예: EPSG:4326 또는 EPSG:32652\n'
                '정확한 코드를 모르면 취소하고 HYPACK에서 확인하세요.',
                parent=self.root)
        try:
            chart=load_chart(file,request_crs=ask_crs)
        except Exception as exc:
            messagebox.showerror('지도/해도 불러오기 오류', str(exc),parent=self.root)
            self._log(f'해도 불러오기 실패: {exc}')
            self.root.focus_set()
            return
        self.map.use_chart(chart)
        self.chart_status.set(f'불러온 해도: {chart.label}  /  {chart.crs}')
        self._log(f'해도 전환: {chart.path.name}  /  CRS {chart.crs}  /  GPS 궤적 유지')
        self.root.focus_set()

    def _restore_osm(self) -> None:
        self.map.use_chart(None)
        self.chart_status.set('기본지도: OpenStreetMap / GPS 궤적 최대 60분')
        self._log('기본지도(OSM) 복귀 · GNSS 궤적 및 선택 경로 유지')
        self.root.focus_set()

    def _log(self, message: str) -> None:
        self.log_text.configure(state='normal')
        self.log_text.insert('end', f'[{datetime.now():%H:%M:%S}] {message}\n')
        self._log_count += 1
        if self._log_count > 200:
            self.log_text.delete('1.0', '31.0')
            self._log_count -= 30
        self.log_text.see('end')
        self.log_text.configure(state='disabled')

    def _apply_coordinate_route(self) -> None:
        """Operator route-only feature, does not activate WP automatic navigation."""
        raw = self.coord_input.get('1.0', 'end-1c')
        try:
            points = parse_ordered_coordinates(raw, max_points=self.map.waypoints.max_points)
            self.map.replace_waypoints(points, fit=True)
        except ValueError as exc:
            messagebox.showerror('좌표 입력 오류', str(exc), parent=self.root)
            return
        self._log(f'좌표 입력 경로 적용 완료 · {len(points)}점 · 지도를 경로 영역에 맞춤')
        self.root.focus_set()

    def _wp_apply_gains(self) -> bool:
        try:
            gains=WPGains(kp=float(self.wp_kp.get()),kd=float(self.wp_kd.get()),
                          heading_kp=float(self.wp_hkp.get()),
                          heading_kd=float(self.wp_hkd.get()),
                          align_max_yaw_fraction=float(self.wp_align_pct.get())/100,
                          speed_limit=self.settings.speed_limit)
            self.wp.set_gains(gains)
        except (ValueError,OverflowError) as ex:
            messagebox.showerror('WP 게인 오류',str(ex))
            return False
        self._log('WP PD 게인 적용: 경로 P %.2f D %.2f / 헤딩 P %.2f D %.2f / 정렬 출력 %.0f%% · WP 유효반경 4m' %
                  (gains.kp,gains.kd,gains.heading_kp,gains.heading_kd,100*gains.align_max_yaw_fraction))
        return True

    def _corrected_heading(self, raw_yaw):
        return self.heading_calibration.correct(raw_yaw)

    def _heading_display(self):
        raw = self.latest_telemetry.yaw if self.latest_telemetry is not None else float('nan')
        if not math.isfinite(raw):
            self.heading_offset_info.set(
                f'INS 원본 --°  →  보정 --° · 적용 {self.heading_calibration.offset_deg:+.3f}°')
            return
        corrected = self._corrected_heading(raw)
        self.heading_offset_info.set(
            f'INS 원본 {raw:+.3f}°  →  보정 {corrected:+.3f}°  ·  {self.heading_calibration.offset_deg:+.3f}°')
        self.telemetry_vars['yaw'].set(f'{corrected:.3f}')

    def _apply_heading_offset(self) -> bool:
        # Do not update on each keystroke: only apply a validated operator action.
        try:
            wanted = parse_offset(self.heading_offset_input.get())
        except ValueError as exc:
            messagebox.showwarning('INS 헤딩 보정값', str(exc))
            return False
        old = self.heading_calibration.offset_deg
        if wanted == old:
            self._heading_display()
            return True
        # In automatic WP mode an offset change alters the measured heading
        # discontinuously. Cancel thrust BEFORE re-aligning to the CURRENT WP;
        # do not retain previous yaw derivative or the 3-second acceptance timer.
        wp_was_active = self.wp.active
        if wp_was_active and self._connected:
            neutral = manual_packet(0, 0, 0,
                self.settings.speed_limit, self.settings.speed_gain,
                self.controller.relay, self.controller.esc,
                reference_yaw=self.controller.measured_yaw, wp_active=True)
            self.transport.publish(neutral, immediate=True)
        self.heading_calibration.apply(wanted)
        self.controller.invalidate_yaw()  # Reset Manual heading reference/rate.
        raw = self.latest_telemetry.yaw if self.latest_telemetry is not None else float('nan')
        if math.isfinite(raw) and self.last_telemetry_at is not None and \
                time.monotonic() - self.last_telemetry_at <= 0.6:
            self.controller.set_measured_yaw(self._corrected_heading(raw))
        self._heading_display()
        if self.latest_telemetry is not None:
            t = self.latest_telemetry
            self.map.set_position(t.latitude, t.longitude,
                                  self._corrected_heading(t.yaw) if math.isfinite(t.yaw) else float('nan'))
        if wp_was_active:
            try:
                self.wp.realign_current_waypoint(self._wp_sample())
                self.wp_transition_text.set('헤딩 보정 변경 → 현재 WP 재정렬')
                self._wp_last_phase = None
            except ValueError as exc:
                self.wp.pause('헤딩 보정 변경 후 센서 유효성 확인 필요')
                self._log(f'WP 안전 정지: {exc}')
        self._log(f'INS 헤딩 보정 적용: {old:+.3f}° → {wanted:+.3f}° (원본 INS/NMEA 변경 없음)')
        # The 10 Hz raw telemetry remains immutable; add a calibration event.
        if self.recorder.recording:
            latest, age, points = self._record_context()
            self.recorder.event(f'INS_HEADING_OFFSET {old:+.3f}=>{wanted:+.3f} deg',
                                latest, telemetry_age_s=age, ordered_points=points)
        return True

    def _wp_sample(self):
        t=self.latest_telemetry
        if t is None or self.last_telemetry_at is None:
            return None
        # 2m WP acceptance is not reliable with longitude float32 (~1.4m LSB
        # at this test area). Only the companion B2 double-precision GNSS fix
        # may arm autonomous WP. Manual steering remains B1 compatible.
        fresh_precise = (self.precise_position is not None and
                         self.last_precise_at is not None and
                         time.monotonic()-self.last_precise_at < 0.8 and
                         self.precise_position.valid==ord('A'))
        if not fresh_precise:
            return NavSample(t.latitude,t.longitude,self._corrected_heading(t.yaw) if math.isfinite(t.yaw) else float('nan'),False,
                             self.last_telemetry_at,t.speed)
        return NavSample(self.precise_position.latitude,self.precise_position.longitude,
                         self._corrected_heading(t.yaw) if math.isfinite(t.yaw) else float('nan'),
                         t.satellites==ord('A'),self.last_precise_at,t.speed)

    def _wp_packet(self, step):
        return manual_packet(step.surge,step.sway,step.yaw,
                             self.settings.speed_limit,self.settings.speed_gain,
                             self.controller.relay,self.controller.esc,
                             reference_yaw=self.controller.measured_yaw,
                             wp_active=True)

    def _wp_start(self):
        if not self._connected or not self.controller.enabled:
            messagebox.showwarning('WP 시작', 'TCP 연결 및 MANUAL ON 이후 WP를 활성화하세요.')
            return
        if not self.controller.relay or not self.controller.esc:
            messagebox.showwarning('WP 시작','Relay와 ESC가 모두 ON인지 확인하세요.')
            return
        if not self._wp_apply_gains():
            return
        try:
            self.wp.start(list(self.map.waypoints.points),self._wp_sample())
        except ValueError as ex:
            messagebox.showwarning('WP 시작 불가',str(ex))
            return
        # Drop all manual axes, and transmit neutral before any new WP command.
        # New WPController.start() has already reset turn/PD/session state.
        self.controller.clear_keys()
        self.controller.step()
        self.transport.publish(self.controller.packet(), immediate=True)
        self._wp_choice_popup = False
        self._wp_last_index = self.wp.index
        self._wp_last_phase = self.wp.phase
        self._wp_transition_until = time.monotonic() + 2.5
        self.wp_status_text.set(f'▷ WP 1/{len(self.wp.points)} · 헤딩 우선 정렬')
        self.wp_state_text.set('새 경로 시작 · 현재 위치 기준')
        self.wp_transition_text.set('이전 경로/회전 보정 상태 초기화')
        self.wp_status_label.configure(fg=TEAL)
        self._log(f'WP 시작: {len(self.wp.points)}점 / 구간별 정지+±5° 3초 헤딩정렬 / Limit 3600')
        self._update_widgets()

    def _wp_stop(self):
        self.wp.stop('WP 운항 중지')
        self.controller.clear_keys()
        self.controller.step()
        if self._connected and self.controller.enabled:
            self.transport.publish(self.controller.packet(),immediate=True)
        self.wp_status_text.set('■ WP 중지 · 수동 조종 대기')
        self.wp_state_text.set('거리 -- m  |  XTE -- m  |  SOG -- kn')
        self.wp_transition_text.set('새 경로 입력 후 WP 시작 가능')
        self._wp_transition_until = 0.0
        self._wp_last_index = None
        self._wp_last_phase = None
        self._wp_choice_popup = False
        self.wp_status_label.configure(fg=DIM)
        self._log('WP 운항 중지 · 이전 구간/회전/PD 상태 초기화 · 추진기 중립')
        self._update_widgets()

    def _wp_choice(self):
        # No new motor command is sent before the user chooses.
        if not self.wp.awaiting_choice or self._exiting:
            return
        yes=messagebox.askyesno('WP 임무 완료',
            '마지막 WP까지 운항했습니다.\n\nWP 1 위치로 복귀해 경로를 반복할까요?\n\n예: WP1 복귀 후 반복   /   아니오: 임무 종료',
            parent=self.root)
        try:
            self.wp.decide(yes,self._wp_sample())
        except ValueError as ex:
            messagebox.showwarning('반복 불가',str(ex))
        self._wp_choice_popup=False
        self.wp_status_text.set('▶ WP 1/%d · 반복 운항' % len(self.wp.points) if self.wp.active else '■ WP 임무 종료')
        self.wp_transition_text.set('최종 WP 도착 → WP1 복귀' if self.wp.active else '최종 WP 도착 · 임무 종료')
        self._wp_transition_until = time.monotonic() + 3.0
        self._wp_last_index = self.wp.index if self.wp.active else None
        self._wp_last_phase = self.wp.phase if self.wp.active else None
        self._log('WP1 재진입 반복 선택' if self.wp.active else 'WP 임무 종료 선택')

    def _set_hold_mode(self) -> None:
        self.controller.set_heading_hold_enabled(self.hold_enabled.get())
        self.hold_info.set('헤딩 유지: INS 유효값 필요' if self.hold_enabled.get() else '헤딩 유지: OFF')
        self._log('INS 직진 헤딩 유지 ' + ('ON (INS가 없으면 자동 무보정)' if self.hold_enabled.get() else 'OFF'))
        self.root.focus_set()

    def _update_widgets(self) -> None:
        self._buttons['connect'].configure(state='disabled' if self._connected else 'normal')
        self._buttons['disconnect'].configure(state='normal' if self._connected else 'disabled')
        self._buttons['arm'].configure(state='normal' if self._connected else 'disabled',
                                        text='MANUAL OFF' if self.controller.enabled else 'MANUAL ON',
                                        bg='#dbeafe' if self.controller.enabled else TEAL,
                                        fg=TEXT if self.controller.enabled else WHITE)
        for key in ('relay','esc'):
            value = self.controller.relay if key == 'relay' else self.controller.esc
            self._buttons[key].configure(text=f'{key.upper()} {"ON" if value else "OFF"}',
                                          bg='#c6f6e8' if value else '#e2e8f0')
        for key, widget in self._key_panels.items():
            pressed = key in self.controller.pressed
            widget.configure(bg='#67e8b7' if pressed else '#eef2f7',
                             fg='#065f46' if pressed else TEXT)
        self.manual_text.set('●  WP ACTIVE' if self.wp.active else ('●  MANUAL ACTIVE' if self.controller.enabled else '●  MANUAL SAFE / OFF'))
        self.man_indicator.configure(fg=TEAL if self.controller.enabled else DIM)
        self._buttons['wp_start'].configure(state='disabled' if self.wp.active or self.wp.awaiting_choice else 'normal')

    def _connect(self) -> None:
        host = self.host.get().strip()
        try:
            port = int(self.port.get())
            if not host or port < 1 or port > 65535:
                raise ValueError
        except ValueError:
            messagebox.showerror('TCP 설정 오류', '서버 주소 또는 포트를 확인하세요.')
            return
        self._emergency_stop(log=False)
        self.last_telemetry_at = None
        self.latest_telemetry = None
        self.valid_yaw = False
        try:
            self.transport.connect(host, port)
            self.conn_text.set('연결 시도 중...')
            self._log(f'{host}:{port} TCP 접속 시도')
        except RuntimeError as exc:
            self._log(str(exc))

    def _disconnect(self) -> None:
        self._emergency_stop(log=False)
        self.transport.close()
        self._log('STOP 송신 요청 → 연결 해제')

    def _arm(self) -> None:
        if self.wp.active or self.wp.awaiting_choice:
            self._wp_stop()
        if self.controller.enabled:
            self._emergency_stop()
            return
        if not self._connected:
            self._log('먼저 TCP 연결을 수행하세요.')
            return
        if self.last_telemetry_at is None or time.monotonic() - self.last_telemetry_at > 3.0:
            self._log('B1 텔레메트리 수신이 없어 Manual 활성화를 차단했습니다.')
            messagebox.showwarning('텔레메트리 대기',
                                   '클라이언트로부터 B1 상태 패킷이 수신되어야 Manual ON이 가능합니다.')
            return
        if self.hold_enabled.get() and not self.valid_yaw:
            self._log('INS Yaw 미수신: Manual은 가능하지만 직진 헤딩 보정은 자동 비활성화')
        if not self._apply_settings(log=False):
            return
        self.controller.set_enabled(True)
        self.root.focus_set()
        self.transport.publish(self.controller.packet(), immediate=True)
        self._update_widgets()
        self._log('Manual ON · 전후진 선회 및 대각 이동 동시입력 가능')

    def _emergency_stop(self, log: bool = True) -> None:
        self.wp.stop('WP STOP')
        self.wp_status_text.set('WP OFF / 안전 정지')
        was_active = self.controller.enabled or bool(self.controller.pressed)
        self.controller.emergency_stop()
        self.controller.relay = False
        self.controller.esc = False
        for var in self.axis_vars.values():
            var.set('0')
        self.transport.publish(stop_packet(), immediate=True)
        self._update_widgets()
        if log and was_active:
            self._log('긴급 STOP · 조종 및 Relay/ESC 논리상태 초기화')

    def _apply_settings(self, log: bool = True) -> bool:
        try:
            settings = Settings(speed_limit=int(self.speed_limit.get()),
                                speed_gain=int(self.speed_gain.get()),
                                combined_yaw_ratio=float(self.yaw_ratio.get()) / 100.0,
                                interval_ms=self.settings.interval_ms,
                                hold_kp_ratio_per_degree=float(self.hold_strength.get()) / 100.0,
                                hold_kd_ratio_per_dps=self.settings.hold_kd_ratio_per_dps,
                                hold_max_ratio=self.settings.hold_max_ratio)
            settings.validate()
        except (ValueError, OverflowError) as exc:
            messagebox.showerror('설정 오류', str(exc))
            return False
        self.settings = settings
        self.controller.settings = settings
        self.controller.set_heading_hold_enabled(self.hold_enabled.get())
        if log:
            self._log(f'설정 적용: Limit {settings.speed_limit} / Gain {settings.speed_gain} '
                      f'/ 복합 보정 {settings.combined_yaw_ratio:.0%}'
                      f'/ INS 헤딩 P {settings.hold_kp_ratio_per_degree * 100:.1f}%/°')
        self.root.focus_set()
        return True

    def _toggle_relay(self) -> None:
        if self.wp.active or self.wp.awaiting_choice:
            self._wp_stop()
        if not self.controller.enabled or not self._connected:
            self._log('Relay는 연결 후 Manual ON 상태에서 변경할 수 있습니다.')
            return
        self.controller.relay = not self.controller.relay
        self.transport.publish(self.controller.packet(), immediate=True)
        self._update_widgets()
        self._log(f'Relay {"ON" if self.controller.relay else "OFF"}')

    def _toggle_esc(self) -> None:
        if self.wp.active or self.wp.awaiting_choice:
            self._wp_stop()
        if not self.controller.enabled or not self._connected:
            self._log('ESC는 연결 후 Manual ON 상태에서 변경할 수 있습니다.')
            return
        self.controller.esc = not self.controller.esc
        self.transport.publish(self.controller.packet(), immediate=True)
        self._update_widgets()
        self._log(f'ESC {"ON" if self.controller.esc else "OFF"}')

    def _key_down(self, event: tk.Event) -> None:
        if self.wp.active or self.wp.awaiting_choice:
            return
        if not self.controller.enabled or not self._connected:
            return
        if isinstance(event.widget, (tk.Entry, ttk.Entry, tk.Text, ttk.Spinbox)):
            return
        key = str(event.keysym).upper()
        if key in CONTROL_KEYS:
            was_pressed = key in self.controller.pressed
            self.controller.key_down(key)
            if not was_pressed and key in self.controller.pressed:
                self._log(f'키 입력 +{key}')
            # Third and further held keys are intentionally ignored.
            self._update_widgets()

    def _key_up(self, event: tk.Event) -> None:
        if self.wp.active or self.wp.awaiting_choice:
            return
        key = str(event.keysym).upper()
        if key in CONTROL_KEYS:
            self.controller.key_up(key)
            # Drop released axes immediately rather than wait for the periodic tick.
            self.controller.step()
            self.transport.publish(self.controller.packet(), immediate=True)
            self._update_widgets()

    def _focus_out(self, event: tk.Event) -> None:
        if event.widget is self.root:
            self.root.after(70, self._check_focus)

    def _check_focus(self) -> None:
        if self._exiting or self.root.focus_get() is not None:
            return
        self._pause_motion_on_focus_loss()

    def _pause_motion_on_focus_loss(self) -> None:
        """Release keyboard motion without changing Manual / Relay / ESC state.

        When another application takes focus, Tk will not reliably receive the
        eventual KeyRelease event.  We therefore send a neutral-axis MANUAL
        packet immediately while preserving all arming / auxiliary states.
        This is not an E-stop; the explicit STOP and telemetry watchdog remain.
        """
        if not self.controller.enabled:
            return
        if getattr(getattr(self, 'wp', None), 'active', False) or getattr(getattr(self, 'wp', None), 'awaiting_choice', False):
            return  # Other-window work does not interrupt explicitly armed WP navigation.
        moving = bool(self.controller.pressed) or any((
            self.controller.surge, self.controller.sway, self.controller.heading))
        self.controller.clear_keys()
        self.controller.step()  # Reset axes and heading hold; preserve enable/Relay/ESC.
        if moving:
            self.transport.publish(self.controller.packet(), immediate=True)
            self._update_widgets()
            self._log('창 포커스 이탈 → 키 입력만 해제 (Manual / Relay / ESC 유지)')

    def _show_wp_progress(self, step) -> None:
        """Status-only presentation; cannot alter guidance or motor packets."""
        now = time.monotonic()
        total = len(self.wp.points)
        no = step.waypoint_number or self.wp.index+1
        no = max(1,min(no,total)) if total else 0
        phase = self.wp.phase
        if self.wp.active and self._wp_last_index is not None and self.wp.index > self._wp_last_index:
            arrived = self._wp_last_index+1
            self.wp_transition_text.set(f'✓ WP{arrived} 도착 → WP{no} 목표')
            self._wp_transition_until=now+3.5
            self._log(f'WP{arrived} 도착 · 다음 목표 WP{no}')
        elif self._wp_last_phase is not None and phase != self._wp_last_phase:
            desc={'brake':'감속·정지','align':'선수각 정렬','follow':'이동 재개'}.get(phase,phase)
            self.wp_transition_text.set(f'WP{no} · {desc}')
            self._wp_transition_until=now+2.5
            self._log(f'WP{no} 제어 단계 전환: {desc}')
        elif now >= self._wp_transition_until:
            self.wp_transition_text.set('2m WP 도달 / 3m 초과시 헤딩 복귀 / Limit 3600')
        self._wp_last_index = self.wp.index
        self._wp_last_phase = phase
        if not self.wp.active:
            if self.wp.awaiting_choice:
                self.wp_status_text.set(f'✓ WP {total}/{total} 도착 · 선택 대기')
                self.wp_transition_text.set('WP1 반복 / 임무 종료 선택 필요')
                self.wp_status_label.configure(fg='#b45309')
            else:
                self.wp_status_text.set('■ WP 안전 중지')
                self.wp_transition_text.set(step.status)
                # Never disguise a cross-track emergency stop as a sensor failure.
                # The true controller reason is carried in the terminal WPStep.
                self.wp_state_text.set('추진 명령 중립 · ' + step.status)
                self.wp_status_label.configure(fg=DANGER)
            return
        if phase == 'brake':
            state='감속·정지 중'
        elif phase == 'align':
            state='헤딩 정렬 중'
        elif '재정렬' in step.status:
            state='헤딩 이탈 · 재정렬'
        elif step.status == '경로 복귀':
            state='경로 복귀 중'
        elif '시간 초과' in step.status:
            state='정렬 초과 · 저속 출발'
        else:
            state='이동 중'
        self.wp_status_text.set(f'▶ WP {no}/{total} · {state}')
        sog = (self.latest_telemetry.speed if self.latest_telemetry is not None else None)
        speed_txt = f'{sog:.2f} kn' if sog is not None and math.isfinite(sog) else '-- kn'
        if phase == 'align' and self.wp.turn_heading is not None:
            err = self.wp.angle_error(self.wp.turn_heading,self.controller.measured_yaw) if hasattr(self.wp,'angle_error') else ((self.wp.turn_heading - self.controller.measured_yaw + 180)%360-180)
            self.wp_state_text.set(f'목표 {self.wp.turn_heading:.0f}° · 오차 {err:+.1f}° · 회전 CMD {step.yaw:+d}')
        else:
            self.wp_state_text.set(f'거리 {step.distance_m:.1f}m · XTE {step.xte_m:+.2f}m · {speed_txt}')
        self.wp_status_label.configure(fg=('#b45309' if phase in ('brake','align') else
                                           DANGER if abs(step.xte_m)>self.wp.gains.xte_target_m else TEAL))

    def _wp_sensor_snapshot(self) -> str:
        """Report B1/B2 timing separately; they can fail independently."""
        now=time.monotonic()
        def age(last):
            return '--' if last is None else f'{max(0.0, now-last):.3f}s'
        status=(chr(self.precise_position.valid) if self.precise_position is not None
                and self.precise_position.valid in (65,86) else '?')
        return (f'B1_age={age(self.last_telemetry_at)} '
                f'B2_age={age(self.last_precise_at)} '
                f'B2_flag={status} INS_yaw_valid={int(self.valid_yaw)}')

    def _control_tick(self) -> None:
        if self._exiting:
            return
        if self.controller.enabled and (self.last_telemetry_at is None or
                                         time.monotonic() - self.last_telemetry_at > 3.0):
            self._emergency_stop(log=False)
            self._log('B1 텔레메트리 3초 이상 끊김 → 자동 STOP')
        if self.last_telemetry_at is None or time.monotonic()-self.last_telemetry_at > 0.6:
            self.controller.invalidate_yaw()
        # Autonomous navigation owns the 3 axes only while explicitly active.
        # Existing ManualController / camera / logging / TCP heartbeat untouched.
        if self.wp.active:
            prior_phase = self.wp.phase
            prior_target_heading = self.wp.current_target_heading
            step=self.wp.step(self._wp_sample())
            self._last_wp_step = dict(phase=self.wp.phase if self.wp.active else prior_phase,wp=step.waypoint_number,
                                      status=step.status,cte=step.xte_m,
                                      distance=step.distance_m,surge=step.surge,
                                      sway=step.sway,yaw=step.yaw)
            self._show_wp_progress(step)
            if 'WP 헤딩 정렬 시간 초과' in step.status:
                self._log('WP 정렬 제한시간 초과: 다음 WP 저속 경로추종 자동 재개')
            for name,v in zip(('surge','sway','heading'),(step.surge,step.sway,step.yaw)):
                self.axis_vars[name].set(str(v))
            if self._connected:
                self.transport.publish(self._wp_packet(step) if self.wp.active
                                       else self.controller.packet(), immediate=not self.wp.active)
            if not self.wp.active:
                # Control output was neutralized above. Persist the ACTUAL stop
                # reason even if the 10-Hz logger ticks after WP becomes inactive.
                sensor_summary = self._wp_sensor_snapshot()
                self._log(f'{step.status} | {sensor_summary}')
                if self.recorder.recording:
                    try:
                        latest, age, points = self._record_context()
                        self.recorder.wp_snapshot(
                            step=self._last_wp_step,
                            target_heading=(self.wp.current_target_heading
                                if self.wp.current_target_heading is not None else prior_target_heading),
                            measured_heading=(self._corrected_heading(latest.yaw)
                                if latest is not None and math.isfinite(latest.yaw) else None),
                            limit=self.settings.speed_limit)
                        self.recorder.event('WP_STOP: ' + step.status + ' | ' + sensor_summary,
                            latest,telemetry_age_s=age,ordered_points=points)
                    except OSError as exc:
                        self._logging_failed(exc)
            self.root.after(self.settings.interval_ms,self._control_tick)
            return
        if self.wp.awaiting_choice:
            self.wp_status_text.set(f'✓ WP {len(self.wp.points)}/{len(self.wp.points)} 도착 · 선택 대기')
            self.wp_state_text.set('추진 중립 · WP1 복귀 / 임무 종료 선택')
            self.wp_transition_text.set('모든 경유점 운항 완료')
            self.wp_status_label.configure(fg='#b45309')
            self.controller.clear_keys()
            self.controller.step()
            if self._connected:
                self.transport.publish(self.controller.packet(),immediate=True)
            if not self._wp_choice_popup:
                self._wp_choice_popup=True
                self.root.after(10,self._wp_choice)
            self.root.after(self.settings.interval_ms,self._control_tick)
            return
        self.controller.step()
        self.hold_info.set('헤딩 유지: ' + self.controller.hold_status)
        for name in self.axis_vars:
            self.axis_vars[name].set(str(getattr(self.controller, name)))
        if self._connected:
            self.transport.publish(self.controller.packet())
        self.root.after(self.settings.interval_ms, self._control_tick)

    def _poll_network(self) -> None:
        if self._exiting:
            return
        latest = None
        for kind, value in self.transport.poll_events():
            if kind == 'connected':
                host, port = value
                self._connected = True
                self.conn_text.set(f'● 연결됨 · {host}:{port}')
                self.status_badge.configure(fg='#86efac')
                self._log('TCP 연결됨 · B1 텔레메트리 수신 대기')
                self._update_widgets()
            elif kind == 'disconnected':
                self._connected = False
                self._emergency_stop(log=False)
                self.last_telemetry_at = None
                self.latest_telemetry = None
                self.precise_position = None
                self.last_precise_at = None
                self.valid_yaw = False
                self.controller.invalidate_yaw()
                self.conn_text.set('● 미연결')
                self.status_badge.configure(fg='#fca5a5')
                self._log('TCP 연결 해제 · 조종 비활성화')
                self._update_widgets()
            elif kind == 'error':
                self._log(str(value))
                if not self.transport.connected:
                    self.conn_text.set('연결 오류')
            elif kind == 'telemetry':
                latest = value
            elif kind == 'precise':
                self.precise_position = value
                self.last_precise_at = time.monotonic()
        if latest is not None:
            # Reflect exact NMEA coordinates in GUI, track, and recording.
            if (self.precise_position is not None and self.last_precise_at is not None
                    and time.monotonic()-self.last_precise_at<0.8
                    and self.precise_position.valid==ord('A')):
                latest = replace(latest, latitude=self.precise_position.latitude,
                                 longitude=self.precise_position.longitude)
            self.latest_telemetry = latest
            self.last_telemetry_at = time.monotonic()
            self.valid_yaw = math.isfinite(latest.yaw)
            if self.valid_yaw:
                self.controller.set_measured_yaw(self._corrected_heading(latest.yaw))
            else:
                self.controller.invalidate_yaw()
            self.map.set_position(latest.latitude, latest.longitude,
                                  self._corrected_heading(latest.yaw) if self.valid_yaw else float('nan'))
            for key, var in self.telemetry_vars.items():
                val = getattr(latest, key)
                var.set(str(val) if key == 'satellites'
                        else display_float(val, 7 if key in ('latitude', 'longitude') else 3))
            self._heading_display()  # Yaw GUI uses corrected heading; log.txt stores raw.
        self.root.after(70, self._poll_network)

    def _record_context(self):
        age = (time.monotonic() - self.last_telemetry_at
               if self.last_telemetry_at is not None else None)
        # Do not silently pass a very old B1 packet off as a live measurement.
        telemetry = self.latest_telemetry if age is not None and age <= 3.0 else None
        return telemetry, age, list(self.map.waypoints.points)

    def _waypoint_changed(self, action, points, changed) -> None:
        if self.wp.active or self.wp.awaiting_choice:
            self._wp_stop()  # route edits must never redirect an armed controller silently
        self.waypoint_status.set(f'선택점 {len(points)}개')
        if action == 'REPLACE':
            self._log(f'지도 경로 좌표 입력: {len(points)}점 교체')
            detail = f'WAYPOINT_REPLACE {len(points)}'
        elif changed is not None:
            self._log(f'지도 경로 {action} · {changed[0]:.7f}, {changed[1]:.7f} · 총 {len(points)}점')
            detail = f'WAYPOINT_{action} {changed[0]:.7f},{changed[1]:.7f}'
        else:
            self._log('지도 경로 전체 삭제')
            detail = 'WAYPOINT_CLEAR'
        if self.recorder.recording:
            try:
                latest, age, _ = self._record_context()
                self.recorder.event(detail, latest, telemetry_age_s=age, ordered_points=points)
            except OSError as exc:
                self._logging_failed(exc)

    def _toggle_recording(self) -> None:
        if self.recorder.recording:
            try:
                old_path = self.recorder.stop()
                self._log(f'10 Hz 로그 저장 완료 · {old_path} / {self.recorder.count} samples')
            except OSError as exc:
                self._log(f'로그 종료 오류: {exc}')
            self._update_log_widgets()
            return
        try:
            path = self.recorder.start()
            latest, age, points = self._record_context()
            self.recorder.event('RECORDING_START', latest, telemetry_age_s=age, ordered_points=points)
            self._log(f'10 Hz 로그 기록 시작 · {path}')
        except OSError as exc:
            self._logging_failed(exc)
            return
        self._update_log_widgets()
        self.root.focus_set()

    def _update_log_widgets(self) -> None:
        if self.recorder.recording:
            self._buttons['record'].configure(text='■  LOG 종료', bg='#fee2e2', fg='#991b1b')
            self.log_status.set(f'● REC 10 Hz · {self.recorder.count} samples · 날짜/시간/log.txt')
        else:
            self._buttons['record'].configure(text='●  LOG 시작', bg='#dcfce7', fg='#166534')
            self.log_status.set('● 기록 대기  /  10 Hz  ·  날짜/시간/log.txt')

    def _logging_failed(self, exc: Exception) -> None:
        try: self.recorder.stop()
        except OSError: pass
        self._update_log_widgets()
        self._log(f'로그 저장 실패: {exc}')
        messagebox.showerror('로그 저장 오류', f'로그 기록이 중지되었습니다.\n{exc}')

    def _logging_tick(self) -> None:
        if self._exiting:
            return
        if self.recorder.recording:
            try:
                latest, age, points = self._record_context()
                if self.recorder.sample_due(time.monotonic(), latest,
                                            telemetry_age_s=age, ordered_points=points):
                    if self.wp.active and self._last_wp_step is not None:
                        self.recorder.wp_snapshot(
                            step=self._last_wp_step,
                            target_heading=(self.wp.current_target_heading
                                if self.wp.current_target_heading is not None else prior_target_heading),
                            measured_heading=(self._corrected_heading(latest.yaw)
                                              if latest is not None and math.isfinite(latest.yaw) else None),
                            limit=self.settings.speed_limit)
                    self._update_log_widgets()
            except OSError as exc:
                self._logging_failed(exc)
        self.root.after(25, self._logging_tick)

    def _open_log_directory(self) -> None:
        folder = self.recorder.path.parent if self.recorder.path else self.recorder.base_dir
        folder.mkdir(parents=True, exist_ok=True)
        try:
            if os.name == 'nt':
                os.startfile(str(folder))  # type: ignore[attr-defined]
            elif sys.platform == 'darwin':
                subprocess.Popen(['open', str(folder)])
            else:
                subprocess.Popen(['xdg-open', str(folder)])
        except (OSError, ValueError) as exc:
            self._log(f'폴더 위치: {folder} ({exc})')

    def _exit(self) -> None:
        try:
            self.recorder.stop()
        except OSError as exc:
            self._log(f'로그 종료 오류: {exc}')
        self._emergency_stop(log=False)
        self.transport.close()
        self.camera_manager.stop()
        self._exiting = True
        self.root.after(160, self.root.destroy)


def main() -> None:
    root = tk.Tk()
    OperatorApp(root)
    root.mainloop()


if __name__ == '__main__':
    main()
