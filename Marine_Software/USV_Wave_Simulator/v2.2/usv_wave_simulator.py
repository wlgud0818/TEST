#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""USV three-rotational-DOF wave response teaching simulator.

The body-fixed origin is constrained in surge/sway/heave; only roll/pitch/yaw
are integrated. The GUI may optionally show a DISPLAY-ONLY vertical wave-follow
translation. This is NOT a modeled heave degree of freedom. With nonzero forward speed, the origin of the *moving frame*
travels through the wave field at constant U (not physically station-kept).

Physics: one linear deep-water Airy regular wave + simplified Froude-Krylov
moments + hydrostatic restoring (roll/pitch) + linear damping. NOT a 6-DOF
seakeeping solver or a vessel-validated RAO prediction.
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
from pathlib import Path
import math
import sys
from typing import Literal

import numpy as np

G = 9.80665
RHO_WATER = 1025.0
# Representative HEIGHT in each WMO code 3700 bin, *not* independently
# observed significant wave height. A single regular wave of this height
# is used as a simple deterministic proxy for a sea state.
HULL_TYPES = {
    "vessel": "Vessel (Monohull / 단동선)",
    "catamaran": "Catamaran (Twin Hull / 쌍동선)",
}

SEA_STATES = {
    0: ("Calm", 0.000, (0.00, 0.00)),
    1: ("Rippled", 0.050, (0.00, 0.10)),
    2: ("Smooth", 0.300, (0.10, 0.50)),
    3: ("Slight", 0.875, (0.50, 1.25)),
    4: ("Moderate", 1.875, (1.25, 2.50)),
    5: ("Rough", 3.250, (2.50, 4.00)),
    6: ("Very rough", 5.000, (4.00, 6.00)),
}


@dataclass(frozen=True)
class Params:
    length: float = 2.0       # length overall approx. waterplane, m
    beam: float = 1.2         # width approx. waterplane, m
    mass: float = 200.0       # total vessel mass including payload (kg)
    hull_type: Literal["vessel", "catamaran"] = "vessel"
    sea_state: int = 3
    speed: float = 0.0        # constant forward speed, m/s
    direction: float = 45.0   # wave PROPAGATION direction rel. +bow, deg
    duration: float = 60.0    # s
    dt: float = 0.02          # s

    def validate(self):
        if not 0.5 <= self.length <= 30:
            raise ValueError("선체 길이는 0.5~30 m 범위여야 합니다.")
        if not 0.3 <= self.beam <= 15:
            raise ValueError("선체 폭은 0.3~15 m 범위여야 합니다.")
        if not 5 <= self.mass <= 100000:
            raise ValueError("USV 중량(질량)은 5~100,000 kg 범위여야 합니다.")
        if self.hull_type not in HULL_TYPES:
            raise ValueError("선체 형식은 vessel 또는 catamaran만 지원합니다.")
        if self.sea_state not in SEA_STATES:
            raise ValueError("Sea State는 0~6만 지원합니다.")
        if not 0 <= self.speed <= 15:
            raise ValueError("속도는 0~15 m/s 범위여야 합니다.")
        if not 0 <= self.direction <= 360:
            raise ValueError("파향은 0~360도 범위여야 합니다.")
        if not 1 <= self.duration <= 600:
            raise ValueError("시뮬레이션 길이는 1~600초여야 합니다.")
        if not 0.005 <= self.dt <= 0.1:
            raise ValueError("적분 시간간격은 0.005~0.1초여야 합니다.")


@dataclass
class Model:
    p: Params
    wave_height: float
    period: float
    wavelength: float
    omega: float
    omega_encounter: float
    k: float
    beta: float
    draft: float
    height: float
    demihull_width: float    # one hull width for catamaran, overall beam for monohull
    hull_center_offset: float  # half distance between twin hull centers, m
    waterplane_area: float
    gm_roll: float
    gm_pitch: float
    inertia: np.ndarray   # kg m^2, roll/pitch/yaw
    stiffness: np.ndarray  # N m/rad (yaw = 0)
    damping: np.ndarray    # N m s/rad
    m_cos: np.ndarray      # wave moment harmonic cosine amplitude, N m
    m_sin: np.ndarray      # wave moment harmonic sine amplitude, N m
    caveats: tuple[str, ...]

    def moment(self, time):
        """Airy wave-excitation moments about x (roll), y (pitch), z (yaw)."""
        phase = self.omega_encounter * time
        return self.m_cos * np.cos(phase) + self.m_sin * np.sin(phase)

    def elevation_world(self, x, y, time):
        """Earth-fixed incident wave; independent of vessel speed U, metres.

        x and y are fixed positions in the undisturbed sea reference frame.
        """
        a = 0.5 * self.wave_height
        return a * np.cos(self.k * (x * np.cos(self.beta) + y * np.sin(self.beta))
                          - self.omega * time)

    def elevation(self, x, y, time):
        """Incident wave relative to a vessel translating at constant +x speed.

        At vessel-relative (x,y), the corresponding fixed-world x position is
        x + U*t, so the wave is sampled at the correct moving position. This
        reduces exactly to the encounter-frequency expression.
        """
        return self.elevation_world(np.asarray(x) + self.p.speed * np.asarray(time),
                                    y, time)


def build_model(p: Params) -> Model:
    p.validate()
    _, wave_height, _ = SEA_STATES[p.sea_state]
    beta = math.radians(p.direction)
    # Period is a MODELING ASSUMPTION, not entailed by WMO state code.
    # Representative deep-water steepness H/lambda = 1/35.
    wavelength = 35.0 * wave_height if wave_height > 0 else 0.0
    period = math.sqrt(2 * math.pi * wavelength / G) if wavelength else math.inf
    k = 2 * math.pi / wavelength if wavelength else 0.0
    omega = math.sqrt(G * k) if k else 0.0
    omega_e = omega - k * p.speed * math.cos(beta)

    # Hydrostatic approximation. Length/beam are the overall vessel dimensions.
    # For twin hulls, each pontoon occupies 30% of overall beam and is centered
    # symmetrically. There is NO hydrodynamic hull-hull interference model.
    if p.hull_type == "catamaran":
        demihull_width = 0.30 * p.beam
        offset = 0.5 * (p.beam - demihull_width)
        hull_centers = (-offset, offset)
        widths = (demihull_width, demihull_width)
        block_coefficient = 0.68   # demi-hull submerged block coefficient, assumed
        waterplane_coefficient = 0.90
    else:
        demihull_width = p.beam
        offset = 0.0
        hull_centers = (0.0,)
        widths = (p.beam,)
        block_coefficient = 0.72
        waterplane_coefficient = 0.82

    full_hull_footprint = sum(p.length * w for w in widths)
    displacement_volume = p.mass / RHO_WATER
    draft = displacement_volume / (full_hull_footprint * block_coefficient)
    height = max(0.35, 0.40 * p.beam, 1.5 * draft)
    # Estimated CG is relative to the keel, rather than supplied by CAD.
    kg_above_keel = 0.72 * draft
    kb_above_keel = 0.50 * draft

    # Parallel-axis theorem for twin-hull transverse waterplane inertia:
    # Ixx = sum(Cwp*(L*b^3/12 + L*b*y_center^2)).
    wp_ixx = waterplane_coefficient * sum(
        p.length * (w**3 / 12.0 + w * yc**2)
        for w, yc in zip(widths, hull_centers)
    )
    wp_iyy = waterplane_coefficient * sum(w * p.length**3 / 12.0 for w in widths)
    waterplane_area = waterplane_coefficient * full_hull_footprint
    gm_roll = kb_above_keel + wp_ixx / displacement_volume - kg_above_keel
    gm_pitch = kb_above_keel + wp_iyy / displacement_volume - kg_above_keel
    if gm_roll <= 0 or gm_pitch <= 0:
        raise ValueError("가정한 복원안정성이 부족합니다. 중량/폭/길이를 조정하세요.")

    # Mass inertia approximation. For catamarans, account for the offset of
    # the two demi-hull mass centers and some cross-deck mass (75% / 25%).
    x_variance = p.length**2 / 12.0
    z_variance = height**2 / 12.0
    if p.hull_type == "catamaran":
        y_variance = (0.75 * (offset**2 + demihull_width**2 / 12.0)
                      + 0.25 * p.beam**2 / 12.0)
    else:
        y_variance = p.beam**2 / 12.0
    inertia = p.mass * np.array([
        1.25 * (y_variance + z_variance),
        1.25 * (x_variance + z_variance),
        1.35 * (x_variance + y_variance),
    ])
    stiffness = p.mass * G * np.array([gm_roll, gm_pitch, 0.0])
    damping = np.array([
        2.0 * 0.18 * math.sqrt(inertia[0] * stiffness[0]),
        2.0 * 0.22 * math.sqrt(inertia[1] * stiffness[1]),
        inertia[2] / 2.0,  # yaw has no hydrostatic yaw restoring moment
    ])

    # Integrate wave excitation over an assumed rectangular waterplane.
    # Hydrostatic vertical load: dFz = rho*g*Cwp*eta(x,y)*dA.
    # Linear roll/pitch restoring is modeled separately by m*g*GM.
    # Horizontal FK pressure gradient integrated over the draft:
    # f_h(x,y) dA = rho*g*a*(1-exp(-k*draft))*[cos beta,sin beta]
    #              *sin(k*(x*cos beta+y*sin beta)-omega_e*t)*dA.
    # Yaw moment = integral (x*f_y-y*f_x). The yaw excitation tends to
    # zero in head/beam seas for a symmetric rectangular waterplane.
    # Approximate wave pressure on one waterplane (mono) or on TWO separated
    # waterplanes (catamaran); no artificial forcing in the tunnel gap.
    nx, ny = 40, 28 if p.hull_type == "vessel" else 20
    x = (np.arange(nx) + 0.5) * (p.length / nx) - p.length / 2
    grids_x, grids_y, grid_areas = [], [], []
    for ycenter, width in zip(hull_centers, widths):
        dy = width / ny
        y = (np.arange(ny) + 0.5) * dy - width / 2 + ycenter
        xx_h, yy_h = np.meshgrid(x, y, indexing="ij")
        grids_x.append(xx_h.ravel())
        grids_y.append(yy_h.ravel())
        grid_areas.append(np.full(xx_h.size, (p.length / nx) * dy))
    xx = np.concatenate(grids_x)
    yy = np.concatenate(grids_y)
    areas = np.concatenate(grid_areas)
    phi = k * (xx * math.cos(beta) + yy * math.sin(beta))
    c, s = np.cos(phi), np.sin(phi)
    a = 0.5 * wave_height
    vertical = RHO_WATER * G * waterplane_coefficient * a * areas
    yaw_coeff = (RHO_WATER * G * block_coefficient * a
                 * (1.0 - math.exp(-k * draft)) * areas)
    moment_cos = np.array([
        np.sum(vertical * yy * c),
        -np.sum(vertical * xx * c),
        np.sum(yaw_coeff * (xx * math.sin(beta) - yy * math.cos(beta)) * s),
    ])
    moment_sin = np.array([
        np.sum(vertical * yy * s),
        -np.sum(vertical * xx * s),
        -np.sum(yaw_coeff * (xx * math.sin(beta) - yy * math.cos(beta)) * c),
    ])

    caveats = ["규칙파 1성분·선형 복원·가정 질량관성/감쇠; 실제 RAO 예측이 아닙니다."]
    if p.hull_type == "catamaran":
        caveats.append("쌍동선: 두 선체의 간격과 수면적을 반영, 선체간 유체간섭은 미반영.")
    else:
        caveats.append("단동선: 사각 수선면 기반의 단순화된 선체 모델.")
    if wave_height / 2 > height - draft:
        caveats.append("파고에 비해 건현이 작아 침수·슬래밍 등 누락된 현상이 중요할 수 있습니다.")
    if draft > 0.7 * min(p.beam, p.length):
        caveats.append("추정 흘수가 선체 길이/폭 대비 과도합니다. 중량과 형상 가정을 확인하세요.")
    if abs(omega_e) < 0.06 and wave_height:
        caveats.append("조우주파수가 거의 0입니다. 파도에 상대적으로 정지한 경우입니다.")

    return Model(p, wave_height, period, wavelength, omega, omega_e,
                 k, beta, draft, height, demihull_width, offset,
                 waterplane_area, gm_roll, gm_pitch,
                 inertia, stiffness, damping,
                 moment_cos, moment_sin, tuple(caveats))


def simulate(model: Model):
    """Fixed-step RK4; output angles rad and angular rates rad/s."""
    p = model.p
    t = np.linspace(0.0, p.duration, int(round(p.duration / p.dt)) + 1)
    dt = t[1] - t[0]
    states = np.zeros((len(t), 6), dtype=np.float64)
    # Automatically substep fast-roll configurations (e.g. low-mass vessels)
    # so the RK4 step resolves the assumed natural periods.
    natural = np.sqrt(model.stiffness[:2] / model.inertia[:2])
    max_omega = max(float(np.max(natural)), abs(model.omega_encounter), 1e-9)
    n_sub = max(1, math.ceil(dt * max_omega * 30.0 / (2.0 * math.pi)))
    h = dt / n_sub
    inv_i = 1.0 / model.inertia

    def rhs(time, y):
        return np.concatenate((y[3:],
             (model.moment(time) - model.stiffness * y[:3]
              - model.damping * y[3:]) * inv_i))

    for i in range(len(t) - 1):
        y = states[i]
        for j in range(n_sub):
            ti = t[i] + j * h
            k1 = rhs(ti, y)
            k2 = rhs(ti + h / 2, y + h * k1 / 2)
            k3 = rhs(ti + h / 2, y + h * k2 / 2)
            k4 = rhs(ti + h, y + h * k3)
            y = y + h * (k1 + 2 * k2 + 2 * k3 + k4) / 6
        states[i + 1] = y
    if not np.isfinite(states).all():
        raise ArithmeticError("비정상 수치값이 발생했습니다. 시간간격과 선체 제원을 확인하세요.")
    return t, states


def csv_export(path, model, t, states):
    with open(path, "w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(["time_s", "roll_deg", "pitch_deg", "yaw_deg",
                    "roll_rate_deg_s", "pitch_rate_deg_s", "yaw_rate_deg_s",
                    "wave_elevation_center_m", "wave_elevation_world_origin_m"])
        angle_and_rate_deg = np.rad2deg(states)
        eta_encounter = model.elevation(0.0, 0.0, t)
        eta_world = model.elevation_world(0.0, 0.0, t)
        for time, values, ze, zw in zip(t, angle_and_rate_deg, eta_encounter, eta_world):
            w.writerow([f"{time:.4f}", *[f"{v:.8f}" for v in values],
                        f"{ze:.8f}", f"{zw:.8f}"])


def check_cases():
    cases = 0
    def check(x, msg):
        nonlocal cases
        cases += 1
        if not x:
            raise AssertionError(msg)
        print(f"[PASS] {msg}")

    m0 = build_model(Params(sea_state=0, duration=10))
    t0, s0 = simulate(m0)
    check(np.array_equal(s0, np.zeros_like(s0)), "Sea State 0 -> all angles remain exactly 0")
    check(m0.wave_height == 0 and m0.omega_encounter == 0,
          "Sea State 0 -> no wave excitation")

    oblique = build_model(Params(direction=45, sea_state=3, duration=35))
    _, so = simulate(oblique)
    check(np.max(np.abs(so[:, :3])) > 1e-5, "oblique waves excite rotational motion")
    check(np.max(np.abs(so[:, 2])) > 1e-6, "oblique waves can excite yaw")
    check(np.isfinite(so).all(), "all solutions finite")

    head = build_model(Params(direction=180, sea_state=3, duration=30))
    _, sh = simulate(head)
    check(np.max(np.abs(sh[:, 0])) < 1e-11, "head seas: symmetric roll = 0")
    check(np.max(np.abs(sh[:, 2])) < 1e-11, "head seas: symmetric yaw = 0")
    check(np.max(np.abs(sh[:, 1])) > 1e-6, "head seas: pitch response exists")

    beam = build_model(Params(direction=90, sea_state=3, duration=30))
    _, sb = simulate(beam)
    check(np.max(np.abs(sb[:, 1])) < 1e-11, "beam seas: symmetric pitch = 0")
    check(np.max(np.abs(sb[:, 2])) < 1e-11, "beam seas: symmetric yaw = 0")
    check(np.max(np.abs(sb[:, 0])) > 1e-6, "beam seas: roll response exists")

    follow = build_model(Params(direction=0, speed=3.0))
    check(abs(follow.omega_encounter - (follow.omega - follow.k * 3)) < 1e-12,
          "forward speed: encounter frequency for following seas")
    ahead = build_model(Params(direction=180, speed=3.0))
    check(ahead.omega_encounter > ahead.omega, "forward speed: head seas increase encounter frequency")

    # The true sea surface cannot change when only the vessel's speed changes.
    # Check fixed-world points, not points moving along the vessel trajectory.
    m_still = build_model(Params(sea_state=3, speed=0, direction=45))
    m_fast = build_model(Params(sea_state=3, speed=10, direction=45))
    xx_test, yy_test = np.meshgrid(np.linspace(-3, 3, 9), np.linspace(-2, 2, 7))
    for ti in (0.0, 1.0, 3.17, 9.0):
        check(np.allclose(m_still.elevation_world(xx_test, yy_test, ti),
                          m_fast.elevation_world(xx_test, yy_test, ti), atol=1e-13),
              f"earth-fixed wave invariant under U=0/10 m/s at t={ti:g} s")
        check(np.allclose(m_fast.elevation(xx_test, yy_test, ti),
                          m_fast.elevation_world(xx_test + 10 * ti, yy_test, ti),
                          atol=1e-13),
              f"encounter wave equals sampling physical sea at moving hull, t={ti:g} s")
    check(abs(m_still.omega_encounter - m_fast.omega_encounter) > 0.1,
          "encounter frequency responds to vessel forward speed")
    t_still, y_still = simulate(m_still)
    t_fast, y_fast = simulate(m_fast)
    check(not np.allclose(y_still[:, :3], y_fast[:, :3]),
          "vessel rotational response can change while absolute sea remains invariant")

    mono = build_model(Params(hull_type="vessel", mass=200))
    cat = build_model(Params(hull_type="catamaran", mass=200))
    check(cat.draft > mono.draft, "at same mass and L/B twin hulls have greater assumed draft")
    check(cat.hull_center_offset > 0 and cat.demihull_width < mono.demihull_width,
          "twin-hull geometry has separated, narrower demi-hulls")
    check(not np.allclose(mono.stiffness, cat.stiffness),
          "monohull/twin-hull hydrostatic restoring differs")
    check(not np.allclose(mono.m_cos, cat.m_cos),
          "monohull/twin-hull wave excitation differs")
    light = build_model(Params(hull_type="catamaran", mass=54.211))
    check(light.draft < cat.draft, "decreasing catamaran mass reduces draft")
    check(not np.allclose(light.inertia, cat.inertia),
          "changing mass modifies the catamaran's moments of inertia")
    for hull_type in HULL_TYPES:
        h0 = build_model(Params(hull_type=hull_type, sea_state=0, duration=4))
        _, h0s = simulate(h0)
        check(np.array_equal(h0s, np.zeros_like(h0s)),
              f"{hull_type}: sea state 0 has zero motion")
        hh = build_model(Params(hull_type=hull_type, direction=180, duration=4))
        _, hhs = simulate(hh)
        check(np.max(np.abs(hhs[:, [0, 2]])) < 1e-11,
              f"{hull_type}: head wave symmetry -> no roll/yaw")

    total = 0
    for hull_type in HULL_TYPES:
        for ss in range(7):
            for d in (0, 45, 90, 135, 180, 270):
                for sp in (0, 2.5, 5):
                    m = build_model(Params(length=2, beam=1.2, mass=200,
                                           hull_type=hull_type, sea_state=ss,
                                           direction=d, speed=sp, duration=12))
                    _, s = simulate(m)
                    if not np.isfinite(s).all() or np.max(np.abs(s[:, :3])) > 1e4:
                        raise AssertionError(f"instability hull={hull_type} ss={ss} dir={d} speed={sp}")
                    total += 1
    check(True, f"{total} vessel/catamaran sea-state/direction/speed cases integrate stably")
    print(f"TESTS OK: {cases} assertions, {total} parameter combinations.")


def launch_app(smoke=False, screenshot=None):
    import tkinter as tk
    from tkinter import ttk, filedialog, messagebox
    import matplotlib
    matplotlib.use("TkAgg")
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
    from matplotlib.patches import Patch
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    class App:
        BG = "#0b1220"
        PANEL = "#101e31"
        FG = "#e2e8f0"
        MUTED = "#9ab0c8"
        COLORS = ("#22d3ee", "#fb923c", "#a78bfa")

        def __init__(self, root):
            self.root = root
            self.root.title("USV Wave Motion Simulator | Roll / Pitch / Yaw")
            self.root.geometry("1510x875")
            self.root.minsize(1100, 720)
            self.root.configure(bg=self.BG)
            self.playing = False
            self.index = 0
            self.job = None
            self.in_progress = False

            style = ttk.Style(root)
            style.theme_use("clam")
            style.configure("TFrame", background=self.BG)
            style.configure("Sidebar.TFrame", background=self.PANEL)
            style.configure("TLabel", background=self.PANEL,
                            foreground=self.FG, font=("Malgun Gothic", 10))
            style.configure("Title.TLabel", background=self.PANEL,
                            foreground="#f8fafc", font=("Malgun Gothic", 17, "bold"))
            style.configure("Hint.TLabel", background=self.PANEL,
                            foreground=self.MUTED, font=("Malgun Gothic", 9))
            style.configure("TButton", padding=8, font=("Malgun Gothic", 10))
            style.configure("TCombobox", fieldbackground="#eef2f7", padding=6)
            style.configure("TEntry", padding=6)

            shell = ttk.Frame(root)
            shell.pack(fill="both", expand=True)
            side = ttk.Frame(shell, style="Sidebar.TFrame", padding=17, width=300)
            side.pack(side="left", fill="y")
            side.pack_propagate(False)
            chart_box = tk.Frame(shell, bg=self.BG)
            chart_box.pack(side="right", fill="both", expand=True)

            ttk.Label(side, text="USV / WAVE", style="Title.TLabel").pack(anchor="w", pady=(0, 2))
            ttk.Label(side, text="3 rotational DOF · Airy regular wave", style="Hint.TLabel").pack(anchor="w", pady=(0, 16))
            self.vars = {
                "length": tk.StringVar(value="2.0"),
                "beam": tk.StringVar(value="1.2"),
                "mass": tk.StringVar(value="200.0"),
                "state": tk.StringVar(value="3"),
                "speed": tk.StringVar(value="0.0"),
                "direction": tk.StringVar(value="45"),
                "duration": tk.StringVar(value="60"),
            }
            ttk.Label(side, text="선체 형식 (Hull Type)").pack(anchor="w", pady=(5, 3))
            self.hull_choice = ttk.Combobox(side, state="readonly", values=list(HULL_TYPES.values()), width=28)
            self.hull_choice.current(0)
            self.hull_choice.pack(fill="x")
            self._field(side, "선체 길이 L (m)", "length")
            self._field(side, "선체 폭 B (m)", "beam")
            self._field(side, "USV 총중량 / 배수질량 (kg)", "mass")
            ttk.Label(side, text="Sea State (WMO 0~6)").pack(anchor="w", pady=(10, 3))
            state_options = [f"{i}  |  {SEA_STATES[i][0]}  ({SEA_STATES[i][2][0]:g}–{SEA_STATES[i][2][1]:g} m)"
                             for i in SEA_STATES]
            self.sea_choice = ttk.Combobox(side, state="readonly", values=state_options, width=28)
            self.sea_choice.current(3)
            self.sea_choice.pack(fill="x")
            self._field(side, "USV 전진속도 U (m/s)", "speed")
            ttk.Label(side, text="3D 파도 표시 좌표계").pack(anchor="w", pady=(10, 3))
            self.wave_view_options = (
                "해역 고정파 (속도와 무관)",
                "USV 추종파 (조우주파수)",
            )
            self.wave_choice = ttk.Combobox(side, state="readonly",
                                             values=self.wave_view_options, width=28)
            self.wave_choice.current(0)
            self.wave_choice.pack(fill="x")
            self.wave_choice.bind("<<ComboboxSelected>>", lambda event: self.render(self.index))
            ttk.Label(side, text="※ 고정파 화면은 선체의 전진 위치를 생략", style="Hint.TLabel").pack(anchor="w", pady=(2, 0))
            self._field(side, "파도 진행각 (deg)", "direction")
            ttk.Label(side, text="0°=순파 · 90°=횡파 · 180°=선수파", style="Hint.TLabel").pack(anchor="w", pady=(0, 3))
            self._field(side, "시뮬레이션 시간 (s)", "duration")

            # No extra physical DOF: view-only translation by local wave elevation.
            # OFF recreates the original fully heave-constrained rendering.
            self.visual_wave_follow = tk.BooleanVar(value=True)
            style.configure("TCheckbutton", background=self.PANEL,
                            foreground=self.FG, font=("Malgun Gothic", 9))
            style.map("TCheckbutton", background=[("active", self.PANEL)],
                      foreground=[("active", self.FG)])
            ttk.Checkbutton(side, text="파면 따라 떠 있는 모습 표시", 
                            variable=self.visual_wave_follow,
                            command=lambda: self.render(self.index)).pack(anchor="w", pady=(11, 0))
            ttk.Label(side, text="※ 화면 연출만 변경 · Heave 계산 없음", 
                      style="Hint.TLabel").pack(anchor="w", pady=(1, 1))

            btns = ttk.Frame(side, style="Sidebar.TFrame")
            btns.pack(fill="x", pady=(13, 8))
            ttk.Button(btns, text="적용 · 재계산", command=self.recalculate).pack(fill="x", pady=(0, 5))
            line = ttk.Frame(btns, style="Sidebar.TFrame")
            line.pack(fill="x")
            self.play_btn = ttk.Button(line, text="▶ 재생", command=self.toggle_play)
            self.play_btn.pack(side="left", expand=True, fill="x", padx=(0, 5))
            ttk.Button(line, text="↺ 처음", command=self.rewind).pack(side="left", expand=True, fill="x")
            ttk.Button(btns, text="CSV 결과 저장", command=self.save_csv).pack(fill="x", pady=(7, 0))

            self.progress = tk.DoubleVar(value=0)
            self.scrub = ttk.Scale(side, from_=0, to=100, variable=self.progress,
                                    command=self.seek)
            self.scrub.pack(fill="x", pady=(5, 0))
            self.clock = ttk.Label(side, text="t = 0.00 s", style="Hint.TLabel")
            self.clock.pack(anchor="w")
            self.stats = tk.Label(side, text="", bg=self.PANEL, fg=self.FG,
                                  font=("Consolas", 10), justify="left", anchor="w")
            self.stats.pack(fill="x", pady=(15, 6))
            self.notes = tk.Label(side, text="", bg=self.PANEL, fg=self.MUTED,
                                  font=("Malgun Gothic", 9), justify="left",
                                  anchor="nw", wraplength=260)
            self.notes.pack(fill="both", expand=True, pady=(4, 2))

            self.fig = Figure(figsize=(12.3, 7.7), dpi=100, facecolor=self.BG)
            gs = self.fig.add_gridspec(3, 2, width_ratios=[1.4, 1.0],
                                       left=0.04, right=0.98, bottom=0.11, top=0.92,
                                       wspace=0.20, hspace=0.27)
            self.ax3d = self.fig.add_subplot(gs[:, 0], projection="3d")
            self.axes = [self.fig.add_subplot(gs[i, 1]) for i in range(3)]
            self.canvas = FigureCanvasTkAgg(self.fig, master=chart_box)
            self.canvas.get_tk_widget().pack(fill="both", expand=True)
            self.root.protocol("WM_DELETE_WINDOW", self.on_close)
            self.recalculate(start_play=False)

        def _field(self, parent, label, name):
            ttk.Label(parent, text=label).pack(anchor="w", pady=(9, 3))
            if name == "mass":
                ttk.Spinbox(parent, textvariable=self.vars[name], from_=5, to=100000,
                            increment=1.0, width=28).pack(fill="x")
            else:
                ttk.Entry(parent, textvariable=self.vars[name], width=28).pack(fill="x")

        def recalculate(self, start_play=False):
            try:
                p = Params(length=float(self.vars["length"].get()),
                           beam=float(self.vars["beam"].get()),
                           mass=float(self.vars["mass"].get()),
                           hull_type=list(HULL_TYPES)[self.hull_choice.current()],
                           sea_state=int(self.sea_choice.get().split()[0]),
                           speed=float(self.vars["speed"].get()),
                           direction=float(self.vars["direction"].get()),
                           duration=float(self.vars["duration"].get()))
                model = build_model(p)
                t, states = simulate(model)
            except Exception as e:
                messagebox.showerror("입력 / 모델 오류", str(e), parent=self.root)
                return
            self.playing = bool(start_play)
            self.play_btn.configure(text="❚❚ 일시정지" if self.playing else "▶ 재생")
            self.model, self.t, self.states = model, t, states
            self.degrees = np.rad2deg(states[:, :3])
            self.index = 0
            self.scrub.configure(to=len(t) - 1)
            self._build_plot()
            self.render(0)
            if self.playing:
                self._queue()

        def _build_plot(self):
            self.ax3d.clear()
            ax = self.ax3d
            ax.set_facecolor(self.BG)
            ax.set_title(f"3D Wave / {self.model.p.hull_type.title()} (fixed sea reference)",
                         fontsize=12, color=self.FG, pad=18)
            for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
                axis.pane.fill = False
                axis.line.set_color(self.MUTED)
                axis.label.set_color(self.MUTED)
                axis.set_tick_params(colors=self.MUTED, labelsize=8)
            L, B = self.model.p.length, self.model.p.beam
            self.box_xy_range = max(L, B, min(self.model.wavelength * .20, 2.3 * L)) * 1.12
            bound = self.box_xy_range / 2
            self.wx, self.wy = np.meshgrid(np.linspace(-bound, bound, 27),
                                           np.linspace(-bound, bound, 27))
            self.water = None
            # Visible hull geometry matches the selected support footprint.
            # Monohull: one prism. Catamaran: two demi-hulls and a raised deck.
            parts = []  # (xlo, xhi, ylo, yhi, zlo, zhi)
            zlo = -self.model.draft
            zhi = self.model.height - self.model.draft
            if self.model.p.hull_type == "catamaran":
                hw = self.model.demihull_width / 2
                for yc in (-self.model.hull_center_offset, self.model.hull_center_offset):
                    parts.append((-L/2, L/2, yc-hw, yc+hw, zlo, zhi))
                deck_bottom = max(0.02, zhi - .16 * self.model.height)
                parts.append((-0.40*L, 0.30*L, -B/2, B/2, deck_bottom, zhi))
            else:
                parts.append((-L/2, L/2, -B/2, B/2, zlo, zhi))

            all_verts, all_faces, all_colors = [], [], []
            colors = ["#f59e0b", "#fbbf24", "#b45309", "#d97706", "#c2410c", "#ea580c"]
            for part_idx, (xlo, xhi, ylo, yhi, bottom, top) in enumerate(parts):
                offset_idx = len(all_verts)
                all_verts.extend([[xlo, ylo, bottom], [xhi, ylo, bottom],
                                  [xhi, yhi, bottom], [xlo, yhi, bottom],
                                  [xlo, ylo, top], [xhi, ylo, top],
                                  [xhi, yhi, top], [xlo, yhi, top]])
                faces = [[0, 1, 2, 3], [4, 5, 6, 7], [0, 1, 5, 4],
                         [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]]
                all_faces.extend([[offset_idx + idx for idx in f] for f in faces])
                all_colors.extend(colors if part_idx != 2 else ["#64748b"] * 6)
            self.verts = np.asarray(all_verts, dtype=float)
            self.faces = all_faces
            self.hull = Poly3DCollection([self.verts[face] for face in self.faces],
                                         facecolors=all_colors,
                                         edgecolors="#fed7aa", linewidths=0.8,
                                         alpha=.97, zsort="average")
            ax.add_collection3d(self.hull)
            self.bow, = ax.plot([], [], [], color="white", lw=3)
            ax.set_xlim(-bound, bound)
            ax.set_ylim(-bound, bound)
            zspan = max(.55, .5 * self.model.wave_height, self.model.height)
            ax.set_zlim(-zspan * 1.25, zspan * 1.4)
            ax.set_box_aspect((1.0, 1.0, .42), zoom=.94)
            ax.view_init(elev=27, azim=-65)
            ax.set_xlabel("Reference X / bow (m)", labelpad=6)
            ax.set_ylabel("Reference Y (m)", labelpad=6)
            ax.set_zlabel("z (m)", labelpad=5)

            self.lines, self.cursors, self.dots = [], [], []
            for i, (ax, name) in enumerate(zip(self.axes, ("ROLL", "PITCH", "YAW"))):
                ax.clear()
                ax.set_facecolor(self.PANEL)
                ax.spines[:].set_color("#334155")
                ax.tick_params(colors=self.MUTED, labelsize=9)
                ax.set_ylabel(f"{name}  [deg]", color=self.FG, fontsize=10)
                ax.grid(True, color="#334155", alpha=.65, linewidth=.65)
                (line,) = ax.plot(self.t, self.degrees[:, i], color=self.COLORS[i], lw=1.8)
                cursor = ax.axvline(self.t[0], color="white", ls="--", lw=1.0, alpha=.65)
                (dot,) = ax.plot([self.t[0]], [self.degrees[0, i]], 'o',
                                 ms=5, color=self.COLORS[i])
                vmax = float(np.max(np.abs(self.degrees[:, i])))
                pad = max(0.05, vmax * 1.25)
                ax.set_ylim(-pad, pad)
                ax.set_xlim(0, self.model.p.duration)
                self.lines.append(line)
                self.cursors.append(cursor)
                self.dots.append(dot)
            self.axes[-1].set_xlabel("Time (s)", color=self.FG)
            self.fig.suptitle(f"USV  •  {self.model.p.hull_type.title()}  •  Roll / Pitch / Yaw",
                              color=self.FG, fontsize=16, fontweight="bold", y=.985)
            self.canvas.draw_idle()

        @staticmethod
        def rotate(pts, angles):
            roll, pitch, yaw = angles
            cr, sr = math.cos(roll), math.sin(roll)
            cp, sp = math.cos(pitch), math.sin(pitch)
            cy, sy = math.cos(yaw), math.sin(yaw)
            rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
            ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
            rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
            return pts @ (rz @ ry @ rx).T

        def render(self, index):
            index = max(0, min(int(index), len(self.t) - 1))
            self.index = index
            time = self.t[index]
            ang = self.states[index, :3]
            # Visual selection ONLY. At a fixed world probe waves depend on
            # omega, not omega_encounter. In follow-ship view the wave is
            # sampled along the translating ship trajectory instead.
            # The fixed-sea view overlays the hull at the *display* origin;
            # its horizontal translation U*t is intentionally hidden. That
            # view is a comparison visualization, not an actual co-located
            # vessel/sea animation for U > 0.
            fixed_view = self.wave_choice.current() == 0
            wave_display = (self.model.elevation_world if fixed_view
                            else self.model.elevation)
            self.ax3d.set_title(
                f"3D Wave / {self.model.p.hull_type.title()}  "
                f"({'Earth-fixed sea' if fixed_view else 'Vessel-following sea'})",
                fontsize=12, color=self.FG, pad=18)
            self.ax3d.set_xlabel(
                "Earth-fixed X (m)" if fixed_view else "Ship-relative X (m)",
                labelpad=6)
            self.ax3d.set_ylabel(
                "Earth-fixed Y (m)" if fixed_view else "Ship-relative Y (m)",
                labelpad=6)
            z_view = (float(wave_display(0.0, 0.0, time))
                      if self.visual_wave_follow.get() else 0.0)
            self.last_visual_z = z_view  # useful for GUI regression test
            verts = self.rotate(self.verts, ang)
            verts[:, 2] += z_view
            self.hull.set_verts([verts[face] for face in self.faces])
            bow = self.rotate(np.array([[0, 0, self.model.height - self.model.draft + .04],
                                         [self.model.p.length/2, 0, self.model.height - self.model.draft + .04]]), ang)
            bow[:, 2] += z_view
            self.bow.set_data(bow[:, 0], bow[:, 1])
            self.bow.set_3d_properties(bow[:, 2])
            if self.water is not None:
                self.water.remove()
            wave_z = wave_display(self.wx, self.wy, time)
            self.last_wave_z = wave_z.copy()  # for cross-speed GUI regression
            self.water = self.ax3d.plot_surface(
                self.wx, self.wy, wave_z,
                rcount=26, ccount=26, color="#2dd4bf", alpha=.22,
                edgecolor="#164e63", lw=.20, shade=False)
            for i in range(3):
                self.cursors[i].set_xdata([time, time])
                self.dots[i].set_data([time], [self.degrees[index, i]])
            self.progress.set(index)
            self.clock.configure(text=f"t = {time:6.2f} / {self.model.p.duration:g} s")
            roll, pitch, yaw = self.degrees[index]
            self.stats.configure(text=(
                f"Roll   {roll:+8.3f}°   max {np.max(np.abs(self.degrees[:,0])):6.2f}°\n"
                f"Pitch  {pitch:+8.3f}°   max {np.max(np.abs(self.degrees[:,1])):6.2f}°\n"
                f"Yaw    {yaw:+8.3f}°   max {np.max(np.abs(self.degrees[:,2])):6.2f}°"))
            m = self.model
            period = "∞" if math.isinf(m.period) else f"{m.period:.2f}"
            encounter = abs(2 * math.pi / m.omega_encounter) if abs(m.omega_encounter) > 1e-9 else float('inf')
            enc_txt = "∞" if not math.isfinite(encounter) else f"{encounter:.2f}"
            frame_note = ("파도: 지구고정 파면(ω). 선체 전진 이동은 화면에서 생략.\n"
                          "※ U>0이면 선체/파도의 상대 위치를 정확히 그린 장면은 아님\n"
                          if fixed_view else
                          "파도: 선체 추종 좌표계(ωe), 상대 파속도 변함\n")
            self.notes.configure(text=(
                frame_note
                + ("3D: 파면 추종 연출 ON (동역학 아님)\n"
                   if self.visual_wave_follow.get() else
                   "3D: Heave 고정, 파도가 갑판 위로 통과 가능\n")
                + f"선체: {HULL_TYPES[m.p.hull_type]}\n"
                f"총중량: {m.p.mass:.3f} kg\n"
                f"대표 파고 H: {m.wave_height:.3f} m\n"
                f"가정 파주기 T: {period} s\n"
                f"조우주기 Te: {enc_txt} s\n"
                f"파장 λ: {m.wavelength:.2f} m\n"
                f"추정 흘수: {m.draft:.3f} m\n"
                f"수선면적: {m.waterplane_area:.3f} m²\n"
                f"복원높이 GM: {m.gm_roll:.2f} / {m.gm_pitch:.2f} m\n\n"
                + "\n".join("※ " + s for s in m.caveats)))
            self.canvas.draw_idle()

        def _queue(self):
            if self.job is None and self.playing:
                self.job = self.root.after(65, self._tick)

        def _tick(self):
            self.job = None
            if not self.playing:
                return
            # 65 ms frame interval with ~real-time animation, no wall clock accuracy guarantee.
            next_i = self.index + max(1, int(round(.065 / (self.t[1] - self.t[0]))))
            if next_i >= len(self.t):
                next_i = 0
            self.render(next_i)
            self._queue()

        def toggle_play(self):
            self.playing = not self.playing
            self.play_btn.configure(text="❚❚ 일시정지" if self.playing else "▶ 재생")
            if self.playing:
                self._queue()
            elif self.job is not None:
                self.root.after_cancel(self.job)
                self.job = None

        def rewind(self):
            self.render(0)

        def seek(self, value):
            if self.in_progress or not hasattr(self, 't'):
                return
            target = int(round(float(value)))
            if target != self.index:
                self.render(target)

        def save_csv(self):
            dest = filedialog.asksaveasfilename(defaultextension=".csv", parent=self.root,
                       initialfile="usv_wave_angles.csv",
                       filetypes=[("CSV", "*.csv")])
            if not dest:
                return
            try:
                csv_export(dest, self.model, self.t, self.states)
                messagebox.showinfo("내보내기 완료", f"CSV 저장: {dest}", parent=self.root)
            except Exception as e:
                messagebox.showerror("파일 저장 오류", str(e), parent=self.root)

        def on_close(self):
            self.playing = False
            if self.job is not None:
                self.root.after_cancel(self.job)
            self.root.destroy()

    root = tk.Tk()
    app = App(root)
    if smoke:
        # Show that a real Tk root, plots, widgets, rendering and animation work.
        root.update_idletasks()
        root.update()
        app.render(0)  # Wave crest is at vessel origin at t=0
        assert abs(app.last_visual_z - app.model.wave_height / 2) < 1e-10
        before = app.states.copy()
        app.visual_wave_follow.set(False)
        app.render(0)
        assert app.last_visual_z == 0.0
        app.visual_wave_follow.set(True)
        app.render(0)
        assert np.array_equal(app.states, before)  # view settings do not modify physics
        # At nonzero time fixed-world rendered water must be invariant to U.
        target_index = 170  # 3.4 s for dt=.02
        app.render(target_index)
        reference_water = app.last_wave_z.copy()
        app.vars["speed"].set("10.0")
        app.recalculate()
        app.render(target_index)
        assert np.allclose(app.last_wave_z, reference_water, atol=1e-13)
        assert app.model.p.speed == 10.0
        # But a moving observer (ship-follow view) sees a different wave.
        app.wave_choice.current(1)
        app.render(target_index)
        assert not np.allclose(app.last_wave_z, reference_water)
        app.wave_choice.current(0)
        app.vars["speed"].set("0.0")
        app.recalculate()
        app.render(0)
        root.update_idletasks()
        root.update()
        if screenshot:
            app.fig.savefig(screenshot, dpi=130, facecolor=app.fig.get_facecolor())
        # Actively select catamaran and change total mass; re-render GUI.
        app.hull_choice.current(1)
        app.vars["mass"].set("150.0")
        app.recalculate()
        assert app.model.p.hull_type == "catamaran" and app.model.p.mass == 150.0
        assert len(app.faces) == 18  # two pontoons + one bridge
        app.render(0)
        root.update_idletasks()
        root.update()
        if screenshot:
            path = Path(screenshot)
            app.fig.savefig(path.with_name(path.stem + "_catamaran" + path.suffix),
                            dpi=130, facecolor=app.fig.get_facecolor())
        app.toggle_play()
        root.update()
        app.toggle_play()
        app.on_close()
        print("[PASS] GUI smoke test: U-invariant fixed-world wave, differing vessel-follow waves, both hulls, mass, wave-follow toggle, playback")
    else:
        root.mainloop()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--self-test', action='store_true', help='run numerical regression tests')
    parser.add_argument('--gui-smoke-test', action='store_true', help='run Tk GUI smoke test (needs a display)')
    parser.add_argument('--screenshot', type=Path, default=None, help='save GUI figure during GUI smoke test')
    parser.add_argument('--export-demo', type=Path, default=None, help='generate a demo simulation CSV without GUI')
    parser.add_argument('--hull-type', choices=HULL_TYPES, default='vessel', help='used with --export-demo')
    parser.add_argument('--mass', type=float, default=200.0, help='total USV mass kg; used with --export-demo')
    args = parser.parse_args()
    if args.self_test:
        check_cases()
    elif args.gui_smoke_test:
        launch_app(smoke=True, screenshot=args.screenshot)
    elif args.export_demo:
        m = build_model(Params(hull_type=args.hull_type, mass=args.mass))
        t, states = simulate(m)
        csv_export(args.export_demo, m, t, states)
        print(f"[PASS] demo CSV {args.export_demo} ({len(t)} rows)")
    else:
        launch_app()

if __name__ == '__main__':
    main()