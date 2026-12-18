"""Shared utilities: project paths, config loading, ISA atmosphere, airfoil data,
and the design-state container passed between all pipeline modules."""
from __future__ import annotations

import copy
import json
import math
import os
from dataclasses import dataclass, field, asdict
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
CFG = ROOT / "config"
OUT = ROOT / "outputs"
WORK = ROOT / "work"
AIRFOILS = ROOT / "data" / "airfoils"
for _d in (OUT, WORK, AIRFOILS):
    _d.mkdir(parents=True, exist_ok=True)


def load_yaml(name: str) -> dict:
    with open(CFG / name, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def _plain(o):
    """Recursively convert numpy scalars/arrays to plain Python types for YAML/JSON."""
    if isinstance(o, dict):
        return {k: _plain(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_plain(v) for v in o]
    if isinstance(o, np.ndarray):
        return o.tolist()
    if hasattr(o, "item") and not isinstance(o, (str, bytes)):
        return o.item()
    return o


def save_yaml(obj, path: Path):
    with open(path, "w", encoding="utf-8") as f:
        yaml.safe_dump(_plain(obj), f, sort_keys=False, default_flow_style=None, width=120)


SPEC = load_yaml("mission_specs.yaml")
PATHS = load_yaml("system_paths.yaml")
G0 = SPEC["atmosphere"]["g"]


# ----------------------------------------------------------------------------- atmosphere
def isa(h: float) -> dict:
    """ISA troposphere (h in m). Returns rho, T, p, mu, a."""
    T0, p0, L, R, g = 288.15, 101325.0, 0.0065, 287.053, 9.80665
    T = T0 - L * h
    p = p0 * (T / T0) ** (g / (R * L))
    rho = p / (R * T)
    mu = 1.458e-6 * T ** 1.5 / (T + 110.4)          # Sutherland
    return dict(rho=rho, T=T, p=p, mu=mu, a=math.sqrt(1.4 * R * T))


def atm(key: str) -> dict:
    """Spec-mandated atmosphere at 'launch' | 'cruise' | 'ceiling' with speed of sound added."""
    a = dict(SPEC["atmosphere"][key])
    a["a"] = math.sqrt(1.4 * 287.053 * a["T_K"])
    return a


def rho_at(h: float) -> float:
    """Density anchored to the spec value at 2,400 m (ISA ratio elsewhere)."""
    return SPEC["atmosphere"]["launch"]["rho"] * isa(h)["rho"] / isa(2400.0)["rho"]


# ----------------------------------------------------------------------------- airfoils
def read_selig(path: Path):
    pts = []
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            s = line.split()
            if len(s) != 2:
                continue
            try:
                x, y = float(s[0]), float(s[1])
            except ValueError:
                continue
            if x > 1.5:  # Lednicer header counts
                continue
            pts.append((x, y))
    return np.array(pts)


def airfoil_upper_lower(xy: np.ndarray, n: int = 81):
    """Split Selig-ordered coordinates and resample upper/lower on cosine spacing."""
    i_le = int(np.argmin(xy[:, 0]))
    up = xy[: i_le + 1][::-1]
    lo = xy[i_le:]
    xc = 0.5 * (1 - np.cos(np.linspace(0, math.pi, n)))
    yu = np.interp(xc, up[:, 0], up[:, 1])
    yl = np.interp(xc, lo[:, 0], lo[:, 1])
    return xc, yu, yl


def airfoil_props(xy: np.ndarray) -> dict:
    xc, yu, yl = airfoil_upper_lower(xy, 201)
    t = yu - yl
    i = int(np.argmax(t))
    camber = 0.5 * (yu + yl)
    j = int(np.argmax(camber))
    # thin-airfoil zero-lift angle (Glauert integral)
    th = np.arccos(1 - 2 * xc)
    dz = np.gradient(camber, xc)
    a0 = -1 / math.pi * np.trapezoid(dz * (np.cos(th) - 1), th)
    return dict(t_c=float(t[i]), x_t=float(xc[i]), camber=float(camber[j]), x_camber=float(xc[j]),
                alpha0_thin_deg=float(np.degrees(a0)), area_c2=float(np.trapezoid(t, xc)))


def write_af_file(xy: np.ndarray, name: str, path: Path):
    """Write a resampled, Selig-ordered .dat (TE upper -> LE -> TE lower) readable by OpenVSP."""
    xc, yu, yl = airfoil_upper_lower(xy, 61)
    with open(path, "w") as f:
        f.write(name + "\n")
        for x, y in zip(xc[::-1], yu[::-1]):
            f.write(f"{x:.6f} {y:.6f}\n")
        for x, y in zip(xc[1:], yl[1:]):
            f.write(f"{x:.6f} {y:.6f}\n")


# FX 63-137 sectional data (smoothed coordinates from UIUC; 2-D characteristics from
# UIUC LSATs low-Re wind-tunnel series, Selig et al. "Summary of Low-Speed Airfoil Data" Vol.1-3).
# Values are tabulated vs chord Reynolds number and interpolated in log(Re).
FX63137 = dict(
    Re=[2.0e5, 3.0e5, 5.0e5],
    clmax=[1.55, 1.63, 1.72],
    cdmin=[0.0145, 0.0125, 0.0105],
    cl_dmin=0.95,       # centre of the laminar drag bucket
    k_bucket=0.0090,    # cd = cdmin + k (cl - cl_dmin)^2 (outside bucket shape fit)
    cla_2d=6.0,         # /rad, measured slope (≈0.95·2π)
    alpha0_deg=-9.5,    # measured zero-lift angle, Re 3e5 class
)


def fx_clmax(Re: float) -> float:
    return float(np.interp(math.log10(Re), np.log10(FX63137["Re"]), FX63137["clmax"]))


def fx_cdmin(Re: float) -> float:
    return float(np.interp(math.log10(Re), np.log10(FX63137["Re"]), FX63137["cdmin"]))


# ----------------------------------------------------------------------------- design state
@dataclass
class Design:
    """Top-level design vector + derived rigging. Everything geometric is in metres/degrees,
    OpenVSP body axes: x aft, y right, z up; origin at pod nose tip."""
    # optimizer variables
    S: float = 0.86               # wing reference area (trapezoidal planform, incl. pod carry-through)
    AR: float = 9.12
    x_wing: float = 0.43          # wing root leading-edge station
    E_batt_Wh: float = 1300.0
    # fixed / spec-driven choices
    taper_outer: float = 0.60
    washout_deg: float = -2.5
    dihedral_deg: float = 2.5
    VH: float = 0.55
    VV: float = 0.045
    l_tail: float = 1.00          # wing c/4(MAC) -> tail c/4(MAC) arm
    ht_AR: float = 4.6            # horizontal tail between booms (span fixed by boom spacing)
    vt_AR: float = 1.5            # per-fin aspect ratio (h^2/S)
    # derived rigging (solved by the trim loop)
    i_wing_deg: float = 0.0
    i_tail_deg: float = 0.0
    # propulsion selections (from propulsion module)
    prop_D: float = 0.406
    prop_P: float = 0.305
    n_series: int = 6
    n_parallel: int = 12
    # spar (from structures)
    spar_OD: float = 0.022
    spar_t: float = 0.0015
    spar_OD_outer: float = 0.016
    spar_t_outer: float = 0.0010

    # -------- derived geometry
    @property
    def b(self):
        return math.sqrt(self.S * self.AR)

    @property
    def semi(self):
        return 0.5 * self.b

    @property
    def y_break(self):
        return SPEC["geometry"]["y_break"]

    @property
    def c_root(self):
        s, yb, lam = self.semi, self.y_break, self.taper_outer
        return self.S / (2 * yb + (1 + lam) * (s - yb))

    @property
    def c_tip(self):
        return self.c_root * self.taper_outer

    def chord(self, y):
        y = np.abs(np.asarray(y, float))
        return np.where(y <= self.y_break, self.c_root,
                        self.c_root + (self.c_tip - self.c_root) * (y - self.y_break) / (self.semi - self.y_break))

    def twist(self, y):
        y = np.abs(np.asarray(y, float))
        return np.where(y <= self.y_break, 0.0,
                        self.washout_deg * (y - self.y_break) / (self.semi - self.y_break))

    @property
    def mac(self):
        y = np.linspace(0, self.semi, 2001)
        c = self.chord(y)
        return float(2 / self.S * np.trapezoid(c ** 2, y))

    @property
    def y_mac(self):
        y = np.linspace(0, self.semi, 2001)
        c = self.chord(y)
        return float(2 / self.S * np.trapezoid(c * y, y))

    @property
    def x_mac_le(self):
        """MAC leading-edge station (unswept LE: equals wing LE)."""
        return self.x_wing

    @property
    def x_ac_wing(self):
        return self.x_wing + 0.25 * self.mac

    # tail sizing strictly by volume coefficients
    @property
    def S_ht(self):
        return self.VH * self.S * self.mac / self.l_tail

    @property
    def S_vt_total(self):
        return self.VV * self.S * self.b / self.l_tail

    @property
    def ht_span(self):
        return 2 * SPEC["geometry"]["boom_y"]          # stab spans boom-to-boom

    @property
    def ht_chord(self):
        return self.S_ht / self.ht_span

    @property
    def vt_height(self):
        return math.sqrt(self.vt_AR * 0.5 * self.S_vt_total)

    @property
    def vt_chord_mean(self):
        return 0.5 * self.S_vt_total / self.vt_height

    @property
    def x_ht_le(self):
        return self.x_ac_wing + self.l_tail - 0.25 * self.ht_chord

    def to_dict(self):
        d = asdict(self)
        for k in ("b", "c_root", "c_tip", "mac", "y_mac", "S_ht", "S_vt_total", "ht_chord",
                  "vt_height", "vt_chord_mean", "x_ht_le"):
            d[k] = float(getattr(self, k))
        return d

    @classmethod
    def from_dict(cls, d):
        keys = cls.__dataclass_fields__.keys()
        return cls(**{k: v for k, v in d.items() if k in keys})

    def copy(self):
        return copy.deepcopy(self)


DESIGN_FILE = OUT / "design_state.json"


def save_design(d: Design, extra: dict | None = None, path: Path = DESIGN_FILE):
    obj = d.to_dict()
    if extra:
        obj["_extra"] = extra
    path.write_text(json.dumps(obj, indent=2, default=lambda o: o.item() if hasattr(o, "item") else str(o)))


def load_design(path: Path = DESIGN_FILE) -> Design:
    if path.exists():
        return Design.from_dict(json.loads(path.read_text()))
    return Design()


# Pod (fuselage) definition — fixed by payload & battery packaging, not optimized.
# station x [m], width [m], height [m], z-centre [m], section type
POD_STATIONS = [
    # x      w      h      zc      type
    (0.000, 0.000, 0.000, -0.010, "point"),     # 1 dome apex
    (0.040, 0.130, 0.130, -0.020, "ellipse"),   # 2 optical dome (Ø150 gimbal ball)
    (0.110, 0.175, 0.165, -0.010, "ellipse"),   # 3 dome/fairing joint
    (0.200, 0.200, 0.180, 0.000, "rrect"),      # 4 avionics bay front bulkhead
    (0.330, 0.204, 0.184, 0.004, "rrect"),      # 5 battery bay (internal ≥180 x 160)
    (0.480, 0.204, 0.184, 0.006, "rrect"),      # 6 battery bay aft / wing saddle front
    (0.640, 0.198, 0.180, 0.008, "rrect"),      # 7 wing saddle fairing
    (0.780, 0.170, 0.160, 0.012, "rrect"),      # 8 aft equipment / ESC
    (0.900, 0.115, 0.115, 0.020, "ellipse"),    # 9 tapered tail cone
    (0.975, 0.075, 0.075, 0.024, "ellipse"),    # 10 motor-mount bulkhead (Ø75 flange)
]
POD_LENGTH = 0.975
POD_WALL = 0.010          # shell + frame stand-off (internal = external - 2*wall)
THRUST_LINE_Z = 0.024     # motor axis z (pod frame)
