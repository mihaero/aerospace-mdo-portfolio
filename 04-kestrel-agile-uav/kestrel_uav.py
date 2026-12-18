#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
kestrel_uav.py - Conceptual design + OpenVSP model of an agility-optimized UAV
==============================================================================

"KESTREL-A1": electric, hand-launched, highly maneuverable tactical/inspection UAV.

CONFIGURATION (and why)
-----------------------
* Conventional tail (low-set horizontal tail + single fin), mid wing, tractor motor.
  A tail-aft layout gives the widest pitch-control authority with the best-known
  stability physics. A flying wing rolls well but has weak pitch damping and
  little pitch control power. A canard stalls its foreplane first and caps CLmax.
* Moderate aspect ratio (A = 6) and taper 0.5: lower roll inertia and roll damping
  than a long glider wing, still a good span efficiency (e ~ 0.87), and a
  near-elliptic loading with no sweep.
* Mid wing + small, solved dihedral: near-neutral roll stability (Cl_beta ~ -0.04/rad),
  so the airframe rolls crisply and does not fight knife-edge or inverted flight.
* 2 deg washout + 2% camber (NACA 24xx): the root stalls first, which protects
  against tip stall and snap departures during hard turns.
* Relaxed (but positive) static margin, 7% MAC: light pitch response and a low
  elevator-per-g, while staying stable enough to fly with a basic autopilot.
* Large control surfaces: ailerons sized by strip theory to hit a roll-helix target
  (pb/2V), 40%-chord elevator and rudder.
* High static thrust-to-weight (1.2), so it can climb vertically and recover energy.
* No landing gear: hand / bungee launch and belly landing with a folding prop.
  That saves mass and drag.

WHAT THE SCRIPT DOES
--------------------
1. A closed sizing loop (all SI units):
   weight <-> wing area (from stall speed, *trimmed* CLmax)
          <-> tail sizes (volume coefficient for the horizontal tail,
                          a Cn_beta target for the fin)
          <-> wing position (moved until the static-margin target is met)
          <-> component masses and CG (structure scales with area, motor with power,
                                       battery with take-off weight)
2. Stability & control:
   - neutral point (wing-body + tail + Gilruth/Raymer fuselage term)
   - DATCOM downwash
   - trim incidences (zero elevator in cruise)
   - elevator to trim at stall and in a corner-speed pull-up
   - maneuver margin
   - Cn_beta, Cl_beta, and dihedral solved for the target
   - spiral criterion
   - strip-theory aileron sizing, roll-mode time constant, time to 90 deg bank
   - short-period frequency/damping and CAP
   - Dutch-roll frequency estimate
3. Performance:
   - drag buildup (Raymer component method)
   - momentum-theory propeller model
   - V_max, corner speed, instantaneous and sustained turn rates
   - endurance and range
   - spar-cap sizing at the ultimate load
4. OpenVSP model:
   - fuselage, wing, tails with NACA sections, incidence, twist and dihedral
   - aileron / elevator / rudder sub-surfaces
   - propeller, spinner, gimbal turret
   - point masses at the computed CGs (OpenVSP Mass Properties reproduces the CG)
   - an "Aero" set for VSPAERO
   - user parameters that carry the key design numbers
   Saves a .vsp3 file and can also export STEP.
5. Optional VSPAERO VLM sweep that checks the hand-computed static margin.

Main references: Raymer, "Aircraft Design: A Conceptual Approach" (drag buildup,
fuselage Cm_alpha, effective fin aspect ratio, Oswald e); USAF DATCOM (lift slope,
downwash, sidewash); Etkin & Reid / Nelson (dynamic modes, maneuver margin);
Sadraey (aileron design); thin-airfoil theory (NACA 4-digit zero-lift angle and Cm).

USAGE
-----
    python kestrel_uav.py                     # size + build KESTREL_A1.vsp3
    python kestrel_uav.py --altitude 2355     # design for a high-elevation field
    python kestrel_uav.py --vspaero           # also run the VSPAERO stability check
    python kestrel_uav.py --step --plot       # export STEP + a matplotlib 3-view
    python kestrel_uav.py --sizing-only       # numbers only (no OpenVSP needed)

Coordinate system (OpenVSP): x aft from the fuselage nose, y to starboard, z up.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from dataclasses import asdict, dataclass, field, is_dataclass
from types import SimpleNamespace

# =============================================================================
# 0. CONSTANTS
# =============================================================================
G0 = 9.80665          # m/s^2
R_AIR = 287.053       # J/(kg K)
GAMMA_AIR = 1.4
DEG = math.pi / 180.0
AERO_SET = 3          # first user set index in OpenVSP (0=ALL, 1=SHOWN, 2=NOT_SHOWN)
MASS_SET = 4


# =============================================================================
# 1. REQUIREMENTS AND DESIGN CHOICES  (edit these, everything else follows)
# =============================================================================
@dataclass
class Mission:
    payload_mass: float = 0.70            # kg   stabilized EO/IR gimbal
    avionics_mass: float = 0.30           # kg   FC + GNSS + datalink + RX + power module
    stall_speed: float = 12.0             # m/s  clean, trimmed, TAS (hand-launch limit)
    cruise_speed: float = 20.0            # m/s  design trim point (zero elevator)
    design_altitude: float = 0.0          # m    above MSL (field elevation)
    isa_offset: float = 0.0               # K    hot-day offset
    limit_load_factor: float = 6.0        # +g   limit; ultimate = 1.5 x limit
    static_thrust_to_weight: float = 1.20
    roll_helix_target: float = 0.12       # pb/2V at full aileron (fighters ~0.09)
    static_margin_target: float = 0.07    # fraction of MAC (relaxed but stable)
    cn_beta_target: float = 0.080         # 1/rad weathercock stability
    cl_beta_target: float = -0.040        # 1/rad dihedral effect (mild = agile)


@dataclass
class Configuration:
    # ---- wing ---------------------------------------------------------------
    wing_aspect_ratio: float = 6.0
    wing_taper: float = 0.50
    wing_sweep_c4_deg: float = 0.0
    wing_washout_deg: float = -2.0        # tip twist, negative = tip nose-down
    wing_camber: float = 0.02             # NACA 2415 root / 2412 tip
    wing_camber_loc: float = 0.40
    wing_tc_root: float = 0.15
    wing_tc_tip: float = 0.12
    wing_xc_max_thickness: float = 0.30   # NACA 4-digit
    airfoil_clmax: float = 1.30           # 2-D clmax at Re ~ 2-4e5 (low-Re value)
    airfoil_lift_slope_factor: float = 0.92   # cl_alpha / 2pi at low Re
    wing_z_offset_frac: float = 0.0       # wing root height / fuselage height (0 = mid)
    aileron_chord_ratio: float = 0.25
    aileron_eta_outboard: float = 0.95
    aileron_max_deflection_deg: float = 20.0
    # ---- horizontal tail ----------------------------------------------------
    ht_volume: float = 0.50               # aerobatic-class value (GA ~0.7 incl. CG range)
    ht_aspect_ratio: float = 4.0
    ht_taper: float = 0.60
    ht_tc: float = 0.09                   # NACA 0009
    ht_eta: float = 0.90                  # dynamic-pressure ratio q_t/q
    ht_clmax: float = 0.90                # with elevator, low Re
    elevator_chord_ratio: float = 0.40
    elevator_max_deflection_deg: float = 25.0
    elevator_eta_inboard: float = 0.10    # clears the rudder / tail cone
    # ---- vertical tail ------------------------------------------------------
    vt_volume_min: float = 0.030
    vt_aspect_ratio: float = 1.50         # h^2 / S_v (geometric)
    vt_taper: float = 0.55
    vt_sweep_c4_deg: float = 20.0
    vt_tc: float = 0.09
    vt_endplate_factor: float = 1.55      # Raymer: effective A = 1.55 x geometric
    rudder_chord_ratio: float = 0.40
    # ---- fuselage -----------------------------------------------------------
    fuselage_length_to_span: float = 0.78 # short-coupled for low pitch inertia
    fuselage_width: float = 0.110         # m (gimbal + 4S battery bay)
    fuselage_height: float = 0.120        # m
    gimbal_diameter: float = 0.085        # m chin turret
    # ---- propulsion ---------------------------------------------------------
    prop_disk_loading: float = 350.0      # N/m^2 at static max thrust
    prop_blades: int = 2
    prop_nonideal_factor: float = 0.75    # P_ideal/P_shaft (figure of merit)
    motor_efficiency: float = 0.85
    esc_efficiency: float = 0.95
    motor_specific_power: float = 5000.0  # W/kg (outrunner)
    esc_specific_power: float = 20000.0   # W/kg
    battery_mass_fraction: float = 0.28
    battery_specific_energy: float = 180.0  # Wh/kg (Li-ion/LiPo pack level)
    battery_usable_fraction: float = 0.80
    # ---- structure & systems -----------------------------------------------
    wing_areal_density: float = 1.30      # kg/m^2 skins+core+ribs (min-gauge dominated)
    tail_areal_density: float = 0.70      # kg/m^2
    fuselage_areal_density: float = 0.90  # kg/m^2 composite shell incl. frames
    spar_allowable_stress: float = 500e6  # Pa carbon UD caps (compression, knocked down)
    spar_density: float = 1550.0          # kg/m^3
    servo_mass: float = 0.028             # kg each (2 aileron, elevator, rudder)
    misc_mass_fraction: float = 0.06      # wiring, connectors, hardware
    # ---- layout (fractions of fuselage length unless noted) ------------------
    x_motor_abs: float = 0.020            # m, motor CG (behind the spinner)
    x_prop_abs: float = -0.030            # m, prop disk plane
    x_esc: float = 0.07
    x_gimbal: float = 0.13
    x_battery: float = 0.27               # battery is the fine-trim item in practice
    x_avionics: float = 0.42
    x_tail_servos: float = 0.55
    x_misc: float = 0.38
    # ---- drag-buildup assumptions -------------------------------------------
    laminar_fraction_lifting: float = 0.25
    laminar_fraction_body: float = 0.10
    surface_roughness: float = 0.634e-5   # m (smooth paint, Raymer)
    leakage_protuberance: float = 0.10    # fraction added to parasite drag


# Fuselage shape: (x/L, width/W, height/H, centerline z / H).
# The nose is closed by the spinner; the tail cone rises so the horizontal tail
# sits slightly above the wing wake.
FUSELAGE_STATIONS = (
    (0.00, 0.42, 0.46, -0.04),
    (0.05, 0.75, 0.78, -0.02),
    (0.13, 0.95, 0.97, 0.00),
    (0.22, 1.00, 1.00, 0.00),
    (0.48, 1.00, 1.00, 0.00),
    (0.66, 0.68, 0.74, 0.10),
    (0.84, 0.36, 0.42, 0.22),
    (1.00, 0.15, 0.20, 0.28),
)


# =============================================================================
# 2. PHYSICS UTILITIES
# =============================================================================
def isa(h: float, d_t: float = 0.0) -> SimpleNamespace:
    """ISA troposphere (h <= 11 km). Pressure from the standard profile; the
    temperature offset changes density (hot day = thinner air)."""
    if not 0.0 <= h <= 11000.0:
        raise ValueError("altitude must be 0..11000 m")
    t0, p0, lapse = 288.15, 101325.0, 0.0065
    t_std = t0 - lapse * h
    p = p0 * (t_std / t0) ** (G0 / (R_AIR * lapse))
    t = t_std + d_t
    rho = p / (R_AIR * t)
    mu = 1.458e-6 * t ** 1.5 / (t + 110.4)           # Sutherland
    a = math.sqrt(GAMMA_AIR * R_AIR * t)
    return SimpleNamespace(h=h, T=t, p=p, rho=rho, mu=mu, a=a, nu=mu / rho)


def naca4_thin_airfoil(m: float, p: float, n: int = 4000):
    """Thin-airfoil theory for a NACA 4-digit camber line.
    Returns (alpha_L0 [rad], cm_c/4)."""
    if m <= 0.0:
        return 0.0, 0.0

    def dzdx(x):
        return 2 * m / p ** 2 * (p - x) if x < p else 2 * m / (1 - p) ** 2 * (p - x)

    i0 = a1 = a2 = 0.0
    dth = math.pi / n
    for i in range(n):
        th = (i + 0.5) * dth
        s = dzdx(0.5 * (1 - math.cos(th)))
        i0 += s * (math.cos(th) - 1) * dth
        a1 += s * math.cos(th) * dth
        a2 += s * math.cos(2 * th) * dth
    alpha_l0 = -i0 / math.pi
    a1 *= 2 / math.pi
    a2 *= 2 / math.pi
    return alpha_l0, math.pi / 4 * (a2 - a1)


def lift_curve_slope(aspect: float, tan_sweep_half: float, mach: float = 0.0,
                     kappa: float = 0.95) -> float:
    """DATCOM / Helmbold-Diederich finite-wing lift slope [1/rad]."""
    beta2 = max(1.0 - mach ** 2, 1e-6)
    return 2 * math.pi * aspect / (
        2 + math.sqrt(4 + (aspect ** 2 * beta2 / kappa ** 2) * (1 + tan_sweep_half ** 2 / beta2)))


def oswald_efficiency(aspect: float) -> float:
    """Raymer, straight-wing correlation."""
    return 1.78 * (1 - 0.045 * aspect ** 0.68) - 0.64


def flap_effectiveness(cf_c: float, viscous_factor: float = 0.85) -> float:
    """Thin-airfoil plain-flap effectiveness tau = d(alpha_0)/d(delta), scaled for
    hinge gap / low-Re boundary layer."""
    th = math.acos(2 * cf_c - 1)
    return viscous_factor * (1 - (th - math.sin(th)) / math.pi)


def deflection_correction(delta_deg: float) -> float:
    """Plain-flap lift loss at large deflection (approximate DATCOM trend):
    1.0 up to 10 deg, ~0.80 at 20 deg, ~0.60 at 30 deg."""
    d = abs(delta_deg)
    return 1.0 if d <= 10 else max(0.5, 1.0 - 0.02 * (d - 10))


def skin_friction(re: float, mach: float, laminar_fraction: float) -> float:
    """Mixed laminar/turbulent flat-plate Cf (Blasius + Raymer's turbulent fit)."""
    cf_turb = 0.455 / (math.log10(re) ** 2.58 * (1 + 0.144 * mach ** 2) ** 0.65)
    cf_lam = 1.328 / math.sqrt(re)
    return laminar_fraction * cf_lam + (1 - laminar_fraction) * cf_turb


def cutoff_reynolds(length: float, k: float) -> float:
    """Raymer surface-roughness cutoff Reynolds number (subsonic)."""
    return 38.21 * (length / k) ** 1.053


def induced_velocity(thrust: float, v: float, rho: float, a_disk: float) -> float:
    """Actuator-disk induced velocity at the disk."""
    return -v / 2 + math.sqrt(v * v / 4 + thrust / (2 * rho * a_disk))


def shaft_power_for_thrust(thrust, v, rho, a_disk, k):
    """Momentum theory with a non-ideal factor k (k = figure of merit at V=0)."""
    return thrust * (v + induced_velocity(thrust, v, rho, a_disk)) / k


def thrust_available(v, p_shaft, rho, a_disk, k):
    """Thrust from a given shaft power at flight speed v (bisection)."""
    t_hi = (k * p_shaft) ** (2 / 3) * (2 * rho * a_disk) ** (1 / 3) * 1.0001
    t_lo = 0.0
    for _ in range(80):
        t_mid = 0.5 * (t_lo + t_hi)
        if shaft_power_for_thrust(t_mid, v, rho, a_disk, k) > p_shaft:
            t_hi = t_mid
        else:
            t_lo = t_mid
    return 0.5 * (t_lo + t_hi)


def bisect(f, lo, hi, tol=1e-9, it=200):
    flo = f(lo)
    for _ in range(it):
        mid = 0.5 * (lo + hi)
        fm = f(mid)
        if (fm > 0) == (flo > 0):
            lo, flo = mid, fm
        else:
            hi = mid
        if hi - lo < tol:
            break
    return 0.5 * (lo + hi)


# =============================================================================
# 3. GEOMETRY OBJECTS
# =============================================================================
@dataclass
class Planform:
    """Straight-tapered lifting surface. For a symmetric surface 'span' is the
    tip-to-tip span; for a single (vertical) surface it is the height."""
    area: float
    aspect: float
    taper: float
    sweep_c4: float          # rad
    symmetric: bool = True

    @property
    def span(self):
        return math.sqrt(self.aspect * self.area)

    @property
    def semi_span(self):
        return self.span / 2 if self.symmetric else self.span

    @property
    def side_area(self):
        return self.area / 2 if self.symmetric else self.area

    @property
    def root_chord(self):
        return 2 * self.side_area / (self.semi_span * (1 + self.taper))

    @property
    def tip_chord(self):
        return self.taper * self.root_chord

    @property
    def mac(self):
        lam = self.taper
        return 2 / 3 * self.root_chord * (1 + lam + lam ** 2) / (1 + lam)

    @property
    def y_mac(self):
        lam = self.taper
        return self.semi_span / 3 * (1 + 2 * lam) / (1 + lam)

    def tan_sweep(self, frac):
        """tan of the sweep of the 'frac'-chord line (exact for straight taper)."""
        return math.tan(self.sweep_c4) - (frac - 0.25) * (self.root_chord - self.tip_chord) / self.semi_span

    @property
    def x_mac_le(self):
        return self.y_mac * self.tan_sweep(0.0)

    @property
    def x_ac(self):
        """Aerodynamic centre (quarter MAC) measured from the root leading edge."""
        return self.x_mac_le + 0.25 * self.mac

    @property
    def effective_aspect(self):
        """Single surfaces mounted on a body act like a wing of twice the AR."""
        return self.aspect if self.symmetric else 2 * self.aspect

    def chord(self, y):
        return self.root_chord * (1 - (1 - self.taper) * y / self.semi_span)

    def _k(self):
        return (1 - self.taper) / self.semi_span

    def int_c(self, y1, y2):          # integral of c dy
        k = self._k()
        f = lambda y: y - k * y * y / 2
        return self.root_chord * (f(y2) - f(y1))

    def int_cy(self, y1, y2):         # integral of c*y dy
        k = self._k()
        f = lambda y: y ** 2 / 2 - k * y ** 3 / 3
        return self.root_chord * (f(y2) - f(y1))

    def int_cy2(self, y1, y2):        # integral of c*y^2 dy
        k = self._k()
        f = lambda y: y ** 3 / 3 - k * y ** 4 / 4
        return self.root_chord * (f(y2) - f(y1))


@dataclass
class Fuselage:
    length: float
    width: float
    height: float
    stations: tuple = FUSELAGE_STATIONS

    def section(self, x):
        """(width, height, z_centre) at absolute x, linearly interpolated."""
        u = min(max(x / self.length, 0.0), 1.0)
        st = self.stations
        for (u0, w0, h0, z0), (u1, w1, h1, z1) in zip(st[:-1], st[1:]):
            if u <= u1:
                t = (u - u0) / (u1 - u0)
                return (self.width * (w0 + t * (w1 - w0)),
                        self.height * (h0 + t * (h1 - h0)),
                        self.height * (z0 + t * (z1 - z0)))
        _, w, h, z = st[-1]
        return self.width * w, self.height * h, self.height * z

    def top_z(self, x):
        w, h, z = self.section(x)
        return z + h / 2

    @staticmethod
    def perimeter(w, h):
        a, b = w / 2, h / 2                                        # Ramanujan II
        hh = ((a - b) / (a + b)) ** 2 if a + b > 0 else 0
        return math.pi * (a + b) * (1 + 3 * hh / (10 + math.sqrt(4 - 3 * hh)))

    def slices(self, n=60):
        """Yield (x_mid, dx, width, height, z) slices for integration."""
        dx = self.length / n
        for i in range(n):
            x = (i + 0.5) * dx
            w, h, z = self.section(x)
            yield x, dx, w, h, z

    def properties(self):
        s_wet = vol = sx = sz = 0.0
        a_max = 0.0
        for x, dx, w, h, z in self.slices(400):
            per = self.perimeter(w, h)
            area = math.pi * w * h / 4
            s_wet += per * dx
            vol += area * dx
            sx += per * dx * x
            sz += per * dx * z
            a_max = max(a_max, area)
        d_eq = math.sqrt(4 * a_max / math.pi)
        return SimpleNamespace(wetted_area=s_wet, volume=vol, x_centroid=sx / s_wet,
                               z_centroid=sz / s_wet, max_area=a_max, d_equiv=d_eq,
                               fineness=self.length / d_eq)


# =============================================================================
# 4. MASS MODEL
# =============================================================================
@dataclass
class MassItem:
    name: str
    mass: float
    x: float
    z: float
    y: float = 0.0             # |y| of a symmetric pair (inertia only)
    ixx: float = 0.0           # self inertias about the item CG
    iyy: float = 0.0
    izz: float = 0.0


def mass_properties(items):
    m = sum(i.mass for i in items)
    xcg = sum(i.mass * i.x for i in items) / m
    zcg = sum(i.mass * i.z for i in items) / m
    ixx = sum(i.mass * (i.y ** 2 + (i.z - zcg) ** 2) + i.ixx for i in items)
    iyy = sum(i.mass * ((i.x - xcg) ** 2 + (i.z - zcg) ** 2) + i.iyy for i in items)
    izz = sum(i.mass * ((i.x - xcg) ** 2 + i.y ** 2) + i.izz for i in items)
    return SimpleNamespace(mass=m, xcg=xcg, zcg=zcg, ixx=ixx, iyy=iyy, izz=izz)


def group_items(items):
    """Collapse the fuselage slices into a single line for reporting."""
    out = {}
    for it in items:
        key = it.name.split("#")[0]
        if key not in out:
            out[key] = [0.0, 0.0, 0.0]
        out[key][0] += it.mass
        out[key][1] += it.mass * it.x
        out[key][2] += it.mass * it.z
    return [(k, v[0], v[1] / v[0], v[2] / v[0]) for k, v in out.items()]


# =============================================================================
# 5. THE SIZING LOOP
# =============================================================================
def size_aircraft(mis: Mission, cfg: Configuration, verbose=False):
    atm = isa(mis.design_altitude, mis.isa_offset)
    rho = atm.rho
    lam_w = cfg.wing_sweep_c4_deg * DEG
    alpha0_af, cm_af = naca4_thin_airfoil(cfg.wing_camber, cfg.wing_camber_loc)
    clmax_w = 0.9 * cfg.airfoil_clmax * math.cos(lam_w)        # Raymer, clean wing
    mach = mis.cruise_speed / atm.a
    kap = cfg.airfoil_lift_slope_factor
    n_ult = 1.5 * mis.limit_load_factor

    # Linear washout: zero-lift angle of the wing as an area-weighted mean
    lam = cfg.wing_taper
    mean_twist = cfg.wing_washout_deg * DEG * (1 + 2 * lam) / (3 * (1 + lam))
    alpha0_w = alpha0_af - mean_twist
    # DATCOM sweep correction of the airfoil moment
    a_w = cfg.wing_aspect_ratio
    cm_ac_w = cm_af * (a_w * math.cos(lam_w) ** 2 / (a_w + 2 * math.cos(lam_w)))

    # ---- iteration state ----------------------------------------------------
    mtow, clmax_trim, x_w_frac = 3.0, 0.95 * clmax_w, 0.30
    s_h_ratio, s_v_ratio, gamma = 0.18, 0.08, 0.0
    relax = 0.6
    history = []

    for it in range(1, 501):
        W = mtow * G0
        # -------- wing --------------------------------------------------------
        S = 2 * W / (rho * mis.stall_speed ** 2 * clmax_trim)
        wing = Planform(S, a_w, lam, lam_w, True)
        b, s, cbar = wing.span, wing.semi_span, wing.mac
        L = cfg.fuselage_length_to_span * b
        fus = Fuselage(L, cfg.fuselage_width, cfg.fuselage_height)
        fprop = fus.properties()
        x_w = x_w_frac * L
        z_w = cfg.wing_z_offset_frac * cfg.fuselage_height
        x_ac_w = x_w + wing.x_ac

        # -------- tails (placed at the tail cone, trailing edges flush) -------
        ht = Planform(s_h_ratio * S, cfg.ht_aspect_ratio, cfg.ht_taper, 0.0, True)
        vt = Planform(s_v_ratio * S, cfg.vt_aspect_ratio, cfg.vt_taper,
                      cfg.vt_sweep_c4_deg * DEG, False)
        x_h = L - ht.root_chord
        x_v = L - vt.root_chord
        x_ac_h = x_h + ht.x_ac
        x_ac_v = x_v + vt.x_ac
        z_h = fus.section(x_h + 0.25 * ht.root_chord)[2]
        z_v_root = fus.top_z(x_v + 0.5 * vt.root_chord) - 0.002
        z_ac_v = z_v_root + vt.y_mac
        l_h = x_ac_h - x_ac_w
        l_v = x_ac_v - x_ac_w

        # -------- aerodynamics: lift slopes, downwash ---------------------------
        w_at_wing = fus.section(x_w + 0.5 * wing.root_chord)[0]
        cla_w = lift_curve_slope(a_w, wing.tan_sweep(0.5), mach, kap)
        s_exp = S - w_at_wing * (wing.root_chord + wing.chord(w_at_wing / 2)) / 2
        f_body = 1.07 * (1 + cfg.fuselage_width / b) ** 2       # Raymer body lift factor
        cla_wb = cla_w * min(s_exp / S * f_body, 0.98)
        cla_h = lift_curve_slope(ht.effective_aspect, ht.tan_sweep(0.5), mach, kap)
        cla_v = lift_curve_slope(cfg.vt_endplate_factor * vt.aspect, vt.tan_sweep(0.5), mach, kap)

        # DATCOM downwash gradient at the tail
        k_a = 1 / a_w - 1 / (1 + a_w ** 1.7)
        k_l = (10 - 3 * lam) / 7
        k_h = (1 - abs((z_h - z_w) / b)) / (2 * l_h / b) ** (1 / 3)
        deda = 4.44 * (k_a * k_l * k_h * math.sqrt(math.cos(lam_w))) ** 1.19
        a_h_eff = cfg.ht_eta * (ht.area / S) * cla_h * (1 - deda)
        cla_tot = cla_wb + a_h_eff

        # -------- masses (structure scales with geometry) --------------------
        t0 = mis.static_thrust_to_weight * W
        a_disk = t0 / cfg.prop_disk_loading
        d_prop = math.sqrt(4 * a_disk / math.pi)
        p_shaft_max = shaft_power_for_thrust(t0, 0.0, rho, a_disk, cfg.prop_nonideal_factor)
        p_elec_max = p_shaft_max / (cfg.motor_efficiency * cfg.esc_efficiency)

        # Spar caps sized for the ultimate root bending moment (elliptic lift)
        m_root = n_ult * W * b / (3 * math.pi)
        h_spar = 0.85 * cfg.wing_tc_root * wing.root_chord
        a_cap = m_root / (h_spar * cfg.spar_allowable_stress)
        m_spar = 2 * a_cap * s * cfg.spar_density               # 4 caps, linear taper
        m_wing = cfg.wing_areal_density * S + m_spar
        m_ht = cfg.tail_areal_density * ht.area
        m_vt = cfg.tail_areal_density * vt.area
        m_fus = cfg.fuselage_areal_density * fprop.wetted_area
        m_motor = p_shaft_max / cfg.motor_specific_power
        m_esc = p_elec_max / cfg.esc_specific_power
        m_prop = 0.30 * d_prop ** 2 + 0.015                      # folding blades + spinner
        m_batt = cfg.battery_mass_fraction * mtow
        m_misc = cfg.misc_mass_fraction * mtow
        gam_rad = gamma * DEG
        z_nose = fus.section(0.0)[2]

        items = [
            MassItem("Wing structure", m_wing, x_w + wing.x_mac_le + 0.40 * cbar,
                     z_w + wing.y_mac * math.tan(gam_rad),
                     ixx=2 * m_wing / S * wing.int_cy2(0, s),
                     iyy=m_wing * cbar ** 2 / 12,
                     izz=2 * m_wing / S * wing.int_cy2(0, s) + m_wing * cbar ** 2 / 12),
            MassItem("Horizontal tail", m_ht, x_h + ht.x_mac_le + 0.40 * ht.mac, z_h,
                     ixx=2 * m_ht / ht.area * ht.int_cy2(0, ht.semi_span),
                     izz=2 * m_ht / ht.area * ht.int_cy2(0, ht.semi_span)),
            MassItem("Vertical tail", m_vt, x_v + vt.x_mac_le + 0.40 * vt.mac, z_ac_v,
                     ixx=m_vt * vt.span ** 2 / 18, iyy=m_vt * vt.span ** 2 / 18),
            MassItem("Motor", m_motor, cfg.x_motor_abs, z_nose),
            MassItem("Propeller+spinner", m_prop, cfg.x_prop_abs, z_nose),
            MassItem("ESC", m_esc, cfg.x_esc * L, 0.0),
            MassItem("Payload gimbal", mis.payload_mass, cfg.x_gimbal * L,
                     -cfg.fuselage_height / 2),
            MassItem("Battery", m_batt, cfg.x_battery * L, -0.15 * cfg.fuselage_height),
            MassItem("Avionics", mis.avionics_mass, cfg.x_avionics * L, 0.0),
            MassItem("Aileron servos", 2 * cfg.servo_mass,
                     x_w + wing.chord(0.6 * s) * 0.55 + 0.6 * s * wing.tan_sweep(0), z_w,
                     y=0.6 * s),
            MassItem("Tail servos", 2 * cfg.servo_mass, cfg.x_tail_servos * L, 0.0),
            MassItem("Wiring & misc", m_misc, cfg.x_misc * L, 0.0),
        ]
        per_total = sum(fus.perimeter(w, h) * dx for _, dx, w, h, _ in fus.slices())
        for k, (x, dx, w, h, z) in enumerate(fus.slices()):
            mi = m_fus * fus.perimeter(w, h) * dx / per_total
            items.append(MassItem(f"Fuselage shell#{k}", mi, x, z, ixx=mi * (w * w + h * h) / 8,
                                  iyy=mi * h * h / 8, izz=mi * w * w / 8))
        mp = mass_properties(items)

        # -------- neutral point & static margin ------------------------------
        x_rqc = x_w + 0.25 * wing.root_chord                     # root quarter chord
        p_f = min(max(x_rqc / L, 0.1), 0.6)
        k_fus = 1.5012 * p_f ** 2 + 0.538 * p_f + 0.0331          # fit of Raymer Fig.16.14 [1/rad]
        cma_fus = k_fus * cfg.fuselage_width ** 2 * L / (S * cbar)
        x_np = (cla_wb * x_ac_w + a_h_eff * x_ac_h - cma_fus * cbar) / cla_tot
        sm = (x_np - mp.xcg) / cbar

        # -------- trim at CLmax (sets the trimmed CLmax used for sizing) ------
        k_cg = (mp.xcg - x_ac_w) / cbar
        l_cg = (x_ac_h - mp.xcg) / cbar
        tail_term_stall = (cm_ac_w + clmax_w * k_cg) / l_cg       # = eta*Sh/S*CLh
        clmax_trim_new = clmax_w + tail_term_stall

        # -------- vertical tail from the Cn_beta target ----------------------
        l_v_cg = x_ac_v - mp.xcg
        cnb_fus = -1.3 * fprop.volume / (S * b) * (cfg.fuselage_height / cfg.fuselage_width)
        sv = vt.area
        for _ in range(30):                                       # sidewash depends on Sv
            eta_sig = (0.724 + 3.06 * (sv / S) / (1 + math.cos(lam_w))
                       - 0.4 * z_w / cfg.fuselage_height + 0.009 * a_w)
            sv = (mis.cn_beta_target - cnb_fus) * S * b / (eta_sig * cla_v * l_v_cg)
        sv = max(sv, cfg.vt_volume_min * S * b / l_v)

        # -------- dihedral from the Cl_beta target ---------------------------
        z_v_arm = z_ac_v - mp.zcg
        clb_v = -eta_sig * cla_v * (vt.area / S) * (z_v_arm / b)
        clb_zw = 1.2 * math.sqrt(a_w) * (-z_w / b) * (2 * cfg.fuselage_height / b)
        dclb_dgam = -cla_w * (1 + 2 * lam) / (6 * (1 + lam))       # per rad of dihedral
        gamma_new = (mis.cl_beta_target - clb_v - clb_zw) / dclb_dgam / DEG
        gamma_new = min(max(gamma_new, -3.0), 6.0)

        # -------- updates -----------------------------------------------------
        s_h_new = cfg.ht_volume * S * cbar / l_h / S
        f_wing = (m_wing + 2 * cfg.servo_mass) / mp.mass
        x_w_new = x_w + (mis.static_margin_target - sm) * cbar / (1 - f_wing)
        x_w_frac_new = min(max(x_w_new / L, 0.12), 0.55)

        deltas = (abs(mp.mass - mtow) / mtow, abs(s_h_new - s_h_ratio), abs(sv / S - s_v_ratio),
                  abs(x_w_frac_new - x_w_frac), abs(clmax_trim_new - clmax_trim),
                  abs(gamma_new - gamma) * 1e-2)
        history.append((it, mp.mass, S, sm, max(deltas)))
        mtow += relax * (mp.mass - mtow)
        s_h_ratio += relax * (s_h_new - s_h_ratio)
        s_v_ratio += relax * (sv / S - s_v_ratio)
        x_w_frac += relax * (x_w_frac_new - x_w_frac)
        clmax_trim += relax * (clmax_trim_new - clmax_trim)
        gamma += relax * (gamma_new - gamma)
        if verbose:
            print(f"  it {it:3d}: m={mp.mass:.4f} kg  S={S:.4f} m2  SM={sm:+.4f}  max d={max(deltas):.2e}")
        if max(deltas) < 1e-9 and it > 5:
            break
    else:
        print("WARNING: sizing loop did not fully converge", file=sys.stderr)

    d = SimpleNamespace()
    d.iterations = it
    d.atm = atm
    d.mission = mis
    d.cfg = cfg
    d.wing = wing
    d.ht = ht
    d.vt = vt
    d.fus = fus
    d.fprop = fprop
    d.items = items
    d.mp = mp
    d.geo = SimpleNamespace(
        x_w=x_w, z_w=z_w, x_h=x_h, z_h=z_h, x_v=x_v, z_v_root=z_v_root, x_ac_w=x_ac_w,
        x_ac_h=x_ac_h, x_ac_v=x_ac_v, z_ac_v=z_ac_v, l_h=l_h, l_v=l_v,
        l_h_cg=x_ac_h - mp.xcg, l_v_cg=l_v_cg, dihedral_deg=gamma, x_np=x_np)
    d.aero = SimpleNamespace(
        alpha0_airfoil_deg=alpha0_af / DEG, cm_airfoil=cm_af, alpha0_wing_deg=alpha0_w / DEG,
        cm_ac_wing=cm_ac_w, clmax_wing=clmax_w, clmax_trimmed=clmax_trim, cla_w=cla_w,
        cla_wb=cla_wb, cla_h=cla_h, cla_v=cla_v, cla_total=cla_tot, deda=deda,
        cma_fus=cma_fus, k_fus=k_fus, mach_cruise=mach, eta_sigma_v=eta_sig,
        s_exposed=s_exp)
    d.stab = SimpleNamespace(static_margin=sm, cnb_fus=cnb_fus, clb_v=clb_v, clb_zw=clb_zw,
                             dclb_dgamma=dclb_dgam)
    d.prop = SimpleNamespace(static_thrust=t0, diameter=d_prop, disk_area=a_disk,
                             p_shaft_max=p_shaft_max, p_elec_max=p_elec_max)
    d.struct = SimpleNamespace(n_ult=n_ult, root_bending_moment=m_root, spar_depth=h_spar,
                               spar_cap_area=a_cap, spar_cap_mass=m_spar)
    d.history = history
    d.items_by_name = {n: m for n, m, _, _ in group_items(items)}
    return d


# =============================================================================
# 6. ANALYSIS OF THE CONVERGED DESIGN
# =============================================================================
def drag_buildup(d, v):
    cfg, atm, wing, ht, vt = d.cfg, d.atm, d.wing, d.ht, d.vt
    S = wing.area
    mach = v / atm.a
    k = cfg.surface_roughness
    comps = []

    def lifting(name, pf, tc, s_wet, q_int=1.0):
        lref = pf.mac
        re = min(atm.rho * v * lref / atm.mu, cutoff_reynolds(lref, k))
        cf = skin_friction(re, mach, cfg.laminar_fraction_lifting)
        ff = (1 + 0.6 / cfg.wing_xc_max_thickness * tc + 100 * tc ** 4) * \
            math.cos(math.atan(pf.tan_sweep(cfg.wing_xc_max_thickness))) ** 0.28
        comps.append((name, cf * ff * q_int * s_wet / S, re, ff))

    tc_w = 0.5 * (cfg.wing_tc_root + cfg.wing_tc_tip)
    lifting("Wing", wing, tc_w, d.aero.s_exposed * (1.977 + 0.52 * tc_w), 1.0)
    w_ht = d.fus.section(d.geo.x_h + 0.5 * ht.root_chord)[0]
    s_exp_h = ht.area - w_ht * ht.root_chord
    lifting("Horizontal tail", ht, cfg.ht_tc, s_exp_h * (1.977 + 0.52 * cfg.ht_tc), 1.05)
    lifting("Vertical tail", vt, cfg.vt_tc, vt.area * (1.977 + 0.52 * cfg.vt_tc), 1.05)

    lf = d.fus.length
    re_f = min(atm.rho * v * lf / atm.mu, cutoff_reynolds(lf, k))
    cf_f = skin_friction(re_f, mach, cfg.laminar_fraction_body)
    f = d.fprop.fineness
    ff_f = 1 + 60 / f ** 3 + f / 400
    comps.append(("Fuselage", cf_f * ff_f * d.fprop.wetted_area / S, re_f, ff_f))

    r_g = cfg.gimbal_diameter / 2
    comps.append(("Gimbal turret", 0.40 * 0.6 * math.pi * r_g ** 2 / S, None, None))
    comps.append(("Antennas, pitot, cooling", 0.0012, None, None))
    cd0_clean = sum(c[1] for c in comps)
    cd0 = cd0_clean * (1 + cfg.leakage_protuberance)
    return cd0, comps


def analyze(d):
    mis, cfg, atm, wing, ht, vt = d.mission, d.cfg, d.atm, d.wing, d.ht, d.vt
    rho, S, b, cbar = atm.rho, wing.area, wing.span, wing.mac
    m, W = d.mp.mass, d.mp.mass * G0
    ae, g = d.aero, d.geo
    k_p = cfg.prop_nonideal_factor
    eta_chain = cfg.motor_efficiency * cfg.esc_efficiency
    a_d, p_max = d.prop.disk_area, d.prop.p_shaft_max
    r = SimpleNamespace()

    # ---------------- drag polar ---------------------------------------------
    cd0, comps = drag_buildup(d, mis.cruise_speed)
    e = oswald_efficiency(wing.aspect)
    k_ind = 1 / (math.pi * wing.aspect * e)
    r.cd0, r.drag_components, r.oswald_e, r.k_induced = cd0, comps, e, k_ind
    r.ld_max = 0.5 / math.sqrt(cd0 * k_ind)
    r.cl_ld_max = math.sqrt(cd0 / k_ind)

    def drag(v, n=1.0):
        q = 0.5 * rho * v * v
        cl = n * W / (q * S)
        return q * S * (cd0 + k_ind * cl * cl), cl

    def t_avail(v):
        return thrust_available(v, p_max, rho, a_d, k_p)

    # ---------------- trim (cruise) -------------------------------------------
    v_c = mis.cruise_speed
    q_c = 0.5 * rho * v_c ** 2
    cl_c = W / (q_c * S)
    k_cg = (d.mp.xcg - g.x_ac_w) / cbar
    l_cg = g.l_h_cg / cbar
    cl_wb = (cl_c - ae.cm_ac_wing / l_cg) / (1 + k_cg / l_cg)
    tail_term = cl_c - cl_wb
    cl_h_c = tail_term / (cfg.ht_eta * ht.area / S)
    i_w = cl_wb / ae.cla_wb + ae.alpha0_wing_deg * DEG               # at fuselage alpha = 0
    eps_c = ae.deda * (i_w - ae.alpha0_wing_deg * DEG)
    i_h = cl_h_c / ae.cla_h + eps_c
    r.cl_cruise, r.cl_wb_cruise, r.cl_h_cruise = cl_c, cl_wb, cl_h_c
    r.i_w_deg, r.i_h_deg, r.eps_cruise_deg = i_w / DEG, i_h / DEG, eps_c / DEG

    tau_e = flap_effectiveness(cfg.elevator_chord_ratio)
    tau_a = flap_effectiveness(cfg.aileron_chord_ratio)
    r.tau_e, r.tau_a = tau_e, tau_a

    def elevator_for(cl_wb_req, extra_tail_alpha=0.0):
        """Elevator [deg] to trim a wing-body CL, plus pitch-rate tail alpha."""
        t_term = (ae.cm_ac_wing + cl_wb_req * k_cg) / l_cg
        cl_h = t_term / (cfg.ht_eta * ht.area / S)
        alpha_w = cl_wb_req / ae.cla_wb + ae.alpha0_wing_deg * DEG
        alpha_f = alpha_w - i_w
        alpha_h = alpha_f + i_h - ae.deda * (alpha_w - ae.alpha0_wing_deg * DEG) + extra_tail_alpha
        de = (cl_h / ae.cla_h - alpha_h) / tau_e
        return de / DEG, cl_h, alpha_f / DEG

    r.de_stall_deg, r.cl_h_stall, r.alpha_stall_deg = elevator_for(ae.clmax_wing)
    v_corner = math.sqrt(2 * mis.limit_load_factor * W / (rho * S * ae.clmax_trimmed))
    q_pitch = G0 * (mis.limit_load_factor - 1) / v_corner
    r.de_corner_deg, r.cl_h_corner, _ = elevator_for(ae.clmax_wing, q_pitch * g.l_h_cg / v_corner)
    r.pitch_rate_corner_dps = q_pitch / DEG

    # ---------------- longitudinal dynamics -----------------------------------
    vh_cg = ht.area * g.l_h_cg / (S * cbar)
    cmq = -2.2 * cfg.ht_eta * vh_cg * ae.cla_h * (g.l_h_cg / cbar)      # 1.1 x tail (wing+body)
    cmad = -2.0 * cfg.ht_eta * vh_cg * ae.cla_h * (g.l_h_cg / cbar) * ae.deda
    cma = -ae.cla_total * d.stab.static_margin
    mu = 2 * m / (rho * S * cbar)
    hm = d.stab.static_margin - cmq / (2 * mu)                            # maneuver margin
    cmde = -cfg.ht_eta * vh_cg * ae.cla_h * tau_e
    r.cmq, r.cmadot, r.cma, r.cmde, r.maneuver_margin = cmq, cmad, cma, cmde, hm
    r.elevator_per_g_deg = -cl_c * hm / cmde / DEG

    def short_period(v):
        q = 0.5 * rho * v * v
        z_a = -q * S * (ae.cla_total + cd0) / m
        m_a = q * S * cbar * cma / d.mp.iyy
        m_q = q * S * cbar * cmq * cbar / (2 * v) / d.mp.iyy
        m_ad = q * S * cbar * cmad * cbar / (2 * v) / d.mp.iyy
        wn2 = z_a * m_q / v - m_a
        wn = math.sqrt(max(wn2, 0.0))
        zeta = -(m_q + m_ad + z_a / v) / (2 * wn) if wn > 0 else float("nan")
        n_alpha = q * S * ae.cla_total / W
        return wn, zeta, wn2 / n_alpha

    r.sp_cruise = short_period(v_c)
    r.sp_corner = short_period(v_corner)
    # Handling-quality bands (MIL-F-8785C) are for full-size aircraft. Under Froude
    # scaling (geometric scale 1/N) frequencies grow by sqrt(N) while n/alpha is
    # unchanged, so CAP_model = N * CAP_full. Compare against a 10 m-span reference.
    r.froude_scale = 10.0 / b
    r.cap_full_scale_equiv = r.sp_cruise[2] / r.froude_scale

    # ---------------- lateral-directional --------------------------------------
    eta_sig = ae.eta_sigma_v
    cnb_v = eta_sig * ae.cla_v * (vt.area / S) * (g.l_v_cg / b)
    r.cn_beta = cnb_v + d.stab.cnb_fus
    clb_gamma = d.stab.dclb_dgamma * g.dihedral_deg * DEG
    clb_v = -eta_sig * ae.cla_v * (vt.area / S) * ((g.z_ac_v - d.mp.zcg) / b)
    r.cl_beta = clb_gamma + clb_v + d.stab.clb_zw
    r.vt_volume = vt.area * g.l_v / (S * b)
    r.ht_volume = ht.area * g.l_h / (S * cbar)
    # spiral criterion E = Clb*Cnr - Cnb*Clr  (> 0 stable)
    cnr = -2 * eta_sig * ae.cla_v * (vt.area / S) * (g.l_v_cg / b) ** 2 - cd0 / 4
    clr = (8 * cl_c * wing.int_cy2(0, wing.semi_span) / (S * b * b)
           + 2 * eta_sig * ae.cla_v * (vt.area / S) * g.l_v_cg * (g.z_ac_v - d.mp.zcg) / b ** 2)
    r.cnr, r.clr = cnr, clr
    r.spiral_E = r.cl_beta * cnr - r.cn_beta * clr
    r.dutch_roll_wn = math.sqrt(q_c * S * b * r.cn_beta / d.mp.izz)

    # ---------------- roll performance & aileron sizing --------------------------
    s = wing.semi_span
    da_max = cfg.aileron_max_deflection_deg
    k_d = deflection_correction(da_max)
    clp = (-4 * (ae.cla_w + cd0) / (S * b * b) * wing.int_cy2(0, s)
           - 4 * cfg.ht_eta * (ae.cla_h + cd0) / (S * b * b) * ht.int_cy2(0, ht.semi_span))
    eta_o = cfg.aileron_eta_outboard

    def helix(eta_i):
        clda = 2 * ae.cla_w * tau_a / (S * b) * wing.int_cy(eta_i * s, eta_o * s)
        return -clda / clp * da_max * DEG * k_d, clda

    if helix(0.35)[0] < mis.roll_helix_target:
        eta_i = 0.35
    else:
        eta_i = bisect(lambda e_: helix(e_)[0] - mis.roll_helix_target, 0.35, eta_o - 0.05)
    r.aileron_eta_inboard = eta_i
    r.roll_helix, r.cl_da = helix(eta_i)
    r.cl_p = clp

    def roll(v):
        q = 0.5 * rho * v * v
        l_p = q * S * b * clp * (b / (2 * v)) / d.mp.ixx                 # 1/s
        tau = -1 / l_p
        p_ss = r.roll_helix * 2 * v / b
        t90 = bisect(lambda t: p_ss * (t - tau * (1 - math.exp(-t / tau))) - math.pi / 2, 1e-4, 10)
        return p_ss / DEG, tau, t90

    r.roll_cruise = roll(v_c)
    r.roll_fast = roll(1.5 * v_c)

    # ---------------- performance ----------------------------------------------
    vs = mis.stall_speed
    r.v_stall_check = math.sqrt(2 * W / (rho * S * ae.clmax_trimmed))
    r.wing_loading = W / S
    r.v_corner = v_corner
    n = mis.limit_load_factor
    r.turn_rate_inst_dps = G0 * math.sqrt(n * n - 1) / v_corner / DEG
    r.turn_radius_corner = v_corner ** 2 / (G0 * math.sqrt(n * n - 1))
    r.static_thrust = d.prop.static_thrust
    r.vmax = bisect(lambda v: t_avail(v) - drag(v)[0], v_c, 120.0)

    best = (0, 0, 0)
    v = 1.1 * vs
    while v < r.vmax:
        q = 0.5 * rho * v * v
        n_aero = q * S * ae.clmax_trimmed / W
        excess = t_avail(v) - q * S * cd0
        n_thr = math.sqrt(max(excess, 0) * q * S / k_ind) / W if excess > 0 else 0
        n_s = min(n_aero, n_thr, n)
        if n_s > 1:
            w_turn = G0 * math.sqrt(n_s * n_s - 1) / v / DEG
            if w_turn > best[0]:
                best = (w_turn, v, n_s)
        v += 0.1
    r.sustained_turn_dps, r.sustained_turn_v, r.sustained_turn_n = best

    def p_elec(v):
        t, _ = drag(v)
        return shaft_power_for_thrust(t, v, rho, a_d, k_p) / eta_chain

    e_wh = d.items_by_name["Battery"] * cfg.battery_specific_energy * cfg.battery_usable_fraction
    v_grid = [1.2 * vs + 0.05 * i for i in range(int((r.vmax - 1.2 * vs) / 0.05))]
    v_e = min(v_grid, key=p_elec)
    v_r = min(v_grid, key=lambda v: p_elec(v) / v)
    r.battery_energy_usable_wh = e_wh
    r.v_best_endurance, r.p_best_endurance = v_e, p_elec(v_e)
    r.endurance_min = e_wh / p_elec(v_e) * 60
    r.v_best_range = v_r
    r.range_km = e_wh * 3600 / (p_elec(v_r) / v_r) / 1000
    r.p_cruise = p_elec(v_c)
    r.endurance_cruise_min = e_wh / r.p_cruise * 60
    r.prop_eff_cruise = drag(v_c)[0] * v_c / shaft_power_for_thrust(drag(v_c)[0], v_c, rho, a_d, k_p)
    r.climb_rate_max = max((t_avail(v) - drag(v)[0]) * v / W for v in v_grid)
    r.re_wing_cruise = rho * v_c * cbar / atm.mu
    return r


# =============================================================================
# 7. REPORT
# =============================================================================
def report(d, r):
    w, ht, vt, g, ae = d.wing, d.ht, d.vt, d.geo, d.aero
    mis, cfg = d.mission, d.cfg
    line = "-" * 78
    out = []
    P = out.append
    P("=" * 78)
    P("  KESTREL-A1  |  agility-optimized UAV  |  conceptual design summary")
    P("=" * 78)
    P(f"  Design point : h = {d.atm.h:.0f} m (ISA{d.atm.T - (288.15 - 0.0065 * d.atm.h):+.0f} K), "
      f"rho = {d.atm.rho:.4f} kg/m3, sizing loop converged in {d.iterations} iterations")
    P(line)
    P("  MASS & BALANCE")
    P(f"    MTOW                     {d.mp.mass:8.3f} kg   (W = {d.mp.mass * G0:.1f} N)")
    for name, m, x, z in group_items(d.items):
        P(f"      {name:<24}{m:8.3f} kg  {100 * m / d.mp.mass:5.1f}%   x = {x:6.3f} m")
    P(f"    CG  x = {d.mp.xcg:.4f} m ({(d.mp.xcg - g.x_w - w.x_mac_le) / w.mac * 100:.1f}% MAC), "
      f"z = {d.mp.zcg:+.4f} m")
    P(f"    Inertias  Ixx = {d.mp.ixx:.4f}  Iyy = {d.mp.iyy:.4f}  Izz = {d.mp.izz:.4f} kg m2")
    P(line)
    P("  GEOMETRY")
    P(f"    Wing   S = {w.area:.4f} m2  b = {w.span:.3f} m  A = {w.aspect:.1f}  taper = {w.taper:.2f}  "
      f"MAC = {w.mac:.4f} m")
    P(f"           c_root = {w.root_chord:.4f}  c_tip = {w.tip_chord:.4f} m  LE sweep = "
      f"{math.degrees(math.atan(w.tan_sweep(0))):.2f} deg  dihedral = {g.dihedral_deg:.2f} deg")
    P(f"           root LE x = {g.x_w:.4f} m ({g.x_w / d.fus.length * 100:.1f}% L)  incidence = "
      f"{r.i_w_deg:+.2f} deg  washout = {cfg.wing_washout_deg:.1f} deg")
    P(f"           airfoils NACA {int(cfg.wing_camber * 100)}{int(cfg.wing_camber_loc * 10)}"
      f"{int(round(cfg.wing_tc_root * 100)):02d} -> "
      f"NACA {int(cfg.wing_camber * 100)}{int(cfg.wing_camber_loc * 10)}"
      f"{int(round(cfg.wing_tc_tip * 100)):02d},  Re_MAC(cruise) = {r.re_wing_cruise:,.0f}")
    P(f"    H-tail S = {ht.area:.4f} m2  b = {ht.span:.3f} m  c_r = {ht.root_chord:.4f}  "
      f"c_t = {ht.tip_chord:.4f} m  V_H = {r.ht_volume:.3f}  i_h = {r.i_h_deg:+.2f} deg")
    P(f"    V-tail S = {vt.area:.4f} m2  h = {vt.span:.3f} m  c_r = {vt.root_chord:.4f}  "
      f"c_t = {vt.tip_chord:.4f} m  V_V = {r.vt_volume:.4f}")
    P(f"    Fuselage L = {d.fus.length:.3f} m  W x H = {cfg.fuselage_width:.3f} x "
      f"{cfg.fuselage_height:.3f} m  fineness = {d.fprop.fineness:.1f}  S_wet = "
      f"{d.fprop.wetted_area:.3f} m2")
    P(f"    Tail arms l_h = {g.l_h:.4f} m ({g.l_h / w.mac:.2f} MAC)  l_v = {g.l_v:.4f} m")
    P(f"    Prop D = {d.prop.diameter:.3f} m ({d.prop.diameter / 0.0254:.1f} in), "
      f"{cfg.prop_blades} blades, folding")
    P(f"    Ailerons {r.aileron_eta_inboard * 100:.0f}-{cfg.aileron_eta_outboard * 100:.0f}% semispan, "
      f"{cfg.aileron_chord_ratio * 100:.0f}% c;  elevator {cfg.elevator_chord_ratio * 100:.0f}% c;  "
      f"rudder {cfg.rudder_chord_ratio * 100:.0f}% c")
    P(line)
    P("  AERODYNAMICS")
    P(f"    CLa wing {ae.cla_w:.3f}  wing-body {ae.cla_wb:.3f}  h-tail {ae.cla_h:.3f}  "
      f"fin {ae.cla_v:.3f}  total {ae.cla_total:.3f} /rad")
    P(f"    alpha_L0 airfoil {ae.alpha0_airfoil_deg:.2f} deg, wing {ae.alpha0_wing_deg:.2f} deg; "
      f"cm_ac {ae.cm_ac_wing:.4f};  de/da = {ae.deda:.3f}")
    P(f"    CLmax wing {ae.clmax_wing:.3f}  trimmed {ae.clmax_trimmed:.3f}  "
      f"(check V_stall = {r.v_stall_check:.2f} m/s)")
    P(f"    CD0 = {r.cd0:.4f}  e = {r.oswald_e:.3f}  (L/D)max = {r.ld_max:.1f} at CL = "
      f"{r.cl_ld_max:.3f}")
    for name, cd, re, ff in r.drag_components:
        extra = f"  Re = {re:,.0f}  FF = {ff:.3f}" if re else ""
        P(f"      {name:<26} CD0 = {cd:.5f}{extra}")
    P(f"      + {cfg.leakage_protuberance * 100:.0f}% leakage & protuberance")
    P(line)
    P("  LONGITUDINAL STABILITY & CONTROL")
    P(f"    Neutral point x = {g.x_np:.4f} m;  static margin = {d.stab.static_margin * 100:.2f}% MAC "
      f"(target {mis.static_margin_target * 100:.1f}%)")
    P(f"    Fuselage Cma = +{ae.cma_fus:.4f}/rad (K_fus {ae.k_fus:.3f})  ->  "
      f"NP shift {-ae.cma_fus / ae.cla_total * 100:.1f}% MAC")
    P(f"    Cma = {r.cma:.4f}  Cmq = {r.cmq:.3f}  Cma_dot = {r.cmadot:.3f}  Cm_de = {r.cmde:.4f} /rad")
    P(f"    Cruise trim: CL = {r.cl_cruise:.3f}, tail CL = {r.cl_h_cruise:+.3f}, elevator = 0 by design")
    P(f"    Stall trim : elevator {r.de_stall_deg:+.1f} deg, tail CL {r.cl_h_stall:+.3f}, "
      f"fuselage alpha {r.alpha_stall_deg:.1f} deg")
    P(f"    {mis.limit_load_factor:.0f} g pull at V* : elevator {r.de_corner_deg:+.1f} deg "
      f"(limit +/-{cfg.elevator_max_deflection_deg:.0f}), tail CL {r.cl_h_corner:+.3f} "
      f"(limit +/-{cfg.ht_clmax:.2f}), pitch rate {r.pitch_rate_corner_dps:.0f} deg/s")
    P(f"    Maneuver margin {r.maneuver_margin * 100:.1f}% MAC;  elevator per g (cruise) "
      f"{r.elevator_per_g_deg:.2f} deg/g")
    wn, z, cap = r.sp_cruise
    P(f"    Short period @ {mis.cruise_speed:.0f} m/s: wn = {wn:.2f} rad/s ({wn / 2 / math.pi:.2f} Hz), "
      f"zeta = {z:.2f}, CAP = {cap:.2f}")
    wn, z, cap = r.sp_corner
    P(f"    Short period @ V*      : wn = {wn:.2f} rad/s ({wn / 2 / math.pi:.2f} Hz), "
      f"zeta = {z:.2f}, CAP = {cap:.2f}")
    P(f"    CAP Froude-scaled to a 10 m-span aircraft (scale {r.froude_scale:.1f}): "
      f"{r.cap_full_scale_equiv:.2f}  (Level 1 band 0.28-3.6)")
    P(line)
    P("  LATERAL-DIRECTIONAL")
    P(f"    Cn_beta = {r.cn_beta:+.4f}/rad (fin {r.cn_beta - d.stab.cnb_fus:+.4f}, fuselage "
      f"{d.stab.cnb_fus:+.4f})")
    P(f"    Cl_beta = {r.cl_beta:+.4f}/rad  (dihedral {g.dihedral_deg:+.2f} deg)")
    P(f"    Spiral E = Clb*Cnr - Cnb*Clr = {r.spiral_E:+.5f}  "
      f"({'stable' if r.spiral_E > 0 else 'slowly divergent - normal for agile airframes, autopilot holds it'})")
    P(f"    Dutch roll wn ~ {r.dutch_roll_wn:.2f} rad/s")
    P(f"    Cl_da = {r.cl_da:.4f}/rad  Cl_p = {r.cl_p:.4f}  ->  pb/2V = {r.roll_helix:.3f} "
      f"at {cfg.aileron_max_deflection_deg:.0f} deg")
    for label, (p, tau, t90) in (("cruise", r.roll_cruise), ("1.5 x cruise", r.roll_fast)):
        P(f"    Roll @ {label:<12}: p_ss = {p:5.0f} deg/s, tau_roll = {tau:.3f} s, 0->90 deg in "
          f"{t90:.2f} s")
    P(line)
    P("  PERFORMANCE")
    P(f"    W/S = {r.wing_loading:.1f} N/m2   static T/W = {r.static_thrust / (d.mp.mass * G0):.2f}   "
      f"P_shaft,max = {d.prop.p_shaft_max:.0f} W  ({d.prop.p_shaft_max / d.mp.mass:.0f} W/kg)")
    P(f"    V_stall {mis.stall_speed:.1f}  V_corner {r.v_corner:.1f}  V_max {r.vmax:.1f} m/s "
      f"(power-limited; pick prop pitch speed ~1.2 V_max)")
    P(f"    Instantaneous turn at {mis.limit_load_factor:.0f} g: {r.turn_rate_inst_dps:.0f} deg/s, "
      f"radius {r.turn_radius_corner:.1f} m")
    P(f"    Best sustained turn: {r.sustained_turn_dps:.0f} deg/s at {r.sustained_turn_v:.1f} m/s, "
      f"n = {r.sustained_turn_n:.2f}")
    P(f"    Max climb rate {r.climb_rate_max:.1f} m/s;  prop efficiency at cruise {r.prop_eff_cruise:.2f}")
    P(f"    Battery {r.battery_energy_usable_wh:.0f} Wh usable: endurance {r.endurance_min:.0f} min "
      f"at {r.v_best_endurance:.1f} m/s ({r.p_best_endurance:.0f} W), "
      f"{r.endurance_cruise_min:.0f} min at cruise ({r.p_cruise:.0f} W)")
    P(f"    Range {r.range_km:.0f} km at {r.v_best_range:.1f} m/s (no reserve, no wind)")
    P(line)
    P("  STRUCTURE (ultimate n = {:.1f})".format(d.struct.n_ult))
    P(f"    Root bending moment {d.struct.root_bending_moment:.1f} N m, spar depth "
      f"{d.struct.spar_depth * 1000:.1f} mm -> carbon cap area {d.struct.spar_cap_area * 1e6:.2f} mm2 "
      f"each ({d.struct.spar_cap_mass * 1000:.1f} g total)")
    P("    -> the wing is minimum-gauge dominated: the high g limit costs almost no mass.")
    P("=" * 78)
    return "\n".join(out)


def checks(d, r):
    """Pass/fail list against the requirements and physical limits."""
    mis, cfg = d.mission, d.cfg
    c = [
        ("Static margin on target", abs(d.stab.static_margin - mis.static_margin_target) < 1e-3),
        ("Stall speed met (trimmed)", r.v_stall_check <= mis.stall_speed + 1e-3),
        ("Cruise >= 1.3 V_stall", mis.cruise_speed >= 1.3 * mis.stall_speed),
        ("Elevator trims CLmax", abs(r.de_stall_deg) <= cfg.elevator_max_deflection_deg),
        ("Elevator holds n_limit at V*", abs(r.de_corner_deg) <= cfg.elevator_max_deflection_deg),
        ("Tail not stalled in pull-up", abs(r.cl_h_corner) <= cfg.ht_clmax),
        ("Cn_beta > 0", r.cn_beta > 0),
        ("Cl_beta < 0", r.cl_beta < 0),
        ("Roll helix target met", r.roll_helix >= mis.roll_helix_target - 1e-4),
        ("Short-period zeta 0.35-1.3", 0.35 <= r.sp_cruise[1] <= 1.3),
        ("CAP Level 1 (0.28-3.6, Froude-scaled to 10 m span)", 0.28 <= r.cap_full_scale_equiv <= 3.6),
        ("Wing placement not clamped", 0.12 < d.geo.x_w / d.fus.length < 0.55),
        ("V_max > corner speed", r.vmax > r.v_corner),
    ]
    return c


# =============================================================================
# 8. OPENVSP MODEL
# =============================================================================
class VSPBuilder:
    """Thin, defensive wrapper: parameter names that changed between OpenVSP
    versions produce a warning instead of a crash."""

    def __init__(self, vsp):
        self.vsp = vsp
        self.warnings = []

    # ---------- parameter helpers -------------------------------------------
    def set(self, cid, name, group, val, required=True):
        vsp = self.vsp
        try:
            pid = vsp.GetParm(cid, name, group)
            if pid and vsp.ValidParm(pid):
                vsp.SetParmVal(pid, float(val))
                return True
        except Exception:
            pass
        if required:
            self.warnings.append(f"parm {group}:{name} not found")
        return False

    def set_any(self, cid, candidates, group, val):
        for nm in candidates:
            if self.set(cid, nm, group, val, required=False):
                return True
        self.warnings.append(f"none of {candidates} found in group {group}")
        return False

    def set_xsec(self, xsec, name, val):
        try:
            pid = self.vsp.GetXSecParm(xsec, name)
            if pid and self.vsp.ValidParm(pid):
                self.vsp.SetParmVal(pid, float(val))
                return True
        except Exception:
            pass
        self.warnings.append(f"xsec parm {name} not found")
        return False

    def add_geom(self, types, name, parent=""):
        for t in types:
            try:
                gid = self.vsp.AddGeom(t, parent)
                if gid:
                    self.vsp.SetGeomName(gid, name)
                    return gid
            except Exception:
                continue
        raise RuntimeError(f"could not create any of {types}")

    def place(self, gid, x=0.0, y=0.0, z=0.0, rx=0.0, ry=0.0, rz=0.0):
        for nm, v in (("X_Rel_Location", x), ("Y_Rel_Location", y), ("Z_Rel_Location", z),
                      ("X_Rel_Rotation", rx), ("Y_Rel_Rotation", ry), ("Z_Rel_Rotation", rz)):
            self.set(gid, nm, "XForm", v)

    def in_set(self, gid, idx):
        try:
            self.vsp.SetSetFlag(gid, idx, True)
        except Exception:
            self.warnings.append("SetSetFlag failed")

    def no_mass(self, gid):
        """Surfaces carry no volumetric mass: every mass is an explicit point."""
        self.set(gid, "Density", "Mass_Props", 0.0, required=False)

    # ---------- components ----------------------------------------------------
    def fuselage(self, fus: Fuselage):
        vsp = self.vsp
        fid = self.add_geom(["FUSELAGE"], "Fuselage")
        self.set(fid, "Length", "Design", fus.length)
        surf = vsp.GetXSecSurf(fid, 0)
        n_target = len(fus.stations)
        n = vsp.GetNumXSec(surf)
        while n < n_target:
            vsp.InsertXSec(fid, 1, vsp.XS_ELLIPSE)
            n = vsp.GetNumXSec(surf)
        while n > n_target:
            vsp.CutXSec(fid, 1)
            n = vsp.GetNumXSec(surf)
        for i in range(n_target):
            vsp.ChangeXSecShape(surf, i, vsp.XS_ELLIPSE)
        # Positions may be clamped between neighbours, so sweep back and forth.
        order = list(range(1, n_target - 1))
        for sweep in (order, order[::-1], order, order[::-1]):
            for i in sweep:
                xs = vsp.GetXSec(surf, i)
                self.set_xsec(xs, "XLocPercent", fus.stations[i][0])
        for i, (u, wf, hf, zf) in enumerate(fus.stations):
            xs = vsp.GetXSec(surf, i)
            vsp.SetXSecWidthHeight(xs, fus.width * wf, fus.height * hf)
            self.set_xsec(xs, "ZLocPercent", fus.height * zf / fus.length)
        # close the ends (nose is also covered by the spinner)
        self.set(fid, "CapUMinOption", "EndCap", getattr(vsp, "ROUND_END_CAP", 2), required=False)
        self.set(fid, "CapUMaxOption", "EndCap", getattr(vsp, "ROUND_END_CAP", 2), required=False)
        self.set(fid, "Tess_W", "Shape", 25, required=False)
        return fid

    def lifting_surface(self, name, pf: Planform, x, y, z, incidence_deg, dihedral_deg,
                        twist_tip_deg, sections, rot_x=0.0):
        """sections = [(camber, camber_loc, t/c) root, ... tip]"""
        vsp = self.vsp
        wid = self.add_geom(["WING"], name)
        if not pf.symmetric:
            self.set(wid, "Sym_Planar_Flag", "Sym", 0)
        try:
            vsp.SetDriverGroup(wid, 1, vsp.SPAN_WSECT_DRIVER, vsp.ROOTC_WSECT_DRIVER,
                               vsp.TIPC_WSECT_DRIVER)
        except Exception:
            self.warnings.append(f"{name}: SetDriverGroup failed")
        vsp.Update()
        self.set(wid, "Span", "XSec_1", pf.semi_span)
        self.set(wid, "Root_Chord", "XSec_1", pf.root_chord)
        self.set(wid, "Tip_Chord", "XSec_1", pf.tip_chord)
        self.set(wid, "Sweep_Location", "XSec_1", 0.25)
        self.set(wid, "Sweep", "XSec_1", pf.sweep_c4 / DEG)
        self.set(wid, "Dihedral", "XSec_1", dihedral_deg)
        self.set(wid, "Twist_Location", "XSec_1", 0.25, required=False)
        self.set(wid, "Twist", "XSec_1", twist_tip_deg)
        self.set(wid, "SectTess_U", "XSec_1", 16, required=False)
        self.set(wid, "Tess_W", "Shape", 33, required=False)
        surf = vsp.GetXSecSurf(wid, 0)
        for i, (mc, pc, tc) in enumerate(sections):
            vsp.ChangeXSecShape(surf, i, vsp.XS_FOUR_SERIES)
            xs = vsp.GetXSec(surf, i)
            self.set_xsec(xs, "Camber", mc)
            self.set_xsec(xs, "CamberLoc", pc if mc > 0 else 0.4)
            self.set_xsec(xs, "ThickChord", tc)
        self.place(wid, x, y, z, rx=rot_x, ry=incidence_deg)
        vsp.Update()
        return wid

    def control_surface(self, wid, name, eta0, eta1, cf_c):
        vsp = self.vsp
        try:
            ss = vsp.AddSubSurf(wid, vsp.SS_CONTROL, 0)
        except Exception as exc:
            self.warnings.append(f"{name}: AddSubSurf failed ({exc})")
            return None
        try:
            vsp.SetSubSurfName(wid, ss, name)
        except Exception:
            pass
        values = {"EtaFlag": 1, "EtaStart": eta0, "EtaEnd": eta1,
                  "Length_C_Start": cf_c, "Length_C_End": cf_c, "SE_Const_Flag": 1}
        found = {}
        try:
            for pid in vsp.GetSubSurfParmIDs(ss):
                found[vsp.GetParmName(pid)] = pid
        except Exception:
            pass
        try:
            grp = f"SS_Control_{vsp.GetSubSurfIndex(ss) + 1}"
        except Exception:
            grp = "SS_Control_1"
        for nm, val in values.items():
            if nm in found:
                vsp.SetParmVal(found[nm], float(val))
            elif not self.set(wid, nm, grp, val, required=False) and nm in (
                    "EtaStart", "EtaEnd", "Length_C_Start"):
                self.warnings.append(f"{name}: control-surface parm {nm} not set")
        return ss

    def point_mass(self, name, mass, x, z, parent=""):
        gid = self.add_geom(["BLANK"], f"m_{name}", parent)
        self.place(gid, x, 0.0, z)
        self.set_any(gid, ["PointMassFlag", "Point_Mass_Flag"], "Mass", 1)
        self.set_any(gid, ["PointMass", "Point_Mass"], "Mass", mass)
        self.in_set(gid, MASS_SET)
        return gid

    def user_parm(self, name, val, group="KestrelDesign"):
        try:
            pid = self.vsp.AddUserParm(self.vsp.PARM_DOUBLE_TYPE, name, group)
            self.vsp.SetParmValLimits(pid, float(val), -1e12, 1e12)
        except Exception:
            self.warnings.append(f"user parm {name} not created")


def build_openvsp(vsp, d, r, out_path, export_step=False):
    cfg, w, ht, vt, g = d.cfg, d.wing, d.ht, d.vt, d.geo
    B = VSPBuilder(vsp)
    vsp.VSPRenew()
    try:
        vsp.SetSetName(AERO_SET, "Aero")
        vsp.SetSetName(MASS_SET, "MassModel")
    except Exception:
        B.warnings.append("SetSetName failed")
    ids = {}

    # ---- fuselage ---------------------------------------------------------------
    ids["fuselage"] = B.fuselage(d.fus)
    # ---- wing -----------------------------------------------------------------
    mc, pc = cfg.wing_camber, cfg.wing_camber_loc
    ids["wing"] = B.lifting_surface(
        "Wing", w, g.x_w, 0.0, g.z_w, r.i_w_deg, g.dihedral_deg, cfg.wing_washout_deg,
        [(mc, pc, cfg.wing_tc_root), (mc, pc, cfg.wing_tc_tip)])
    B.control_surface(ids["wing"], "Aileron", r.aileron_eta_inboard, cfg.aileron_eta_outboard,
                      cfg.aileron_chord_ratio)
    # ---- horizontal tail ------------------------------------------------------
    ids["htail"] = B.lifting_surface(
        "HorizontalTail", ht, g.x_h, 0.0, g.z_h, r.i_h_deg, 0.0, 0.0,
        [(0.0, 0.4, cfg.ht_tc), (0.0, 0.4, cfg.ht_tc)])
    B.control_surface(ids["htail"], "Elevator", cfg.elevator_eta_inboard, 0.98,
                      cfg.elevator_chord_ratio)
    # ---- vertical tail (wing rotated 90 deg about x, no symmetry) ---------------
    ids["vtail"] = B.lifting_surface(
        "VerticalTail", vt, g.x_v, 0.0, g.z_v_root, 0.0, 0.0, 0.0,
        [(0.0, 0.4, cfg.vt_tc), (0.0, 0.4, cfg.vt_tc)], rot_x=90.0)
    B.control_surface(ids["vtail"], "Rudder", 0.05, 0.95, cfg.rudder_chord_ratio)
    # ---- spinner, propeller, gimbal --------------------------------------------------
    w_nose, h_nose, z_nose = d.fus.section(0.0)
    d_sp = 0.5 * (w_nose + h_nose)
    l_sp = 1.3 * d_sp
    ids["spinner"] = B.add_geom(["POD"], "Spinner")
    B.set(ids["spinner"], "Length", "Design", l_sp)
    B.set(ids["spinner"], "FineRatio", "Design", l_sp / d_sp)
    B.place(ids["spinner"], -l_sp * 0.55, 0.0, z_nose)
    ids["prop"] = B.add_geom(["PROP"], "Propeller")
    B.set(ids["prop"], "Diameter", "Design", d.prop.diameter)
    B.set(ids["prop"], "NumBlade", "Design", cfg.prop_blades)
    B.place(ids["prop"], cfg.x_prop_abs, 0.0, z_nose)
    r_g = cfg.gimbal_diameter / 2
    x_g = cfg.x_gimbal * d.fus.length
    z_g = d.fus.section(x_g)[2] - d.fus.section(x_g)[1] / 2 - 0.35 * r_g
    ids["gimbal"] = B.add_geom(["POD"], "GimbalTurret")
    B.set(ids["gimbal"], "Length", "Design", 2 * r_g)
    B.set(ids["gimbal"], "FineRatio", "Design", 1.0)
    B.place(ids["gimbal"], x_g - r_g, 0.0, z_g)

    for k in ("fuselage", "wing", "htail", "vtail"):
        B.in_set(ids[k], AERO_SET)
    for k in ids:
        B.no_mass(ids[k])

    # ---- point masses at the computed CGs (Mass Properties check) ----------------
    for name, m, x, z in group_items(d.items):
        B.point_mass(name.replace(" ", "_").replace("&", "and"), m, x, z)

    # ---- design data travels with the model --------------------------------------
    for name, val in (("MTOW_kg", d.mp.mass), ("Xcg_m", d.mp.xcg), ("Zcg_m", d.mp.zcg),
                      ("Xnp_m", g.x_np), ("StaticMargin", d.stab.static_margin),
                      ("Sref_m2", w.area), ("bref_m", w.span), ("cref_m", w.mac),
                      ("CD0", r.cd0), ("Vstall_ms", d.mission.stall_speed),
                      ("Vcruise_ms", d.mission.cruise_speed), ("Vcorner_ms", r.v_corner),
                      ("nLimit", d.mission.limit_load_factor), ("RollHelix", r.roll_helix),
                      ("Ixx", d.mp.ixx), ("Iyy", d.mp.iyy), ("Izz", d.mp.izz)):
        B.user_parm(name, val)

    vsp.Update()
    # ---- read back OpenVSP's own planform numbers as a consistency check -------------
    try:
        s_vsp = vsp.GetParmVal(ids["wing"], "TotalArea", "WingGeom")
        b_vsp = vsp.GetParmVal(ids["wing"], "TotalSpan", "WingGeom")
        print(f"  OpenVSP wing: TotalArea = {s_vsp:.4f} m2 (design {w.area:.4f}), "
              f"TotalSpan = {b_vsp:.4f} m (design {w.span:.4f})  "
              f"[the fuselage-mounted root is included in both]")
    except Exception:
        pass

    vsp.SetVSP3FileName(out_path)
    vsp.WriteVSPFile(out_path, vsp.SET_ALL)
    print(f"  Wrote {out_path}")
    if export_step:
        step_path = os.path.splitext(out_path)[0] + ".stp"
        try:
            vsp.ExportFile(step_path, AERO_SET, vsp.EXPORT_STEP)
            print(f"  Wrote {step_path}")
        except Exception as exc:
            B.warnings.append(f"STEP export failed: {exc}")
    return ids, B.warnings


def run_vspaero_check(vsp, d, r, log=print):
    """VLM alpha sweep about the design CG; compares the static margin."""
    w = d.wing
    geom_an, sweep_an = "VSPAEROComputeGeometry", "VSPAEROSweep"

    def set_inputs(an, ints=None, dbls=None):
        names = set(vsp.GetAnalysisInputNames(an))
        for k, v in (ints or {}).items():
            if k in names:
                vsp.SetIntAnalysisInput(an, k, [int(x) for x in v], 0)
        for k, v in (dbls or {}).items():
            if k in names:
                vsp.SetDoubleAnalysisInput(an, k, [float(x) for x in v], 0)

    vsp.SetAnalysisInputDefaults(geom_an)
    names = set(vsp.GetAnalysisInputNames(geom_an))
    if "ThinGeomSet" in names:                        # OpenVSP >= 3.32-ish
        sets = {"ThinGeomSet": [AERO_SET], "GeomSet": [getattr(vsp, "SET_NONE", -1)]}
    else:                                             # older: DegenGeom VLM
        sets = {"GeomSet": [AERO_SET], "AnalysisMethod": [vsp.VORTEX_LATTICE]}
    set_inputs(geom_an, sets)
    log("  VSPAERO: computing geometry ...")
    vsp.ExecAnalysis(geom_an)

    v = d.mission.cruise_speed
    vsp.SetAnalysisInputDefaults(sweep_an)
    set_inputs(sweep_an,
               {**sets, "RefFlag": [getattr(vsp, "MANUAL_REF", 0)], "AlphaNpts": [5],
                "MachNpts": [1], "BetaNpts": [1], "WakeNumIter": [3]},
               {"Sref": [w.area], "bref": [w.span], "cref": [w.mac], "Xcg": [d.mp.xcg],
                "Ycg": [0.0], "Zcg": [d.mp.zcg], "AlphaStart": [-2.0], "AlphaEnd": [6.0],
                "MachStart": [v / d.atm.a], "BetaStart": [0.0],
                "ReCref": [d.atm.rho * v * w.mac / d.atm.mu]})
    log("  VSPAERO: running alpha sweep (-2..6 deg) ...")
    vsp.ExecAnalysis(sweep_an)
    rid = vsp.FindLatestResultsID("VSPAERO_Polar")
    names = list(vsp.GetAllDataNames(rid))

    def pick(cands):
        for c in cands:
            if c in names:
                return list(vsp.GetDoubleResults(rid, c, 0))
        raise KeyError(f"none of {cands} in VSPAERO_Polar ({names})")

    a = pick(["Alpha", "AoA"])
    cl = pick(["CLtot", "CL", "CLo", "CLi"])
    cm = pick(["CMytot", "CMy", "CMyo", "CMyi"])

    def slope(xs, ys):
        mx, my = sum(xs) / len(xs), sum(ys) / len(ys)
        return sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sum((x - mx) ** 2 for x in xs)

    cla = slope(a, cl) / DEG
    cma = slope(a, cm) / DEG
    sm_vlm = -cma / cla
    log(f"  VSPAERO: CLa = {cla:.3f}/rad (hand {d.aero.cla_total:.3f}), Cma = {cma:.3f}/rad, "
        f"SM = {sm_vlm * 100:.1f}% MAC (hand {d.stab.static_margin * 100:.1f}%)")
    log("  Note: the VLM's thin-body fuselage model and the missing propeller normal force")
    log("        make a few % MAC of difference normal at this fidelity.")
    return SimpleNamespace(cla=cla, cma=cma, sm=sm_vlm, alpha=a, cl=cl, cm=cm)


# =============================================================================
# 9. OPTIONAL 3-VIEW PREVIEW (matplotlib)
# =============================================================================
def plot_three_view(d, r, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    w, ht, vt, g, fus = d.wing, d.ht, d.vt, d.geo, d.fus
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9, 10), gridspec_kw={"height_ratios": [1.6, 1]})

    def planform_xy(pf, x0, side=1):
        s = pf.semi_span
        le_r, le_t = x0, x0 + s * pf.tan_sweep(0)
        return ([le_r, le_t, le_t + pf.tip_chord, le_r + pf.root_chord, le_r],
                [0, side * s, side * s, 0, 0])

    # ---- top view --------------------------------------------------------------
    xs = [x for x, *_ in fus.slices(200)]
    ws = [fus.section(x)[0] / 2 for x in xs]
    ax1.fill_betweenx(xs, [-v for v in ws], ws, color="0.75", zorder=2)
    for pf, x0, c in ((w, g.x_w, "#3b6ea8"), (ht, g.x_h, "#5a9e6f")):
        for side in (1, -1):
            px, py = planform_xy(pf, x0, side)
            ax1.fill(py, px, color=c, alpha=0.85, zorder=1)
    s = w.semi_span
    e0, e1 = r.aileron_eta_inboard * s, d.cfg.aileron_eta_outboard * s
    for side in (1, -1):
        yy = [side * e0, side * e1, side * e1, side * e0]
        te0 = g.x_w + e0 * w.tan_sweep(0) + w.chord(e0)
        te1 = g.x_w + e1 * w.tan_sweep(0) + w.chord(e1)
        xx = [te0 - d.cfg.aileron_chord_ratio * w.chord(e0), te1 - d.cfg.aileron_chord_ratio * w.chord(e1),
              te1, te0]
        ax1.fill(yy, xx, color="#e07b39", zorder=3)
    ax1.plot([0], [d.mp.xcg], "ko", ms=7, zorder=5, label="CG")
    ax1.plot([0], [g.x_np], "r^", ms=8, zorder=5, label="Neutral point")
    ax1.plot([-d.prop.diameter / 2, d.prop.diameter / 2], [d.cfg.x_prop_abs] * 2, "k-", lw=3)
    ax1.set_aspect("equal")
    ax1.invert_yaxis()
    ax1.set_xlabel("y [m]")
    ax1.set_ylabel("x [m]")
    ax1.set_title(f"KESTREL-A1 top view  |  b = {w.span:.2f} m, MTOW = {d.mp.mass:.2f} kg, "
                  f"SM = {d.stab.static_margin * 100:.1f}% MAC")
    ax1.legend(loc="lower right")
    ax1.grid(alpha=0.3)

    # ---- side view ---------------------------------------------------------------
    tops = [fus.section(x)[2] + fus.section(x)[1] / 2 for x in xs]
    bots = [fus.section(x)[2] - fus.section(x)[1] / 2 for x in xs]
    ax2.fill_between(xs, bots, tops, color="0.75", zorder=2)
    px, pz = planform_xy(vt, g.x_v)
    ax2.fill(px, [g.z_v_root + v for v in pz], color="#5a9e6f", zorder=1)
    ax2.plot([g.x_w, g.x_w + w.root_chord], [g.z_w, g.z_w - w.root_chord * math.sin(r.i_w_deg * DEG)],
             color="#3b6ea8", lw=4, zorder=3)
    ax2.plot([g.x_h, g.x_h + ht.root_chord], [g.z_h, g.z_h - ht.root_chord * math.sin(r.i_h_deg * DEG)],
             color="#2f6b3f", lw=3, zorder=3)
    x_g = d.cfg.x_gimbal * fus.length
    rg = d.cfg.gimbal_diameter / 2
    zg = fus.section(x_g)[2] - fus.section(x_g)[1] / 2 - 0.35 * rg
    ax2.add_patch(plt.Circle((x_g, zg), rg, color="0.35", zorder=1))
    zn = fus.section(0)[2]
    ax2.plot([d.cfg.x_prop_abs] * 2, [zn - d.prop.diameter / 2, zn + d.prop.diameter / 2], "k-", lw=3)
    ax2.plot([d.mp.xcg], [d.mp.zcg], "ko", ms=7, zorder=5)
    ax2.set_aspect("equal")
    ax2.set_xlabel("x [m]")
    ax2.set_ylabel("z [m]")
    ax2.set_title("Side view")
    ax2.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)
    print(f"  Wrote {path}")


# =============================================================================
# 10. EXPORT & MAIN
# =============================================================================
def to_jsonable(obj):
    if is_dataclass(obj):
        base = asdict(obj)
        if isinstance(obj, Planform):
            for p in ("span", "semi_span", "root_chord", "tip_chord", "mac", "y_mac", "x_ac"):
                base[p] = getattr(obj, p)
        return base
    if isinstance(obj, SimpleNamespace):
        return {k: to_jsonable(v) for k, v in vars(obj).items()}
    if isinstance(obj, dict):
        return {k: to_jsonable(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [to_jsonable(v) for v in obj]
    return obj


def import_openvsp():
    try:
        import openvsp as vsp       # noqa: F401
        return vsp
    except Exception as exc:        # ImportError or DLL / ABI mismatch
        print(f"  OpenVSP Python API not importable ({exc}).")
        print("  -> running sizing only. See the instructions in the file header.")
        return None


def main(argv=None):
    ap = argparse.ArgumentParser(description="Size and build the KESTREL-A1 agile UAV in OpenVSP")
    ap.add_argument("-o", "--out", default="KESTREL_A1.vsp3", help="output .vsp3 path")
    ap.add_argument("--altitude", type=float, default=None, help="design field elevation [m]")
    ap.add_argument("--isa-offset", type=float, default=None, help="ISA temperature offset [K]")
    ap.add_argument("--vspaero", action="store_true", help="run the VSPAERO static-margin check")
    ap.add_argument("--step", action="store_true", help="also export a STEP file for CAD")
    ap.add_argument("--plot", action="store_true", help="write a matplotlib 3-view PNG")
    ap.add_argument("--sizing-only", action="store_true", help="skip OpenVSP entirely")
    ap.add_argument("--verbose", action="store_true", help="print the sizing iterations")
    args = ap.parse_args(argv)

    mis, cfg = Mission(), Configuration()
    if args.altitude is not None:
        mis.design_altitude = args.altitude
    if args.isa_offset is not None:
        mis.isa_offset = args.isa_offset

    print("Sizing KESTREL-A1 ...")
    d = size_aircraft(mis, cfg, verbose=args.verbose)
    r = analyze(d)
    print(report(d, r))
    print("  REQUIREMENT / PHYSICS CHECKS")
    for label, ok in checks(d, r):
        print(f"    [{'PASS' if ok else 'FAIL'}] {label}")

    out_path = os.path.abspath(args.out)
    base = os.path.splitext(out_path)[0]
    with open(base + "_design.json", "w") as fh:
        payload = {"mission": to_jsonable(mis), "configuration": to_jsonable(cfg),
                   "atmosphere": to_jsonable(d.atm), "wing": to_jsonable(d.wing),
                   "htail": to_jsonable(d.ht), "vtail": to_jsonable(d.vt),
                   "fuselage": to_jsonable(d.fprop), "layout": to_jsonable(d.geo),
                   "mass": to_jsonable(d.mp),
                   "mass_items": [dict(name=n, mass=m, x=x, z=z) for n, m, x, z in group_items(d.items)],
                   "aero": to_jsonable(d.aero), "stability": to_jsonable(d.stab),
                   "propulsion": to_jsonable(d.prop), "structure": to_jsonable(d.struct),
                   "analysis": to_jsonable(r)}
        json.dump(payload, fh, indent=2, default=str)
    print(f"  Wrote {base}_design.json")

    if args.plot:
        try:
            plot_three_view(d, r, base + "_3view.png")
        except ImportError:
            print("  matplotlib not installed - skipping the 3-view")

    if args.sizing_only:
        return 0
    vsp = import_openvsp()
    if vsp is None:
        return 0
    print("Building the OpenVSP model ...")
    ids, warnings = build_openvsp(vsp, d, r, out_path, export_step=args.step)
    if args.vspaero:
        try:
            run_vspaero_check(vsp, d, r)
        except Exception as exc:
            print(f"  VSPAERO check skipped: {exc}")
    if warnings:
        print("  OpenVSP API warnings (harmless if the model looks right):")
        for wmsg in sorted(set(warnings)):
            print(f"    - {wmsg}")
    print("Done. Open the .vsp3 in the OpenVSP GUI.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
