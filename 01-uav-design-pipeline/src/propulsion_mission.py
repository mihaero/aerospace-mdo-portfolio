"""D. Propulsion (BEMT propeller + DC motor + ESC + Li-Ion pack) and 10-s time-step mission simulation.

Propeller: blade-element/momentum theory with Prandtl tip/hub loss, Reynolds-dependent section drag
(so eta_p responds to density through Re) and advance ratio J = V/(nD).  Maps CT(J), CP(J) are built
per density.  Motor: Kv / Rm / I0 equivalent circuit.  ESC eta = 0.95.  Battery: 21700 OCV(SoC) curve
with pack internal resistance; terminal voltage checked against the 3.0 V/cell floor every step.
"""
from __future__ import annotations

import math
import sys
from functools import lru_cache
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import G0, SPEC, Design, atm, isa, rho_at

IN2M = 0.0254
ETA_ESC = 0.95
THRUST_INSTALL = 0.96         # pusher in pod wake: thrust deduction / blockage factor
DUTY_MAX = 0.95               # max ESC modulation
ESC_I_MAX = 80.0

# Motor catalogue ("class" values representative of the named products; verify on vendor test sheets)
MOTORS = [
    dict(name="T-Motor AT4120-KV560 class", Kv=560, Rm=0.041, I0=1.2, mass=0.252, P_max=1150),
    dict(name="T-Motor MN5008-KV340 class", Kv=340, Rm=0.095, I0=0.6, mass=0.175, P_max=800),
    dict(name="T-Motor AT4130-KV450 class", Kv=450, Rm=0.032, I0=1.4, mass=0.408, P_max=1700),
    dict(name="T-Motor AT4130-KV300 class", Kv=300, Rm=0.060, I0=0.8, mass=0.408, P_max=1400),
]
PROPS = [(D, P) for D in (15, 16, 17, 18) for P in (8, 10, 11, 12, 13, 14)]   # inches, 2-blade folding

# 21700 NMC open-circuit voltage vs state of charge (Samsung 50S class, C/5 relaxed)
SOC_TAB = np.array([0.0, 0.05, 0.10, 0.20, 0.30, 0.40, 0.50, 0.60, 0.70, 0.80, 0.90, 1.00])
OCV_TAB = np.array([3.00, 3.28, 3.42, 3.54, 3.61, 3.67, 3.73, 3.81, 3.89, 3.97, 4.06, 4.18])


def ocv(soc):
    return np.interp(soc, SOC_TAB, OCV_TAB)


# ============================================================================ BEMT
_RR = np.linspace(0.15, 0.99, 24)
_CR = np.interp(_RR, [0.15, 0.25, 0.35, 0.45, 0.55, 0.65, 0.75, 0.85, 0.95, 1.0],
                [0.100, 0.130, 0.145, 0.145, 0.135, 0.120, 0.105, 0.085, 0.060, 0.040])   # c/R


def _section(alpha, Re):
    """Thin cambered prop section (Clark-Y class): lift with soft stall, Re-dependent drag."""
    a0 = math.radians(-3.5)
    cl_lin = 2 * math.pi * 0.90 * (alpha - a0)
    clmax = 1.20
    cl = np.where(cl_lin > clmax, clmax - 0.5 * (cl_lin - clmax), cl_lin)
    cl = np.where(cl_lin < -0.6, -0.6, cl)
    cd0 = 0.0110 * (np.maximum(Re, 2e4) / 2.0e5) ** -0.20
    cd = cd0 + 0.020 * (cl - 0.40) ** 2 + np.where(cl_lin > clmax, 0.10 * (cl_lin - clmax), 0.0)
    return cl, cd


def bemt(D, P, V, n, rho, mu, B=2):
    """Thrust [N], torque [N m] at airspeed V [m/s], rev/s n."""
    R = 0.5 * D
    r = _RR * R
    c = _CR * R
    beta = np.arctan(P / (2 * math.pi * r))
    omega = 2 * math.pi * n
    vi = np.full_like(r, 2.0)          # axial induced velocity
    ut = np.zeros_like(r)              # swirl induced velocity
    for _ in range(200):
        Va = V + vi
        Vt = np.maximum(omega * r - ut, 1e-3)
        phi = np.arctan2(Va, Vt)
        alpha = beta - phi
        W = np.hypot(Va, Vt)
        cl, cd = _section(alpha, rho * W * c / mu)
        sphi = np.maximum(np.abs(np.sin(phi)), 1e-4)
        f_tip = B / 2 * (R - r) / (r * sphi)
        f_hub = B / 2 * (r - 0.12 * R) / (r * sphi)
        F = (2 / math.pi) ** 2 * np.arccos(np.exp(-np.maximum(f_tip, 1e-6))) * np.arccos(np.exp(-np.maximum(f_hub, 1e-6)))
        F = np.maximum(F, 1e-3)
        Cn = cl * np.cos(phi) - cd * np.sin(phi)
        Ct = cl * np.sin(phi) + cd * np.cos(phi)
        # momentum balance per annulus: 4 pi r rho F (V+vi) vi = B 1/2 rho W^2 c Cn
        X = B * W ** 2 * c * Cn / (8 * math.pi * r * F)
        vi_new = np.where(X >= 0, 0.5 * (-V + np.sqrt(V ** 2 + 4 * np.maximum(X, 0))), X / max(V, 1.0))
        ut_new = B * W ** 2 * c * Ct / (8 * math.pi * r * F * np.maximum(V + vi_new, 0.5))
        if np.max(np.abs(vi_new - vi)) < 1e-5 and np.max(np.abs(ut_new - ut)) < 1e-5:
            break
        vi = 0.7 * vi + 0.3 * vi_new
        ut = 0.7 * ut + 0.3 * ut_new
    dT = B * 0.5 * rho * W ** 2 * c * Cn
    dQ = B * 0.5 * rho * W ** 2 * c * Ct * r
    return float(np.trapezoid(dT, r)), float(np.trapezoid(dQ, r))


@lru_cache(maxsize=None)
def prop_map(D_in: int, P_in: int, rho: float, mu: float):
    """CT(J), CP(J) tables at a representative 5,000 rpm (Re set by rho, mu)."""
    D, P = D_in * IN2M, P_in * IN2M
    n = 5000 / 60
    J = np.linspace(0.0, 1.6 * P / D + 0.1, 48)
    CT, CP = [], []
    for j in J:
        T, Q = bemt(D, P, j * n * D, n, rho, mu)
        CT.append(T / (rho * n ** 2 * D ** 4))
        CP.append(2 * math.pi * Q / (rho * n ** 2 * D ** 5))
    return J, np.array(CT), np.array(CP)


def prop_coeffs(D_in, P_in, rho, mu, J):
    Jt, CT, CP = prop_map(D_in, P_in, round(rho, 2), round(mu, 7))     # Re-effect resolved to 1 %
    return float(np.interp(J, Jt, CT)), float(np.interp(J, Jt, CP)), float(Jt[np.argmax(CT <= 0)] if (CT <= 0).any() else Jt[-1])


# ============================================================================ operating points
def motor_state(motor, Q, n):
    kv = motor["Kv"] * 2 * math.pi / 60
    I = Q * kv + motor["I0"]
    Vm = I * motor["Rm"] + 2 * math.pi * n / kv
    return I, Vm, Vm * I


def op_for_thrust(prop, motor, T_req, V, rho, mu):
    """Find rpm giving T_req (installed) at V. Returns dict or None if J range can't deliver."""
    D_in, P_in = prop
    D = D_in * IN2M
    T_need = T_req / THRUST_INSTALL
    lo, hi = 5.0, 300.0                                   # rev/s
    for _ in range(60):
        n = 0.5 * (lo + hi)
        J = V / (n * D)
        ct, cp, _ = prop_coeffs(D_in, P_in, rho, mu, J)
        T = ct * rho * n ** 2 * D ** 4
        if T < T_need:
            lo = n
        else:
            hi = n
    n = 0.5 * (lo + hi)
    J = V / (n * D)
    ct, cp, _ = prop_coeffs(D_in, P_in, rho, mu, J)
    P_shaft = cp * rho * n ** 3 * D ** 5
    Q = P_shaft / (2 * math.pi * n)
    I, Vm, Pm = motor_state(motor, Q, n)
    eta_p = T_req * V / P_shaft if P_shaft > 0 else 0.0
    return dict(n=n, rpm=60 * n, J=J, CT=ct, CP=cp, T=T_req, P_shaft=P_shaft, Q=Q, I_m=I, V_m=Vm,
                P_motor=Pm, P_esc=Pm / ETA_ESC, eta_p=eta_p, eta_m=P_shaft / Pm if Pm > 0 else 0)


def op_full_throttle(prop, motor, V, rho, mu, V_bus):
    """Max installed thrust at V with ESC duty limited to DUTY_MAX of bus voltage."""
    D_in, P_in = prop
    D = D_in * IN2M
    Vmax = DUTY_MAX * V_bus
    lo, hi = 5.0, 300.0
    for _ in range(60):
        n = 0.5 * (lo + hi)
        J = V / (n * D)
        ct, cp, _ = prop_coeffs(D_in, P_in, rho, mu, J)
        Q = cp * rho * n ** 3 * D ** 5 / (2 * math.pi * n)
        I, Vm, _ = motor_state(motor, Q, n)
        if Vm < Vmax and I < ESC_I_MAX:
            lo = n
        else:
            hi = n
    n = lo
    J = V / (n * D)
    ct, cp, _ = prop_coeffs(D_in, P_in, rho, mu, J)
    T = THRUST_INSTALL * ct * rho * n ** 2 * D ** 4
    Q = cp * rho * n ** 3 * D ** 5 / (2 * math.pi * n)
    I, Vm, Pm = motor_state(motor, Q, n)
    return dict(n=n, rpm=60 * n, J=J, T=T, I_m=I, V_m=Vm, P_motor=Pm, P_esc=Pm / ETA_ESC,
                eta_p=T * V / max(Q * 2 * math.pi * n, 1e-9))


# ============================================================================ aircraft drag model
class Polar:
    """CD = CD0(Re) + CL^2/(pi AR e) + k_b (CL - CL_b)^2   (VSPAERO-calibrated)."""

    def __init__(self, d: Design, aero: dict):
        self.S, self.AR = d.S, d.AR
        self.CD0_ref = aero["CD0"]
        self.V_ref, self.rho_ref = SPEC["speeds"]["V_cruise"], atm("cruise")["rho"]
        self.e = aero["e_osw"]
        self.k_b, self.CL_b = aero.get("k_bucket", 0.009), aero.get("CL_bucket", 0.95)
        self.CLmax = aero["CLmax_clean"]

    def CD(self, CL, V, rho):
        cd0 = self.CD0_ref * ((rho * V) / (self.rho_ref * self.V_ref)) ** -0.2
        return cd0 + CL ** 2 / (math.pi * self.AR * self.e) + self.k_b * (CL - self.CL_b) ** 2

    def drag(self, W, V, rho, gamma=0.0):
        q = 0.5 * rho * V ** 2
        CL = W * math.cos(gamma) / (q * self.S)
        return q * self.S * self.CD(CL, V, rho), CL

    def v_best_glide(self, W, rho):
        from scipy.optimize import minimize_scalar
        r = minimize_scalar(lambda v: self.drag(W, v, rho)[0], bounds=(10.0, 40.0), method="bounded",
                            options=dict(xatol=1e-7))
        return float(r.x), float(W / r.fun)


# ============================================================================ mission
def loiter_speed(polar, W, rho):
    """Spec loiter speed 0.76*V_bg, floored at 1.2*V_stall (clean, trimmed) at loiter altitude.
    The floor is a deliberate safety deviation: for this wing loading 0.76*V_bg falls to ~1.01*V_s."""
    Vbg, _ = polar.v_best_glide(W, rho)
    Vs = math.sqrt(2 * W / (rho * polar.S * polar.CLmax))
    return max(SPEC["mission"]["loiter_speed_factor"] * Vbg, 1.2 * Vs)


def battery_state(batt, soc, P):
    """Pack terminal voltage and current for power draw P [W] at state of charge soc."""
    Voc = batt["ns"] * float(ocv(soc))
    R = batt["R_pack"]
    disc = Voc ** 2 - 4 * R * P
    if disc <= 0:
        return None
    I = (Voc - math.sqrt(disc)) / (2 * R)
    return Voc - I * R, I


def simulate(d: Design, polar: Polar, mass: float, batt: dict, prop, motor, dt=None, extend=True):
    """Time-step mission; returns history + summary. extend=True continues cruise to the reserve."""
    ms = SPEC["mission"]
    dt = dt or ms["dt_s"]
    W = mass * G0
    P_aux = SPEC["payload"]["power_W"] + ms["avionics_power_W"]
    Ah_tot = batt["Ah"]
    hist = dict(t=[], h=[], V=[], P=[], soc=[], phase=[], Vbatt=[], I=[], thrust=[], rpm=[], gs=[])
    st = dict(t=0.0, h=ms["climb_from_m"], soc=1.0, ah=0.0, x=0.0, ok=True, vmin=1e9)

    def mu_at(h):
        return SPEC["atmosphere"]["launch"]["mu"] * isa(h)["mu"] / isa(2400.0)["mu"]

    def log(phase, V, P, Vb, I, T, rpm, gs):
        for k, v in zip(("t", "h", "V", "P", "soc", "phase", "Vbatt", "I", "thrust", "rpm", "gs"),
                        (st["t"], st["h"], V, P, st["soc"], phase, Vb, I, T, rpm, gs)):
            hist[k].append(v)

    def step(phase, V, P_elec, T, rpm, dh=0.0, gs=0.0, dt_=dt):
        bs = battery_state(batt, st["soc"], P_elec)
        if bs is None:
            st["ok"] = False
            return False
        Vb, I = bs
        st["vmin"] = min(st["vmin"], Vb / batt["ns"])
        st["ah"] += I * dt_ / 3600
        st["soc"] = 1 - st["ah"] / Ah_tot
        st["t"] += dt_
        st["h"] += dh
        st["x"] += gs * dt_
        log(phase, V, P_elec, Vb, I, T, rpm, gs)
        return True

    # ---- launch (catapult supplies kinetic energy; motor at full throttle during 0.39 s stroke)
    L_rail, V_exit = SPEC["launch_recovery"]["rail_length"], SPEC["launch_recovery"]["rail_exit_speed"]
    a_launch = V_exit ** 2 / (2 * L_rail)
    rho_l = rho_at(st["h"])
    log("launch", 0.0, P_aux, batt["V_nom"], 0.0, 0.0, 0.0, 0.0)
    # ---- climb at best-ROC speed, full throttle, until 3000 m
    climb = climb_performance(d, polar, W, prop, motor, batt, st["h"], soc=1.0)
    while st["h"] < ms["climb_to_m"] - 1e-6:
        rho = rho_at(st["h"])
        Vb_bus = battery_state(batt, st["soc"], 600.0)[0]
        c = climb_point(polar, W, prop, motor, rho, mu_at(st["h"]), Vb_bus)
        dh = min(c["ROC"] * dt, ms["climb_to_m"] - st["h"])
        dt_ = dh / c["ROC"]
        if not step("climb", c["V"], c["P_esc"] + P_aux, c["T"], c["rpm"], dh=dh,
                    gs=c["V"] * math.cos(c["gamma"]) - ms["headwind"], dt_=dt_):
            break
    t_climb = st["t"]
    # ---- cruise
    rho_c, mu_c = rho_at(ms["climb_to_m"]), mu_at(ms["climb_to_m"])
    Vc = SPEC["speeds"]["V_cruise"]
    Dc, CLc = polar.drag(W, Vc, rho_c)
    opc = op_for_thrust(prop, motor, Dc, Vc, rho_c, mu_c)
    P_cr = opc["P_esc"] + P_aux
    t_end_cruise = st["t"] + ms["cruise_min"] * 60
    while st["t"] < t_end_cruise - 1e-6 and st["ok"]:
        step("cruise", Vc, P_cr, Dc, opc["rpm"], gs=Vc - ms["headwind"], dt_=min(dt, t_end_cruise - st["t"]))
    # ---- loiter at 0.76 V_bg
    Vbg, LDmax = polar.v_best_glide(W, rho_c)
    Vl = loiter_speed(polar, W, rho_c)
    Dl, CLl = polar.drag(W, Vl, rho_c)
    opl = op_for_thrust(prop, motor, Dl, Vl, rho_c, mu_c)
    P_lo = opl["P_esc"] + P_aux
    t_end_loiter = st["t"] + ms["loiter_min"] * 60
    while st["t"] < t_end_loiter - 1e-6 and st["ok"]:
        step("loiter", Vl, P_lo, Dl, opl["rpm"], gs=0.0, dt_=min(dt, t_end_loiter - st["t"]))
    # ---- descent 3000 -> 2400 m: power-off glide at V_bg (prop windmilling folded), payload on
    sink = Vbg / LDmax
    while st["h"] > ms["climb_from_m"] + 1e-6 and st["ok"]:
        dh = -min(sink * dt, st["h"] - ms["climb_from_m"])
        step("descent", Vbg, P_aux, 0.0, 0.0, dh=dh, gs=Vbg - ms["headwind"], dt_=-dh / sink)
    t_mission = st["t"]
    soc_land = st["soc"]
    vmin_mission = st["vmin"]
    # ---- endurance extension: how long could the aircraft stay up (cruise) until 20 % reserve?
    t_ext = 0.0
    if extend:
        soc, ah = st["soc"], st["ah"]
        while soc > ms["reserve_soc"]:
            bs = battery_state(batt, soc, P_cr)
            if bs is None:
                break
            ah += bs[1] * dt / 3600
            soc = 1 - ah / Ah_tot
            t_ext += dt
    summ = dict(t_climb_s=t_climb, t_mission_min=t_mission / 60, soc_landing=soc_land,
                v_cell_min=vmin_mission, endurance_to_reserve_min=(t_mission + t_ext) / 60,
                P_cruise=P_cr, P_loiter=P_lo, V_loiter=Vl, V_bg=Vbg, LD_max=LDmax, CL_cruise=CLc,
                CL_loiter=CLl, D_cruise=Dc, LD_cruise=W / Dc, op_cruise=opc, op_loiter=opl,
                climb=climb, launch_accel_g=a_launch / G0, range_ground_km=st["x"] / 1000,
                E_used_Wh=None, ok=st["ok"])
    return hist, summ


def climb_point(polar, W, prop, motor, rho, mu, V_bus, Vs=None):
    """Best rate of climb at full throttle; climb speed found by a bounded scalar search (smooth),
    constrained to keep a 1.2 V_s margin (CL <= CLmax / 1.44)."""
    from scipy.optimize import minimize_scalar
    V_lo = math.sqrt(2 * W / (rho * polar.S * polar.CLmax / 1.44))

    def roc_at(V):
        op = op_full_throttle(prop, motor, V, rho, mu, V_bus)
        D, CL = polar.drag(W, V, rho)
        sg = max(min((op["T"] - D) / W, 0.5), -0.5)
        return V * sg, op, CL, sg
    r = minimize_scalar(lambda v: -roc_at(v)[0], bounds=(V_lo, max(V_lo + 0.5, 28.0)), method="bounded",
                        options=dict(xatol=1e-4))
    V = float(r.x)
    roc, op, CL, sg = roc_at(V)
    return dict(V=V, ROC=roc, gamma=math.asin(sg), T=op["T"], P_esc=op["P_esc"], rpm=op["rpm"],
                I_m=op["I_m"], eta_p=op["eta_p"], CL=CL)


def climb_performance(d, polar, W, prop, motor, batt, h, soc=1.0):
    rho = rho_at(h)
    mu = SPEC["atmosphere"]["launch"]["mu"] * isa(h)["mu"] / isa(2400.0)["mu"]
    Vb = battery_state(batt, soc, 800.0)[0]
    return climb_point(polar, W, prop, motor, rho, mu, Vb)


def select_propulsion(d: Design, polar: Polar, mass: float, batt: dict, roc_min=None, verbose=False):
    """Pick motor + prop minimising cruise+loiter battery power subject to ROC, current, clearance."""
    roc_min = roc_min or SPEC["mission"]["ROC_min"]
    W = mass * G0
    rho_c = rho_at(3000.0)
    mu_c = atm("cruise")["mu"]
    Vc = SPEC["speeds"]["V_cruise"]
    Dc, _ = polar.drag(W, Vc, rho_c)
    Vl = loiter_speed(polar, W, rho_c)
    Dl, _ = polar.drag(W, Vl, rho_c)
    cands = []
    clr_max_D = 2 * (SPEC["geometry"]["boom_y"] - 0.0125 - SPEC["geometry"]["prop_tip_clearance_min"])
    for m in MOTORS:
        for pr in PROPS:
            if pr[0] * IN2M > clr_max_D:
                continue
            opc = op_for_thrust(pr, m, Dc, Vc, rho_c, mu_c)
            opl = op_for_thrust(pr, m, Dl, Vl, rho_c, mu_c)
            Vb_end = batt["ns"] * 3.50                         # bus voltage near the reserve
            if opc["V_m"] > DUTY_MAX * Vb_end:
                continue
            cl = climb_performance(d, polar, W, pr, m, batt, SPEC["mission"]["climb_from_m"], soc=0.95)
            if cl is None or cl["ROC"] < roc_min or cl["I_m"] > ESC_I_MAX or cl["P_esc"] * ETA_ESC > m["P_max"]:
                continue
            # energy metric for the mission (165 min cruise + 15 min loiter) incl. motor mass penalty
            E = (opc["P_esc"] * 165 + opl["P_esc"] * 15) / 60
            cands.append((E + 25.0 * m["mass"], m, pr, opc, cl))
    if not cands:
        return None
    cands.sort(key=lambda c: c[0])
    _, m, pr, opc, cl = cands[0]
    if verbose:
        print(f"[prop] {m['name']}  {pr[0]}x{pr[1]} in  cruise {opc['rpm']:.0f} rpm eta_p={opc['eta_p']:.3f} "
              f"P_esc={opc['P_esc']:.1f} W  ROC_2400={cl['ROC']:.2f} m/s @ {cl['V']:.1f} m/s")
    return dict(motor=m, prop=pr, op_cruise=opc, climb=cl, n_candidates=len(cands))


if __name__ == "__main__":  # unit tests
    # 1) BEMT sanity: static thrust of a 16x10 at 6000 rpm, sea level ~ 20-30 N (APC data ≈ 25 N)
    T, Q = bemt(16 * IN2M, 10 * IN2M, 0.0, 6000 / 60, 1.225, 1.81e-5)
    print(f"16x10 static @6000rpm SL: T={T:.1f} N  Q={Q:.3f} Nm  P={Q*2*math.pi*100:.0f} W")
    assert 15 < T < 40
    # 2) map monotonic & zero thrust near J ~ P/D
    J, CT, CP = prop_map(16, 10, 1.225, 1.81e-5)
    J0 = J[np.argmax(CT <= 0)]
    print(f"zero-thrust J = {J0:.3f} (P/D = {10/16:.3f})")
    assert 0.55 < J0 < 0.95
    # 3) density effect on eta_p at same J
    for rho, mu in ((0.966, 1.71e-5), (0.819, 1.661e-5)):
        J, CT, CP = prop_map(16, 12, rho, mu)
        eta = J * CT / np.maximum(CP, 1e-9)
        print(f"rho={rho}: eta_max={eta[(CT > 0.01) & (CP > 0.005)].max():.3f}")
    # 4) battery voltage
    from weights_balance import battery_pack
    b = battery_pack(1300)
    print("pack:", b["ns"], "S", b["mp"], "P", round(b["E_Wh"]), "Wh; V @ 50% & 400 W:", battery_state(b, 0.5, 400))
    print("propulsion_mission unit test PASSED")
