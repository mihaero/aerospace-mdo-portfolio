"""E. V-n maneuver/gust envelope (FAR 23.333/.335/.341 method, STANAG 4703 load levels) and
main-spar sizing: VSPAERO spanwise lift at the ultimate load factor -> shear V(y), bending M(y) ->
stepped T700 carbon tube (inner tube root..0.55 m through the y=0.50 m joiner sleeve, outer tube to tip).
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import G0, SPEC, Design, atm

ST = SPEC["structures"]
SIG_ALLOW = ST["spar_sigma_ult"] * ST["spar_knockdown"]      # 780 MPa
TAU_ALLOW = 0.10 * ST["spar_sigma_ult"] * ST["spar_knockdown"]   # in-plane shear allowable (78 MPa, conservative)
STOCK_OD = [0.010, 0.012, 0.014, 0.016, 0.018, 0.020, 0.022, 0.025, 0.028, 0.030]   # roll-wrapped stock (m)
STOCK_T = [0.0008, 0.0010, 0.0015, 0.0020, 0.0025]
DT_MAX = 20.0          # max OD/t for roll-wrapped CF tubes (local crippling in bending)
L_INNER = 1.00         # centre-panel spar tube spans y = -0.50..+0.50 (one piece)
DEFL_LIMIT = 0.08      # limit-load tip deflection / semispan
PLUG = 0.15            # outer-panel tube plugs 150 mm into the centre tube (bonded sleeve bushing)


def vn_envelope(d: Design, mass: float, CLmax: float, CLa: float, CLmin: float = -0.80) -> dict:
    """Maneuver + gust envelope at cruise altitude (EAS-equivalent computed with rho_cruise)."""
    A = atm("cruise")
    rho = A["rho"]
    W = mass * G0
    WS = W / d.S
    n_max, n_min = ST["n_max"], ST["n_min"]
    Vc = SPEC["speeds"]["V_cruise"]
    Vd = SPEC["speeds"]["V_dash"] * 1.0          # dive/dash speed of the envelope
    Vs1 = math.sqrt(2 * WS / (rho * CLmax))
    Va = Vs1 * math.sqrt(n_max)
    Vs_neg = math.sqrt(2 * WS / (rho * abs(CLmin)))
    Vg_neg = Vs_neg * math.sqrt(abs(n_min))
    # gust: FAR 23.341 alleviated formula
    mu_g = 2 * WS / (rho * d.mac * CLa * G0)
    Kg = 0.88 * mu_g / (5.3 + mu_g)

    def dn(V, U):
        return Kg * rho * U * V * CLa / (2 * WS)
    Uc, Ud = ST["gust_Ude"], ST["gust_Ude_dash"]
    gust = dict(Vc=Vc, Vd=Vd, n_c_pos=1 + dn(Vc, Uc), n_c_neg=1 - dn(Vc, Uc),
                n_d_pos=1 + dn(Vd, Ud), n_d_neg=1 - dn(Vd, Ud), Kg=Kg, mu_g=mu_g)
    V = np.linspace(0, Vd, 400)
    n_pos = np.minimum(0.5 * rho * V ** 2 * CLmax / WS, n_max)
    n_neg = np.maximum(-0.5 * rho * V ** 2 * abs(CLmin) / WS, n_min)
    n_lim_pos = max(n_max, gust["n_c_pos"], gust["n_d_pos"])
    n_lim_neg = min(n_min, gust["n_c_neg"], gust["n_d_neg"])
    return dict(V=V, n_pos=n_pos, n_neg=n_neg, Vs1=Vs1, Va=Va, Vc=Vc, Vd=Vd, Vg_neg=Vg_neg, gust=gust,
                n_limit_design_pos=n_lim_pos, n_limit_design_neg=n_lim_neg,
                n_ult_pos=ST["ultimate_factor"] * n_lim_pos, n_ult_neg=ST["ultimate_factor"] * n_lim_neg,
                n_ult_spec=ST["ultimate_factor"] * n_max, WS=WS, rho=rho)


def spanwise_loads(d: Design, y_strip: np.ndarray, cl_c: np.ndarray, n_ult: float, mass: float,
                   wing_mass: float, ny: int = 281) -> dict:
    """Half-span shear and bending from a VSPAERO lift shape (cl*c per strip) scaled to n_ult*W,
    with wing structural inertia relief (wing mass distributed ∝ chord)."""
    W = mass * G0
    y = np.linspace(0, d.semi, ny)
    order = np.argsort(y_strip)
    ys, lc = np.abs(y_strip[order]), cl_c[order]
    pos = y_strip[order] > 0
    ys, lc = ys[pos], lc[pos]
    shape = np.interp(y, ys, lc, left=lc[0], right=0.0)
    shape[-1] = 0.0
    half_lift = 0.5 * n_ult * W
    q_air = shape / np.trapezoid(shape, y) * half_lift              # N/m
    c = d.chord(y)
    q_relief = c / np.trapezoid(c, y) * 0.5 * wing_mass * G0 * n_ult
    q = q_air - q_relief
    # integrate from tip inward
    V = np.array([np.trapezoid(q[i:], y[i:]) for i in range(ny)])
    M = np.array([np.trapezoid(q[i:] * (y[i:] - y[i]), y[i:]) for i in range(ny)])
    return dict(y=y, q_air=q_air, q_relief=q_relief, V=V, M=M, half_lift=half_lift)


def tube_props(OD, t):
    ID = OD - 2 * t
    I = math.pi / 64 * (OD ** 4 - ID ** 4)
    A = math.pi / 4 * (OD ** 2 - ID ** 2)
    return I, A


def spar_stress(OD, t, M, V):
    I, A = tube_props(OD, t)
    sigma = np.abs(M) * (OD / 2) / I
    tau = 2 * np.abs(V) / A                                  # thin-wall tube peak shear
    return sigma, tau


def spar_depth_limit(d: Design, y: float, t_c: float = 0.137, x_spar: float = 0.25) -> float:
    """Max tube OD that fits inside the FX 63-137 section at the spar station (85 % of local depth
    at 25 % chord, leaving skin/core + bonding clearance)."""
    depth_frac = 0.124        # FX 63-137 thickness at x/c = 0.25 (≈ 0.90 t/c)
    return 0.85 * depth_frac * float(d.chord(y))


def size_spar(d: Design, loads: dict, rho_cf: float = 1550.0) -> dict:
    """Lightest stepped tube pair meeting MoS >= target in bending AND shear, fitting the airfoil."""
    y, M, V = loads["y"], loads["M"], loads["V"]
    target = ST["MoS_min"]
    y_joint = SPEC["geometry"]["y_break"]
    inner = y <= y_joint
    outer = y >= y_joint
    ins, outs = [], []
    for OD in STOCK_OD:
        for t in STOCK_T:
            if OD / t > DT_MAX:                                  # local crippling of thin CF tubes
                continue
            I, A = tube_props(OD, t)
            s, ta = spar_stress(OD, t, M, V)
            mos = np.minimum(SIG_ALLOW / np.maximum(s, 1) - 1, TAU_ALLOW / np.maximum(ta, 1) - 1)
            if OD <= spar_depth_limit(d, 0.0) and mos[inner].min() >= target:
                ins.append((OD, t, rho_cf * A * L_INNER))
            if OD <= spar_depth_limit(d, d.semi - 0.05) and mos[outer].min() >= target:
                outs.append((OD, t, rho_cf * A * 2 * (d.semi - 0.05 - (y_joint - PLUG))))
    # lightest pair in which the outer tube plugs into the inner tube (≥1 mm radial bushing gap)
    pairs = [(i, o) for i in ins for o in outs if o[0] <= i[0] - 2 * i[1] - 0.001]
    # stiffness: tip deflection at LIMIT load (ultimate / 1.5) <= 8 % semispan
    w_lim = DEFL_LIMIT * d.semi * ST["ultimate_factor"]
    pairs = [p for p in pairs if tip_deflection(d, y, M, p[0][0], p[0][1], p[1][0], p[1][1]) <= w_lim]
    if not pairs:
        return dict(feasible=False, reason="no nesting tube pair meets MoS / depth / D/t limits")
    best_in, best_out = min(pairs, key=lambda p: p[0][2] + p[1][2])
    OD_i, t_i, _ = best_in
    OD_o, t_o, _ = best_out
    mos = np.empty_like(y)
    sig = np.empty_like(y)
    for k, yk in enumerate(y):
        OD, t = (OD_i, t_i) if yk <= y_joint else (OD_o, t_o)
        s, ta = spar_stress(OD, t, M[k], V[k])
        sig[k] = s
        mos[k] = min(SIG_ALLOW / max(s, 1) - 1, TAU_ALLOW / max(ta, 1) - 1)
    k_root = 0
    k_joint = int(np.argmin(np.abs(y - y_joint)))
    # joint check uses the OUTER tube at the joiner station (weakest section through the sleeve)
    s_j, ta_j = spar_stress(OD_o, t_o, M[k_joint], V[k_joint])
    mos_joint = min(SIG_ALLOW / s_j - 1, TAU_ALLOW / ta_j - 1)
    return dict(feasible=True, OD_in=OD_i, t_in=t_i, OD_out=OD_o, t_out=t_o,
                mos=mos, sigma=sig, MoS_root=float(mos[k_root]), MoS_joint=float(mos_joint),
                M_root=float(M[0]), V_root=float(V[0]), M_joint=float(M[k_joint]), V_joint=float(V[k_joint]),
                mass_in=rho_cf * tube_props(OD_i, t_i)[1] * L_INNER,
                mass_out=rho_cf * tube_props(OD_o, t_o)[1] * 2 * (d.semi - 0.05 - (y_joint - PLUG)),
                sleeve_ID_gap=best_in[0] - 2 * best_in[1] - OD_o,
                depth_limit_root=spar_depth_limit(d, 0.0),
                tip_deflection_ult=tip_deflection(d, y, M, OD_i, t_i, OD_o, t_o),
                tip_deflection_limit=tip_deflection(d, y, M, OD_i, t_i, OD_o, t_o) / ST["ultimate_factor"])


def tip_deflection(d, y, M, OD_i, t_i, OD_o, t_o, E=125e9):
    I = np.where(y <= SPEC["geometry"]["y_break"], tube_props(OD_i, t_i)[0], tube_props(OD_o, t_o)[0])
    kappa = M / (E * I)
    slope = np.concatenate([[0], np.cumsum(0.5 * (kappa[1:] + kappa[:-1]) * np.diff(y))])
    w = np.concatenate([[0], np.cumsum(0.5 * (slope[1:] + slope[:-1]) * np.diff(y))])
    return float(w[-1])


def landing_and_launch(mass: float, batt_mass: float, d: Design) -> dict:
    """Bulkhead / tray design loads for the 6 g skid impact and the catapult stroke."""
    nl = SPEC["launch_recovery"]["landing_impact_g"]
    V, L = SPEC["launch_recovery"]["rail_exit_speed"], SPEC["launch_recovery"]["rail_length"]
    a = V ** 2 / (2 * L)
    return dict(landing_n=nl, battery_tray_vertical_N=nl * batt_mass * G0 * ST["ultimate_factor"],
                launch_accel_g=a / G0, launch_accel_spec_g=SPEC["launch_recovery"]["launch_accel_g"],
                battery_tray_axial_N=(a / G0) * batt_mass * G0 * ST["ultimate_factor"],
                catapult_force_N=mass * a)


if __name__ == "__main__":
    d = Design()
    mass = 11.0
    env = vn_envelope(d, mass, 1.40, 5.0)
    print({k: (round(v, 3) if isinstance(v, float) else v) for k, v in env.items() if not isinstance(v, np.ndarray)})
    # elliptic load check against closed form: M_root = L_half * 4 s / (3 pi)
    y = np.linspace(-d.semi, d.semi, 81)
    cl_c = np.sqrt(np.maximum(1 - (y / d.semi) ** 2, 0))
    lo = spanwise_loads(d, y, cl_c, 5.7, mass, 0.0)
    M_cf = lo["half_lift"] * 4 * d.semi / (3 * math.pi)
    print(f"elliptic M_root numeric {lo['M'][0]:.2f}  closed-form {M_cf:.2f} N m")
    assert abs(lo["M"][0] - M_cf) / M_cf < 0.01
    sp = size_spar(d, lo)
    print({k: (round(v, 4) if isinstance(v, float) else v) for k, v in sp.items() if not isinstance(v, np.ndarray)})
    assert sp["MoS_root"] >= 0.25 and sp["MoS_joint"] >= 0.25
    print("structures_vn unit test PASSED")
