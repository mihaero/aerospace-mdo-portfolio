"""Coupled multidisciplinary optimisation loop (variable-fidelity).

Outer loop k:
  1. HIGH-FIDELITY: build OpenVSP model of design d_k, run VSPAERO (alpha sweep + elevator), rig the
     wing incidence so alpha_cruise = 2.75 deg (gate mid-band) and the tail incidence so delta_e ~ 0,
     then lateral (beta sweep + -stab) runs; CompGeom drag build-up; CG solver; spar sizing from the
     VSPAERO span loading; motor/prop selection.
  2. CALIBRATE the fast model (lift slope, NP offset, e, CLmax_trim, CD0 per component, Cn_beta, Cl_beta).
  3. LOW-FIDELITY scipy SLSQP over x = [S, AR, x_wing, E_batt] maximising endurance subject to all gates.
  4. Repeat until the design vector converges; the final design is verified with the full VSPAERO set
     and the 10-s mission simulation (gates are always judged on high-fidelity results).
"""
from __future__ import annotations

import json
import math
import sys
import time
from pathlib import Path

import numpy as np
from scipy.optimize import minimize

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import (G0, OUT, POD_LENGTH, POD_STATIONS, SPEC, THRUST_LINE_Z, WORK, Design, atm, fx_cdmin,
                    rho_at, save_design)
import aero_vspaero as av
import propulsion_mission as pm
import structures_vn as sv
import vsp_builder as vb
import weights_balance as wb

GATES = SPEC["gates"]
ALPHA_TARGET = 0.5 * sum(GATES["alpha_cruise_deg"])
TAU_ELEV = 0.55            # elevator effectiveness (30 % chord plain flap), dCm/d(delta_e) / dCm/d(i_t)
LOG = []


def log(msg):
    stamp = time.strftime("%H:%M:%S")
    line = f"[{stamp}] {msg}"
    print(line, flush=True)
    LOG.append(line)


# ============================================================================ helpers
def q_cruise():
    A = atm("cruise")
    return 0.5 * A["rho"] * SPEC["speeds"]["V_cruise"] ** 2


def wet_scaled(d: Design, L: dict, ref: dict) -> dict:
    """Wetted areas for a new design scaled from the last CompGeom (pod fixed)."""
    r = ref["wet"]
    sc = ref["design"]
    return {
        "MainWing": r["MainWing"] * d.S / sc["S"],
        "Pod": r["Pod"],
        "Boom_R": r["Boom_R"] * L["boom_len"] / sc["boom_len"],
        "Boom_L": r["Boom_L"] * L["boom_len"] / sc["boom_len"],
        "HTail": r["HTail"] * d.S_ht / sc["S_ht"],
        "Fin_R": r["Fin_R"] * L["S_vt_total"] / sc["S_vt"],
        "Fin_L": r["Fin_L"] * L["S_vt_total"] / sc["S_vt"],
    }


def cd0_parts(d: Design, L: dict, cal: dict) -> dict:
    """CD0 split into wing / non-wing at the cruise point for a new design (scaled build-up)."""
    if cal.get("cd0_rows") is None:
        return dict(wing=0.011, other=0.012)
    rows = {r["name"]: r for r in cal["cd0_rows"]}
    sc = cal["design"]
    wet = wet_scaled(d, L, cal)
    re_w = (d.mac / sc["mac"]) ** -0.2
    w = rows["Main wing"]["CD0"] * (wet["MainWing"] / cal["wet"]["MainWing"]) * sc["S"] / d.S * re_w
    other = 0.0
    for nm, key in (("Pod (incl. gimbal dome, intakes)", "Pod"), ("Boom R", "Boom_R"), ("Boom L", "Boom_L"),
                    ("Horizontal tail", "HTail"), ("Fin R", "Fin_R"), ("Fin L", "Fin_L")):
        other += rows[nm]["CD0"] * (wet[key] / cal["wet"][key]) * sc["S"] / d.S
    # wing profile drag floor from FX 63-137 wind-tunnel cd_min (laminar-bubble losses), exposed area
    A = atm("cruise")
    Re = A["rho"] * SPEC["speeds"]["V_cruise"] * d.mac / A["mu"]
    S_exp = wet["MainWing"] / 2.04
    w_airfoil = fx_cdmin(Re) * S_exp / d.S
    return dict(wing=1.10 * max(w, w_airfoil), wing_buildup=1.10 * w, wing_airfoil=1.10 * w_airfoil,
                other=1.10 * other)


def make_polar(d: Design, L: dict, cal: dict) -> pm.Polar:
    parts = cd0_parts(d, L, cal)
    k_fus = 1 - 2 * (0.204 / d.b) ** 2
    return pm.Polar(d, dict(CD0=parts["wing"] + parts["other"], e_osw=cal["e_inv"] * k_fus,
                            CLmax_clean=cal["CLmax_trim"], k_bucket=0.009, CL_bucket=0.95))


def h_np(d: Design, L: dict, cal: dict) -> float:
    """NP position aft of the wing quarter-chord, in MAC (VLM-calibrated + pod Gilruth term)."""
    fi = av.fuselage_increments(d, dict(L, compgeom=cal["compgeom_like"]))
    return cal["h_np_vlm"] - fi["Cma"] / cal["CLa"]


def stall_speed(mass, S, CLmax):
    return math.sqrt(2 * mass * G0 / (SPEC["atmosphere"]["launch"]["rho"] * S * CLmax))


# ============================================================================ smooth mission (optimizer)
def mission_smooth(d: Design, polar: pm.Polar, mass: float, batt: dict, prop, motor) -> dict:
    """Closed-form charge budget of the mission (no time-step quantisation) -> smooth objective."""
    ms = SPEC["mission"]
    W = mass * G0
    P_aux = SPEC["payload"]["power_W"] + ms["avionics_power_W"]
    rho_c = rho_at(3000.0)
    mu_c = atm("cruise")["mu"]
    Vc = SPEC["speeds"]["V_cruise"]
    Dc, CLc = polar.drag(W, Vc, rho_c)
    opc = pm.op_for_thrust(prop, motor, Dc, Vc, rho_c, mu_c)
    Vbg, LD = polar.v_best_glide(W, rho_c)
    Vl = pm.loiter_speed(polar, W, rho_c)
    Dl, CLl = polar.drag(W, Vl, rho_c)
    opl = pm.op_for_thrust(prop, motor, Dl, Vl, rho_c, mu_c)
    cl = pm.climb_performance(d, polar, W, prop, motor, batt, ms["climb_from_m"], soc=0.97)
    if cl is None or cl["ROC"] <= 0.1:
        return dict(ok=False, ROC=0.0, endurance=0.0, soc_land=0.0, P_cruise=opc["P_esc"] + P_aux)
    t_climb = (ms["climb_to_m"] - ms["climb_from_m"]) / cl["ROC"]
    t_desc = (ms["climb_to_m"] - ms["climb_from_m"]) / (Vbg / LD)
    Vmid = batt["ns"] * 3.70
    def ah(P, t):
        I = P / (Vmid - batt["R_pack"] * P / Vmid)
        return I * t / 3600
    ah_used = (ah(cl["P_esc"] + P_aux, t_climb) + ah(opc["P_esc"] + P_aux, ms["cruise_min"] * 60)
               + ah(opl["P_esc"] + P_aux, ms["loiter_min"] * 60) + ah(P_aux, t_desc))
    soc_land = 1 - ah_used / batt["Ah"]
    ah_extra = max(soc_land - ms["reserve_soc"], -1.0) * batt["Ah"]
    t_extra = ah_extra / ah(opc["P_esc"] + P_aux, 1.0)          # seconds of extra cruise
    t_mission = t_climb + (ms["cruise_min"] + ms["loiter_min"]) * 60 + t_desc
    return dict(ok=True, ROC=cl["ROC"], endurance=(t_mission + t_extra) / 60, soc_land=soc_land,
                P_cruise=opc["P_esc"] + P_aux, CL_cruise=CLc, LD=W / Dc, V_loiter=Vl, CL_loiter=CLl)


# ============================================================================ low-fidelity evaluation
def _battery_positions(d: Design, cal: dict, batt: dict):
    L = vb.layout(d)
    wet = wet_scaled(d, L, cal)
    x_np = L["x_c4"] + h_np(d, L, cal) * d.mac
    x_cg_t = x_np - GATES["SM_target"] * d.mac
    out = []
    for pl in (True, False):
        items = wb.build_ledger(d, L, wet, cal["motor"], None, payload=pl)
        out.append(wb.solve_battery_position(items, batt, x_cg_t))
    return out


def place_wing(d: Design, cal: dict, batt: dict) -> float:
    """CG solver, wing part: choose x_wing so the battery positions required for SM = 12 % in the
    full-payload and minimum-weight configurations straddle the rail centre (both are linear in x_wing)."""
    lo, hi = wb.rail_limits(batt)
    mid = 0.5 * (lo + hi)
    def resid(xw):
        dd = d.copy()
        dd.x_wing = xw
        a, b = _battery_positions(dd, cal, batt)
        return 0.5 * (a + b) - mid
    x0, x1 = 0.35, 0.45
    f0, f1 = resid(x0), resid(x1)
    for _ in range(6):                                   # secant iteration (near-linear residual)
        x2 = x1 - f1 * (x1 - x0) / (f1 - f0)
        x0, f0, x1, f1 = x1, f1, x2, resid(x2)
        if abs(f1) < 1e-6:
            break
    return float(x1)


def lofi_eval(x, cal: dict, base: Design, detail=False, fix_wing=False):
    d = base.copy()
    d.S, d.AR = float(x[0]), float(x[1])
    d.E_batt_Wh = float(x[3])
    d.x_wing = float(x[2]) if fix_wing else place_wing(d, cal, wb.battery_pack(d.E_batt_Wh, discrete=False))
    L = vb.layout(d)
    wet = wet_scaled(d, L, cal)
    batt = wb.battery_pack(d.E_batt_Wh, discrete=False)
    x_np = L["x_c4"] + h_np(d, L, cal) * d.mac
    x_cg_t = x_np - GATES["SM_target"] * d.mac
    lo, hi = wb.rail_limits(batt)
    margins, masses = [], {}
    for cfg, pl in (("full_payload", True), ("min_weight", False)):
        base_items = wb.build_ledger(d, L, wet, cal["motor"], None, payload=pl)
        xb = wb.solve_battery_position(base_items, batt, x_cg_t)
        margins.append(min(xb - lo, hi - xb))
        masses[cfg] = (sum(i["mass"] for i in base_items) + batt["mass"], xb)
    mass = masses["full_payload"][0]
    polar = make_polar(d, L, cal)
    Vs = stall_speed(mass, d.S, cal["CLmax_trim"])
    mis = mission_smooth(d, polar, mass, batt, cal["prop"], cal["motor"])
    g = dict(
        span=SPEC["geometry"]["span_max"] - d.b,
        stall=SPEC["speeds"]["V_stall_max"] - 0.05 - Vs,                 # 0.05 m/s design margin
        roc=mis["ROC"] - SPEC["mission"]["ROC_min"] - 0.05,
        soc=mis["soc_land"] - SPEC["mission"]["reserve_soc"] - 0.005,
        # place_wing() equalises the two rail margins, so their mean is smooth and equals their min
        rail=0.5 * (margins[0] + margins[1]) - 0.003 if not fix_wing else min(margins) - 0.003,
        prop_gap=L["prop_te_gap"] - 0.030,
        taper_ok=d.c_tip - 0.15,                     # minimum tip chord for aileron + Re
    )
    rail_mid = 0.5 * (lo + hi)
    obj = -mis["endurance"]
    if detail:
        return dict(d=d, L=L, mass=mass, Vs=Vs, mis=mis, g=g, obj=obj, x_np=x_np, batt=batt, polar=polar,
                    x_batt_full=masses["full_payload"][1], x_batt_min=masses["min_weight"][1], margins=margins)
    return obj, g


MARGINS = dict(stall=0.05, roc=0.05, soc=0.005, rail=0.003)
B_SPAN = SPEC["geometry"]["span_max"]          # 1.00 m centre + 2 x 0.90 m outer panels (always active)


def real_feasible(g: dict) -> bool:
    """True when the hard constraints hold (the built-in design margins may be partly consumed)."""
    return all(v + MARGINS.get(k, 0.0) >= -1e-9 for k, v in g.items())


def lofi_optimize(cal: dict, base: Design, x0) -> np.ndarray:
    """SLSQP over [S, E_batt] with AR = b^2/S at the transport-limited span b = 2.80 m;
    x_wing is solved exactly by the CG solver inside each evaluation."""
    bounds = [(0.60, 1.30), (600.0, 2200.0)]
    scale = np.array([1.0, 1000.0])
    cache = {}

    def full(z):
        S, E = z * scale
        return [S, B_SPAN ** 2 / S, 0.0, E]

    def ev(z):
        key = tuple(np.round(z, 10))
        if key not in cache:
            cache[key] = lofi_eval(full(z), cal, base)
        return cache[key]

    names = ["stall", "roc", "soc", "rail", "prop_gap", "taper_ok"]
    cons = [dict(type="ineq", fun=(lambda z, n=n: ev(z)[1][n])) for n in names]
    lb = np.array([b[0] for b in bounds]) / scale
    ub = np.array([b[1] for b in bounds]) / scale
    best = None
    starts = [np.array([x0[0], x0[3]]) / scale]
    starts += [np.array([s_, e / 1000.0]) for s_ in (0.85, 1.0, 1.15) for e in (1200, 1600)]
    for z0 in starts:
        z0 = np.clip(z0, lb, ub)
        r = minimize(lambda z: ev(z)[0], z0, method="SLSQP", constraints=cons, bounds=list(zip(lb, ub)),
                     options=dict(maxiter=200, ftol=1e-8))
        g = ev(r.x)[1]
        if not real_feasible(g):
            log(f"    start {np.round(z0 * scale, 3)} -> {r.message}; g = { {k: round(float(v), 4) for k, v in g.items()} }")
        if real_feasible(g) and (best is None or r.fun < best[0]):
            best = (r.fun, r.x)
    if best is None:
        log("  low-fi optimizer found no feasible point; keeping x0")
        return np.array(x0)
    S, AR, _, E = full(best[1])
    d = base.copy()
    d.S, d.AR, d.E_batt_Wh = S, AR, E
    xw = place_wing(d, cal, wb.battery_pack(d.E_batt_Wh, discrete=False))
    return np.array([S, AR, xw, E])


# ============================================================================ high-fidelity iteration
def hifi(d: Design, tag: str, prev_np: float | None, motor, prop, lateral=True, max_rig=4):
    """VSPAERO-based rigging + full analysis.  Returns results dict (design updated in place)."""
    V = SPEC["speeds"]["V_cruise"]
    A = atm("cruise")
    qS = q_cruise() * d.S
    x_np = prev_np
    res = None
    for j in range(max_rig):
        L0 = vb.layout(d)
        if x_np is None:
            x_np = L0["x_c4"] + 0.30 * d.mac
        cg = wb.cg_solve(d, L0, x_np, motor=motor)
        full = cg["configs"]["full_payload"]
        xcg, zcg = float(full["mp"]["cg"][0]), float(full["mp"]["cg"][2])
        case = WORK / f"{tag}_rig{j}"
        res = av.analyse(d, case, xcg=xcg, zcg=zcg, alpha_cr=ALPHA_TARGET, stab=False, elevator=True, verbose=False)
        res["xcg_run"] = xcg
        # refine CG with the new NP and the exact CompGeom wetted areas
        wet = {k: v["wet"] for k, v in res["layout"]["compgeom"].items()}
        x_np = res["x_np"]
        cg = wb.cg_solve(d, res["layout"], x_np, wet=wet, motor=motor)
        full = cg["configs"]["full_payload"]
        xcg_new, zcg = float(full["mp"]["cg"][0]), float(full["mp"]["cg"][2])
        mass = full["mass"]
        CL_req = mass * G0 / qS
        a, CLv, CMv = res["alpha"], res["CL_vlm"], res["CM_vlm"]
        a_cr = float(np.interp(CL_req, CLv, a))
        # transfer VLM Cm from the run reference to the new CG, add pod + thrust moments
        CM_cg = CMv + CLv * (xcg_new - xcg) / d.mac
        Cm_cr = float(np.interp(a_cr, a, CM_cg)) + res["fus"]["Cma"] * math.radians(a_cr)
        Dc = make_polar(d, res["layout"], calib_from(res, d, motor, prop, cg)).drag(mass * G0, V, A["rho"])[0]
        Cm_T = -Dc * (THRUST_LINE_Z - zcg) / (qS * d.mac)
        de = -(Cm_cr + Cm_T) / res["Cm_de"] * 57.2958
        log(f"  [{tag} rig {j}] i_w={d.i_wing_deg:+.2f} i_t={d.i_tail_deg:+.2f}  alpha_cr={a_cr:.2f} deg  "
            f"delta_e={de:+.2f} deg  x_np={x_np:.4f}  x_cg={xcg_new:.4f}  m={mass:.3f} kg")
        if abs(a_cr - ALPHA_TARGET) < 0.15 and abs(de) < 1.0:
            break
        CLa_w_frac = 0.88
        d.i_wing_deg = round(d.i_wing_deg + float(np.clip((a_cr - ALPHA_TARGET) / CLa_w_frac, -3, 3)), 3)
        d.i_tail_deg = round(d.i_tail_deg + float(np.clip(TAU_ELEV * de, -3, 3)), 3)
    res.update(cg=cg, xcg=xcg_new, zcg=zcg, mass=mass, alpha_cr=a_cr, delta_e=de, Cm_T=Cm_T, CL_req=CL_req,
               rig_case=case)
    if lateral:
        lat = av.analyse(d, WORK / f"{tag}_lat", xcg=xcg_new, zcg=zcg, alpha_cr=a_cr, stab=True, elevator=False,
                         verbose=False)
        for k in ("der_vlm", "Cnb", "Clb", "Cma_stab", "beta_sweep", "stab"):
            res[k] = lat[k]
        res["lat_case"] = WORK / f"{tag}_lat"
    return res


def trimmed_clmax(res: dict, d: Design) -> dict:
    """Trimmed clean CLmax (elevator trim at the critical-section stall alpha), flapped CLmax (Raymer)."""
    a, CL, CM = res["alpha"], res["CL_vlm"], res["CM_vlm"]
    a_st = res["alpha_stall"]
    CM_cg = CM + CL * (res["xcg"] - res.get("xcg_run", res["xcg"])) / d.mac
    cm_st = float(np.interp(a_st, a, CM_cg)) + res["fus"]["Cma"] * math.radians(a_st)
    de = -cm_st / res["Cm_de"]
    CL_trim = float(np.interp(a_st, a, CL)) + res["CL_de"] * de
    cap_c, cap_f = SPEC["speeds"]["CLmax_clean_cap"], SPEC["speeds"]["CLmax_flap_cap"]
    # plain flaps: dclmax = 0.9 (cf/c = 0.25, 40 deg), dCLmax = 0.9 dclmax S_flapped/S (Raymer sec. 12.4)
    g = SPEC["geometry"]
    y = np.linspace(0, d.semi, 2001)
    gap = 0.02
    fl = ((y >= g["flap_eta"][0] * d.semi) & (y <= d.y_break - gap)) | ((y >= d.y_break + gap) & (y <= g["flap_eta"][1] * d.semi))
    S_fl = 2 * np.trapezoid(np.where(fl, d.chord(y), 0.0), y)
    dCL_f = 0.9 * 0.9 * S_fl / d.S
    CLmax_clean = min(CL_trim, cap_c)
    return dict(CLmax_trim_raw=CL_trim, CLmax_clean=CLmax_clean, de_stall_deg=math.degrees(de),
                CLmax_flap=min(CLmax_clean + dCL_f, cap_f), dCL_flap=dCL_f, S_flapped=S_fl)


def calib_from(res: dict, d: Design, motor, prop, cg) -> dict:
    L = res["layout"]
    tc = trimmed_clmax(res, d) if "alpha_stall" in res else dict(CLmax_clean=1.35)
    fi = res["fus"]
    return dict(
        CLa=res["CLa"], h_np_vlm=(res["x_np_vlm"] - L["x_c4"]) / d.mac, e_inv=res["e_inv"],
        CLmax_trim=tc["CLmax_clean"], cd0_rows=res["cd0"]["rows"],
        wet={k: v["wet"] for k, v in L["compgeom"].items()}, compgeom_like=L["compgeom"],
        design=dict(S=d.S, mac=d.mac, boom_len=L["boom_len"], S_ht=d.S_ht, S_vt=L["S_vt_total"]),
        motor=motor, prop=prop,
    )


# ============================================================================ structures + propulsion at a design point
def size_structure(d: Design, res: dict, mass: float, wing_mass: float) -> dict:
    """Spar sizing from the VSPAERO span loading at the highest computed pre-stall alpha."""
    env = sv.vn_envelope(d, mass, res["CLmax_clean_used"], res["CLa"])
    lod = res["lod"]
    k = int(np.argmin(np.abs(res["alpha"] - min(res["alpha_stall"], 12.0))))
    w = lod[k]["strips"][1]
    n_design = max(env["n_ult_pos"], env["n_ult_spec"])
    loads = sv.spanwise_loads(d, w["Yavg"], w["Cl"] * w["Chord"], n_design, mass, wing_mass)
    sp = sv.size_spar(d, loads)
    # evaluate the chosen spar also at exactly the spec ultimate +5.7 g (gate 7)
    loads57 = sv.spanwise_loads(d, w["Yavg"], w["Cl"] * w["Chord"], env["n_ult_spec"], mass, wing_mass)
    mos57 = None
    if sp.get("feasible"):
        s_r, t_r = sv.spar_stress(sp["OD_in"], sp["t_in"], loads57["M"][0], loads57["V"][0])
        kj = int(np.argmin(np.abs(loads57["y"] - d.y_break)))
        s_j, t_j = sv.spar_stress(sp["OD_out"], sp["t_out"], loads57["M"][kj], loads57["V"][kj])
        mos57 = dict(root=min(sv.SIG_ALLOW / s_r - 1, sv.TAU_ALLOW / t_r - 1),
                     joint=min(sv.SIG_ALLOW / s_j - 1, sv.TAU_ALLOW / t_j - 1))
    return dict(env=env, loads=loads, loads57=loads57, spar=sp, mos57=mos57, n_design=n_design,
                alpha_shape=float(res["alpha"][k]))


# ============================================================================ main driver
def run(max_outer: int = 4, tol: float = 0.01):
    t0 = time.time()
    d = Design()
    d.i_wing_deg, d.i_tail_deg = -3.0, -2.0
    motor = pm.MOTORS[0]
    prop = (16, 12)
    x_np = None
    history = []
    for k in range(max_outer):
        log(f"=== OUTER ITERATION {k}  S={d.S:.4f} AR={d.AR:.3f} b={d.b:.3f} x_wing={d.x_wing:.4f} "
            f"E={d.E_batt_Wh:.0f} Wh")
        res = hifi(d, f"it{k}", x_np, motor, prop, lateral=False)
        x_np = res["x_np"]
        cg = res["cg"]
        mass = res["mass"]
        tc = trimmed_clmax(res, d)
        res["CLmax_clean_used"] = tc["CLmax_clean"]
        cal = calib_from(res, d, motor, prop, cg)
        # structures (spar) from the VSPAERO loading
        full = cg["configs"]["full_payload"]
        wing_mass = sum(i["mass"] for i in full["items"] if i["name"].startswith(("Wing", "Main spar", "Rear spar", "Joiner")))
        st = size_structure(d, res, mass, wing_mass)
        if st["spar"].get("feasible"):
            d.spar_OD, d.spar_t = st["spar"]["OD_in"], st["spar"]["t_in"]
            d.spar_OD_outer, d.spar_t_outer = st["spar"]["OD_out"], st["spar"]["t_out"]
        # propulsion selection with the calibrated polar
        polar = make_polar(d, res["layout"], cal)
        batt = wb.battery_pack(d.E_batt_Wh)
        sel = pm.select_propulsion(d, polar, mass, batt, verbose=True)
        if sel is not None:
            motor, prop = sel["motor"], sel["prop"]
            d.prop_D, d.prop_P = prop[0] * pm.IN2M, prop[1] * pm.IN2M
        cal["motor"], cal["prop"] = motor, prop
        log(f"  hifi: CLa={res['CLa']:.3f} e={res['e_inv']:.3f} CD0={res['cd0']['CD0']:.4f} "
            f"CLmax_trim={tc['CLmax_trim_raw']:.3f} (used {tc['CLmax_clean']:.3f}) x_np={x_np:.4f} "
            f"spar {d.spar_OD*1e3:.0f}x{d.spar_t*1e3:.1f}/{d.spar_OD_outer*1e3:.0f}x{d.spar_t_outer*1e3:.1f} "
            f"motor={motor['name']} prop={prop}")
        # low-fidelity optimisation
        x_old = np.array([d.S, d.AR, d.x_wing, d.E_batt_Wh])
        import pickle
        pickle.dump((d.copy(), cal), open(WORK / f"cal_it{k}.pkl", "wb"))
        x_new = lofi_optimize(cal, d, x_old)
        det = lofi_eval(x_new, cal, d, detail=True)
        log(f"  lofi optimum: S={x_new[0]:.4f} AR={x_new[1]:.3f} x_wing={x_new[2]:.4f} E={x_new[3]:.0f} Wh  "
            f"m={det['mass']:.3f} kg Vs={det['Vs']:.2f} ROC={det['mis']['ROC']:.2f} "
            f"SoC_land={det['mis']['soc_land']:.3f} endurance={det['mis']['endurance']:.1f} min  "
            f"feasible={real_feasible(det['g'])}")
        history.append(dict(k=k, x_old=x_old.tolist(), x_new=x_new.tolist(), mass=mass, x_np=x_np,
                            CLmax=tc["CLmax_clean"], endurance_lofi=det["mis"]["endurance"]))
        rel = np.max(np.abs((x_new - x_old) / np.array([1.0, 10.0, 1.0, 1000.0])))
        # discrete battery: round parallel count to the nearest feasible integer
        d.S, d.AR, d.x_wing = map(float, x_new[:3])
        d.E_batt_Wh = float(x_new[3])
        if rel < tol and k > 0 and real_feasible(det["g"]):
            log(f"  converged (max scaled change {rel:.4f})")
            break
    # ---------------- discretise the battery (integer Mp), re-check with low-fi, pick best feasible
    cal["motor"], cal["prop"] = motor, prop
    e_cell = wb.COMP["battery"]["cell_capacity_Ah"] * wb.COMP["battery"]["cell_nominal_V"] * wb.COMP["battery"]["n_series"]
    mp_f = d.E_batt_Wh / e_cell
    best = None
    for mp in (math.floor(mp_f), math.ceil(mp_f)):
        x = np.array([d.S, d.AR, d.x_wing, mp * e_cell])
        det = lofi_eval(x, cal, d, detail=True)
        feas = real_feasible(det["g"])
        log(f"  battery {wb.COMP['battery']['n_series']}S{mp}P: feasible={feas} endurance={det['mis']['endurance']:.1f} "
            f"g_min={min(det['g'].values()):+.4f}")
        if feas and (best is None or det["mis"]["endurance"] > best[1]):
            best = (mp, det["mis"]["endurance"])
    if best is None:
        best = (math.floor(mp_f), 0)
    d.E_batt_Wh = best[0] * e_cell
    # re-place the wing for the discrete pack (CG solver keeps the battery travel centred on its rail)
    d.x_wing = place_wing(d, cal, wb.battery_pack(d.E_batt_Wh))
    # ---------------- final high-fidelity verification
    log(f"=== FINAL VERIFICATION  S={d.S:.4f} AR={d.AR:.3f} b={d.b:.3f} x_wing={d.x_wing:.4f} E={d.E_batt_Wh:.0f} Wh")
    res = hifi(d, "final", x_np, motor, prop, lateral=True)
    tc = trimmed_clmax(res, d)
    res["CLmax_clean_used"] = tc["CLmax_clean"]
    res["trimmed_clmax"] = tc
    cal = calib_from(res, d, motor, prop, res["cg"])
    full = res["cg"]["configs"]["full_payload"]
    wing_mass = sum(i["mass"] for i in full["items"] if i["name"].startswith(("Wing", "Main spar", "Rear spar", "Joiner")))
    st = size_structure(d, res, res["mass"], wing_mass)
    if st["spar"].get("feasible") and (abs(st["spar"]["OD_in"] - d.spar_OD) > 1e-9 or abs(st["spar"]["t_in"] - d.spar_t) > 1e-9
                                       or abs(st["spar"]["OD_out"] - d.spar_OD_outer) > 1e-9):
        d.spar_OD, d.spar_t = st["spar"]["OD_in"], st["spar"]["t_in"]
        d.spar_OD_outer, d.spar_t_outer = st["spar"]["OD_out"], st["spar"]["t_out"]
        log("  spar changed in final sizing -> mass ledger refreshed")
        res["cg"] = wb.cg_solve(d, res["layout"], res["x_np"], wet={k: v["wet"] for k, v in res["layout"]["compgeom"].items()},
                                motor=motor)
    polar = make_polar(d, res["layout"], cal)
    full = res["cg"]["configs"]["full_payload"]
    batt = res["cg"]["batt"]
    hist, summ = pm.simulate(d, polar, full["mass"], batt, prop, motor)
    out = dict(design=d, res=res, struct=st, polar=polar, mission_hist=hist, mission=summ, motor=motor, prop=prop,
               history=history, cal=cal, runtime_min=(time.time() - t0) / 60, log=LOG)
    log(f"=== DONE in {(time.time()-t0)/60:.1f} min")
    return out


if __name__ == "__main__":
    out = run()
