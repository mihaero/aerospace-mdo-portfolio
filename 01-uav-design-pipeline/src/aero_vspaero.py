"""B. Aerodynamics & stability: CompGeom wetted areas, component build-up CD0, VSPAERO VLM (CLI)
alpha / beta sweeps, -stab derivatives, elevator effectiveness, spanwise stall analysis.

Modelling notes (documented in the dossier):
* VLM set = main wing + H-tail + twin fins (thin lifting surfaces).  The pod and the 25 mm booms are
  slender bodies; represented as VLM thin plates they intersect the wing root and corrupt the solution
  (verified: CDi = -1.56 with the pod; fin side-force -30 % with boom plates).  Their stability
  increments are added with Raymer/Gilruth slender-body relations (fuselage_increments()).
* VSPAERO's induced-drag outputs at this lattice density give e > 1 for a planar wing, so the span
  efficiency is computed from the VSPAERO spanwise circulation via a lifting-line Fourier fit.
* Moments in .polar are wind-axis; lateral derivatives are taken from the body-axis .stab file and
  cross-checked against the +/-6 deg beta-sweep (full wake re-solve); the gate uses the lower Cn_beta.
"""
from __future__ import annotations

import math
import re
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import openvsp as vsp

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import (PATHS, POD_LENGTH, POD_STATIONS, SPEC, WORK, Design, atm, fx_clmax)
import vsp_builder as vb

VSPAERO = PATHS["vspaero"]
NCPU = int(PATHS.get("vspaero_threads", 4))
VLM_SET = vsp.SET_FIRST_USER + 1
ALPHAS = [-4.0, -2.0, 0.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0, 14.0]
BETAS = [-6.0, 0.0, 6.0]
VLM_COMPS = ("wing", "htail", "fin_r", "fin_l")


# ============================================================================ geometry prep
def prepare_case(d: Design, case_dir: Path, name: str = "uav") -> dict:
    """Build geometry in case_dir, run CompGeom and write the VSPAERO .vspgeom (VLM set)."""
    case_dir.mkdir(parents=True, exist_ok=True)
    L = vb.build(d, vsp3_path=case_dir / f"{name}.vsp3", verbose=False, wing_cs=False)
    vsp.SetSetName(VLM_SET, "VLM")
    for k, gid in L["ids"].items():
        vsp.SetSetFlag(gid, VLM_SET, k in VLM_COMPS)
    vsp.Update()
    vsp.WriteVSPFile(str(case_dir / f"{name}.vsp3"), vsp.SET_ALL)
    cg = compgeom(L)
    A = "VSPAEROComputeGeometry"
    vsp.SetAnalysisInputDefaults(A)
    vsp.SetIntAnalysisInput(A, "GeomSet", [vsp.SET_NONE])
    vsp.SetIntAnalysisInput(A, "ThinGeomSet", [VLM_SET])
    vsp.ExecAnalysis(A)
    # template setup (gives the exact control-group block); we rewrite it per run
    A = "VSPAEROSweep"
    vsp.SetAnalysisInputDefaults(A)
    vsp.SetIntAnalysisInput(A, "GeomSet", [vsp.SET_NONE])
    vsp.SetIntAnalysisInput(A, "ThinGeomSet", [VLM_SET])
    vsp.SetIntAnalysisInput(A, "StopBeforeRun", [1])
    vsp.ExecAnalysis(A)
    tmpl = (case_dir / f"{name}.vspaero").read_text()
    L["control_groups"] = _parse_control_groups(tmpl)
    L["compgeom"] = cg
    L["case_dir"] = case_dir
    L["name"] = name
    return L


def compgeom(L: dict) -> dict:
    """Exact wetted areas / volumes per component from OpenVSP CompGeom (intersected, trimmed)."""
    vsp.ComputeCompGeom(vb.AERO_SET, False, 0)
    rid = vsp.FindLatestResultsID("Comp_Geom")
    names = vsp.GetStringResults(rid, "Comp_Name")
    wet = vsp.GetDoubleResults(rid, "Wet_Area")
    vol = vsp.GetDoubleResults(rid, "Wet_Vol")
    theo = vsp.GetDoubleResults(rid, "Theo_Area")
    out = {}
    for n, w, v, t in zip(names, wet, vol, theo):
        key = n.split("_Surf")[0]
        o = out.setdefault(key, dict(wet=0.0, vol=0.0, theo=0.0))
        o["wet"] += w
        o["vol"] += v
        o["theo"] += t
    return out


def _parse_control_groups(txt: str) -> list:
    a = txt.index("NumberOfControlGroups")
    b = txt.index("NumberofSurveyPoints")
    lines = [l for l in txt[a:b].splitlines()[1:] if l.strip() != ""]
    groups = []
    for i in range(0, len(lines) - 3, 4):
        groups.append(dict(name=lines[i].strip(), surfs=lines[i + 1].strip(), gains=lines[i + 2].strip()))
    return groups


# ============================================================================ setup + run
STAB_WAKE_ITERS = 15          # converged -stab derivatives (see analyse step 5)
STAB_GMRES_FACTOR = 0.001


def write_setup(L: dict, d: Design, run: str, *, alphas, betas, xcg, zcg=0.0, V=None, rho=None,
                mach=None, re_c=None, deflections: dict | None = None, wake_iters: int = 5,
                gmres_factor: float = 1.0):
    """Write <run>.vspaero (copying the .vspgeom) with explicit lists and control deflections."""
    cd, nm = L["case_dir"], L["name"]
    A = atm("cruise")
    V = V or SPEC["speeds"]["V_cruise"]
    rho = rho or A["rho"]
    mach = mach if mach is not None else V / A["a"]
    re_c = re_c or rho * V * d.mac / A["mu"]
    deflections = deflections or {}
    if run != nm:
        for src in list(cd.glob(f"{nm}.vspgeom")) + list(cd.glob(f"{nm}.vkey")) + list(cd.glob(f"{nm}.csf")) + list(cd.glob(f"{nm}.*tag*")):
            shutil.copyfile(src, cd / (run + src.name[len(nm):]))
    groups = [g for g in L["control_groups"] if g["name"] in deflections]
    lines = [
        f"Sref = {d.S:.6f} ", f"Cref = {d.mac:.6f} ", f"Bref = {d.b:.6f} ",
        f"X_cg = {xcg:.6f} ", "Y_cg = 0.000000 ", f"Z_cg = {zcg:.6f} ",
        f"Mach = {mach:.5f} ", "AoA = " + ", ".join(f"{a:.4f}" for a in alphas) + " ",
        "Beta = " + ", ".join(f"{b:.4f}" for b in betas) + " ",
        f"ReCref = {re_c:.1f} ", f"Vinf = {V:.4f} ", f"Rho = {rho:.5f} ",
        "StallModel = 0 ", "Clo2D = 0 ", "CLMax2D = 1 ", "Symmetry = 0 ",
        "FreezeMultiPoleAtIteration = 10000 ", "FreezeWakeAtIteration = 10000 ",
        "FreezeWakeRootVortices = 0 ", "ImplicitWake = 0 ", "ImplicitWakeStartIteration = 0 ",
        "FarDist = -1 ", "NumWakeNodes = 32 ", f"WakeIters = {wake_iters} ", "WakeRelax = 1 ",
        f"ForwardGMRESConvergenceFactor = {gmres_factor:g} ", "AdjointGMRESConvergenceFactor = 1 ",
        "NonLinearConvergenceFactor = 1 ", "CoreSizeFactor = 1 ", "FarAway = 5 ",
        "UpdateMatrixPreconditioner = 0 ", "UseWakeNodeMatrixPreconditioner = 0 ",
        "Write2DFEMFile = 0 ", "WriteTecplotFile = 0 ",
        f"NumberOfControlGroups = {len(groups)} ",
    ]
    for g in groups:
        # symmetric (mirrored) halves need opposite gains for a symmetric deflection: OpenVSP's
        # auto-grouping writes "1, 1", which makes the halves deflect oppositely (verified: dCm ~ 0)
        n_s = len(g["surfs"].split(","))
        gains = "1, -1" if n_s == 2 else g["gains"]
        lines += [g["name"], g["surfs"], gains, f"{deflections[g['name']]:.4f}"]
    lines += ["NumberofSurveyPoints = 0 ", "QuadTreeBufferLevels = 0 ", "NumberOfQuadTrees = 0 ",
              "NumberOfInlets = 0 ", "NumberOfNozzles = 0 ", "VSP_StabilityType = 0 "]
    (cd / f"{run}.vspaero").write_text("\n".join(lines) + "\n")


def run_vspaero(L: dict, run: str, stab: bool = False, timeout: int = 1800):
    args = [VSPAERO, "-omp", str(NCPU)] + (["-stab"] if stab else []) + [run]
    r = subprocess.run(args, cwd=L["case_dir"], capture_output=True, text=True, timeout=timeout,
                       encoding="utf-8", errors="replace")
    (L["case_dir"] / f"{run}.stdout.log").write_text(r.stdout[-200000:] + "\n" + r.stderr[-20000:],
                                                      encoding="utf-8")
    if r.returncode != 0:
        raise RuntimeError(f"VSPAERO failed ({run}): see {run}.stdout.log")


# ============================================================================ parsers
def parse_polar(path: Path) -> list[dict]:
    lines = [l for l in path.read_text().splitlines() if l.strip()]
    hi = [i for i, l in enumerate(lines) if l.split()[:1] == ["Beta"]][0]
    hdr = lines[hi].split()
    return [{k: float(v) for k, v in zip(hdr, l.split())} for l in lines[hi + 1:]]


def parse_lod(path: Path) -> list[dict]:
    """Return one dict per case with AoA/Beta and strip arrays per vortex sheet."""
    txt = path.read_text().splitlines()
    cases, cur, hdr = [], None, None
    for line in txt:
        s = line.split()
        if not s:
            continue
        if s[0] == "AoA_":
            cur = dict(AoA=float(s[1]), strips={})
            cases.append(cur)
        elif s[0] == "Beta_" and cur is not None:
            cur["Beta"] = float(s[1])
        elif s[0] == "Iter" and "VortexSheet" in s:
            hdr = s
        elif hdr and cur is not None and len(s) == len(hdr) and re.match(r"^-?\d", s[0]):
            row = {k: float(v) for k, v in zip(hdr, s)}
            cur["strips"].setdefault(int(row["VortexSheet"]), []).append(row)
    for c in cases:
        for k, rows in c["strips"].items():
            c["strips"][k] = {key: np.array([r[key] for r in rows]) for key in rows[0]}
    return cases


def parse_stab(path: Path) -> dict:
    txt = path.read_text().splitlines()
    out, cols = {}, None
    for line in txt:
        s = line.split()
        if not s:
            continue
        if s[0] == "Coef":
            cols = s[1:]
            continue
        if cols and s[0] in ("CFx", "CFy", "CFz", "CMx", "CMy", "CMz", "CL", "CD", "CS", "CMl", "CMm", "CMn"):
            out[s[0]] = dict(zip(cols, [float(v) for v in s[1:]]))
        if s[0] in ("SM", "X_np"):
            out[s[0]] = float(s[1])
    return out


def stab_derivatives(st: dict) -> dict:
    """Conventional stability-axis derivatives from a parsed .stab file.

    VSPAERO's p/q/r columns are already non-dimensional (per p b/2V, q c/2V, r b/2V): the file perturbs the
    dimensional rate by 0.01 rad/s and reports dC/d(rate) x 2V/ref, e.g. dCMy = -1.014e-3 for dq = 0.01 rad/s
    -> -0.1014 per rad/s x 2V/c (140.0) = -14.195 as tabulated. Do NOT rescale by 2V/c or 2V/b again.
    CMl / CMn / CS are the conventional-sign (stability-axis) columns; CMx / CMz are VSPAERO body-sign."""
    return dict(
        CLa=st["CL"]["Alpha"], CYb=st["CS"]["Beta"],
        Cma=st["CMm"]["Alpha"], Cmq=st["CMm"]["q"], CLq=st["CL"]["q"],
        Cnb=st["CMn"]["Beta"], Clb=st["CMl"]["Beta"],
        Clp=st["CMl"]["p"], Cnr=st["CMn"]["r"],
        Clr=st["CMl"]["r"], Cnp=st["CMn"]["p"],
        CYp=st["CS"]["p"], CYr=st["CS"]["r"],
    )


# ============================================================================ physics helpers
def cf_mixed(Re: float, x_tr: float, M: float = 0.07) -> float:
    """Flat-plate skin friction with laminar run to x_tr (fraction of length), Schlichting/Raymer."""
    def turb(r):
        return 0.455 / (math.log10(r) ** 2.58 * (1 + 0.144 * M ** 2) ** 0.65)
    if x_tr <= 0:
        return turb(Re)
    Re_tr = max(x_tr * Re, 1.0)
    cf_lam_tr = 1.328 / math.sqrt(Re_tr)
    return turb(Re) - x_tr * (turb(Re_tr) - cf_lam_tr)


def cd0_buildup(d: Design, L: dict, V: float, A: dict) -> dict:
    """Component build-up parasite drag (Raymer section 12.5) at speed V and atmosphere A."""
    cg = L["compgeom"]
    M = V / A["a"]
    nu = A["mu"] / A["rho"]
    tc_w, xt_w = 0.137, 0.309
    tc_t, xt_t = 0.09, 0.30
    amax = max(w * h for _, w, h, *_ in POD_STATIONS)
    d_eq = math.sqrt(4 * amax / math.pi)
    f_pod = POD_LENGTH / d_eq
    f_boom = L["boom_len"] / vb.BOOM_D

    def ff_wing(tc, xt):
        return (1 + 0.6 / xt * tc + 100 * tc ** 4) * (1.34 * M ** 0.18)

    def ff_body(f):
        return 1 + 60 / f ** 3 + f / 400

    comps = [
        # name, S_wet, ref length, x_tr, FF, Q
        ("Main wing", cg["MainWing"]["wet"], d.mac, 0.35, ff_wing(tc_w, xt_w), 1.05),
        ("Pod (incl. gimbal dome, intakes)", cg["Pod"]["wet"], POD_LENGTH, 0.10, ff_body(f_pod), 1.15),
        ("Boom R", cg["Boom_R"]["wet"], L["boom_len"], 0.05, ff_body(f_boom), 1.08),
        ("Boom L", cg["Boom_L"]["wet"], L["boom_len"], 0.05, ff_body(f_boom), 1.08),
        ("Horizontal tail", cg["HTail"]["wet"], L["ht_c"], 0.30, ff_wing(tc_t, xt_t), 1.05),
        ("Fin R", cg["Fin_R"]["wet"], L["vt_mac"], 0.30, ff_wing(tc_t, xt_t), 1.05),
        ("Fin L", cg["Fin_L"]["wet"], L["vt_mac"], 0.30, ff_wing(tc_t, xt_t), 1.05),
    ]
    rows, tot = [], 0.0
    for name, swet, lref, xtr, ff, q in comps:
        Re = V * lref / nu
        cf = cf_mixed(Re, xtr, M)
        cd = cf * ff * q * swet / d.S
        rows.append(dict(name=name, Swet=swet, Re=Re, Cf=cf, FF=ff, Q=q, CD0=cd))
        tot += cd
    exc = 0.10 * tot
    rows.append(dict(name="Excrescence 10 % (antennas, pitot, linkages, seams)", Swet=0, Re=0, Cf=0, FF=0,
                     Q=0, CD0=exc))
    return dict(rows=rows, CD0=tot + exc, M=M)


def oswald_from_loading(y: np.ndarray, gamma: np.ndarray, semi: float, nterms: int = 7) -> float:
    """Lifting-line span efficiency from a spanwise circulation distribution (odd Fourier terms)."""
    th = np.arccos(np.clip(y / semi, -1, 1))
    n = np.arange(1, 2 * nterms, 2)
    M = np.sin(np.outer(th, n))
    A, *_ = np.linalg.lstsq(M, gamma, rcond=None)
    delta = np.sum(n[1:] * (A[1:] / A[0]) ** 2)
    return float(1 / (1 + delta))


GILRUTH_X = [0.10, 0.20, 0.30, 0.40, 0.50, 0.60, 0.70]       # wing c/4 root position / fuselage length
GILRUTH_K = [0.0010, 0.0025, 0.0045, 0.0075, 0.0115, 0.0170, 0.0235]   # per deg (Raymer sec. 16.3 K_f chart, digitized)


def fuselage_increments(d: Design, L: dict) -> dict:
    """Stability increments of the slender bodies excluded from the VLM model (per rad)."""
    cg = L["compgeom"]
    w_f = max(w for _, w, *_ in POD_STATIONS)
    h_f = max(h for _, _, h, *_ in POD_STATIONS)
    kf = float(np.interp(L["x_c4"] / POD_LENGTH, GILRUTH_X, GILRUTH_K))
    cma_pod = kf * w_f ** 2 * POD_LENGTH / (d.mac * d.S) * 57.2958          # Gilruth/Multhopp K_f, /rad
    # booms: same relation applied to the boom length ahead of the wing quarter chord
    boom_len_fwd = max(0.0, L["x_c4"] - L["x_boom0"])
    cma_booms = 2 * 0.0115 * vb.BOOM_D ** 2 * boom_len_fwd / (d.mac * d.S) * 57.2958
    vol_pod = cg["Pod"]["vol"]
    vol_booms = cg["Boom_R"]["vol"] + cg["Boom_L"]["vol"]
    cnb_pod = -1.3 * vol_pod / (d.S * d.b) * (h_f / w_f)                       # Raymer sec. 16.4 fuselage Cn_beta
    cnb_booms = -1.3 * vol_booms / (d.S * d.b)
    z_wf = L["z_wing"] - 0.0                                                   # wing above pod centreline
    clb_hw = -1.2 * math.sqrt(d.AR) * (z_wf / d.b) * (h_f + w_f) / d.b         # Raymer sec. 16.4 high-wing effect
    return dict(Cma=cma_pod + cma_booms, Cma_pod=cma_pod, Cma_booms=cma_booms, K_gilruth=kf,
                Cnb=cnb_pod + cnb_booms, Cnb_pod=cnb_pod, Cnb_booms=cnb_booms, Clb=clb_hw)


# ============================================================================ main analysis
def analyse(d: Design, case_dir: Path, xcg: float, zcg: float = 0.0, alpha_cr: float = 2.75,
            stab: bool = True, elevator: bool = True, verbose: bool = True) -> dict:
    """Full VSPAERO analysis of design d with moment reference at the CG."""
    L = prepare_case(d, case_dir)
    A = atm("cruise")
    V = SPEC["speeds"]["V_cruise"]
    res = dict(layout=L, xcg=xcg, zcg=zcg)
    # ---- 1. alpha sweep
    write_setup(L, d, "alpha", alphas=ALPHAS, betas=[0.0], xcg=xcg, zcg=zcg)
    run_vspaero(L, "alpha")
    pol = parse_polar(case_dir / "alpha.polar")
    lod = parse_lod(case_dir / "alpha.lod")
    a = np.array([p["AoA"] for p in pol])
    CL = np.array([p["CLtot"] for p in pol])
    CM = np.array([p["CMytot"] for p in pol])
    lin = (a >= -4) & (a <= 8)
    CLa_deg, CL0 = np.polyfit(a[lin], CL[lin], 1)
    Cma_deg, Cm0 = np.polyfit(a[lin], CM[lin], 1)
    res.update(alpha=a, CL_vlm=CL, CM_vlm=CM, CLa=CLa_deg * 57.2958, CL0=CL0,
               Cma_vlm=Cma_deg * 57.2958, Cm0_vlm=Cm0, polar=pol, lod=lod)
    # ---- 2. span efficiency + spanwise stall (wing = vortex sheet 1)
    res.update(spanwise_stall(d, lod, CL, A, V))
    # ---- 3. slender-body increments
    fi = fuselage_increments(d, L)
    res["fus"] = fi
    res["Cma"] = res["Cma_vlm"] + fi["Cma"]
    res["x_np"] = xcg - res["Cma"] / res["CLa"] * d.mac
    res["x_np_vlm"] = xcg - res["Cma_vlm"] / res["CLa"] * d.mac
    # ---- 4. CD0
    res["cd0"] = cd0_buildup(d, L, V, A)
    a_cr = float(np.clip(alpha_cr, -2, 8))
    res["alpha_ref"] = a_cr
    # ---- 5. lateral-directional: beta sweep (full re-solve) + -stab perturbation derivatives
    if stab:
        write_setup(L, d, "beta", alphas=[a_cr], betas=BETAS, xcg=xcg, zcg=zcg)
        run_vspaero(L, "beta")
        bp = parse_polar(case_dir / "beta.polar")
        b = np.radians([p["Beta"] for p in bp])
        res["beta_sweep"] = bp
        cyb = (bp[-1]["CStot"] - bp[0]["CStot"]) / (b[-1] - b[0])
        cnb_w = -(bp[-1]["CMztot"] - bp[0]["CMztot"]) / (b[-1] - b[0])
        # -stab perturbs alpha/beta by 0.01 deg and rates by 0.01 rad/s: at the default solver tolerance the
        # coefficient noise (~1e-4) swamps those increments (Cma -1.19 vs -0.67 converged, Cnr +37 %,
        # work/cma_check.py), so the stability run uses a tight wake/GMRES convergence.
        write_setup(L, d, "stab", alphas=[a_cr], betas=[0.0], xcg=xcg, zcg=zcg,
                    wake_iters=STAB_WAKE_ITERS, gmres_factor=STAB_GMRES_FACTOR)
        run_vspaero(L, "stab", stab=True)
        st = parse_stab(case_dir / "stab.stab")
        res["stab"] = st
        der = stab_derivatives(st)
        der["Cnb_sweep"] = cnb_w
        der["CYb_sweep"] = cyb
        res["der_vlm"] = der
        res["Cnb"] = min(der["Cnb"], cnb_w) + fi["Cnb"]
        res["Clb"] = der["Clb"] + fi["Clb"]
        res["Cma_stab"] = der["Cma"] + fi["Cma"]
    # ---- 6. elevator effectiveness (finite difference, full re-solve)
    if elevator:
        eg = [g["name"] for g in L["control_groups"] if "Elevator" in g["name"]][0]
        de = -5.0
        write_setup(L, d, "elev", alphas=[a_cr], betas=[0.0], xcg=xcg, zcg=zcg, deflections={eg: de})
        run_vspaero(L, "elev")
        pe = parse_polar(case_dir / "elev.polar")[0]
        CL_i = float(np.interp(a_cr, a, CL))
        CM_i = float(np.interp(a_cr, a, CM))
        res["Cm_de"] = (pe["CMytot"] - CM_i) / math.radians(de)
        res["CL_de"] = (pe["CLtot"] - CL_i) / math.radians(de)
        if not (-4.0 < res["Cm_de"] < -0.3):
            raise RuntimeError(f"implausible elevator effectiveness Cm_de = {res['Cm_de']:.3f}/rad")
    if verbose:
        print(f"[aero] CLa={res['CLa']:.3f}/rad CL0={CL0:.3f} Cma_vlm={res['Cma_vlm']:.3f} "
              f"Cma_tot={res['Cma']:.3f} x_np={res['x_np']:.4f} e={res['e_inv']:.3f} "
              f"CD0={res['cd0']['CD0']:.4f} CLmax_clean={res['CLmax_clean']:.3f} "
              f"stall@y/s={res['y_stall_frac']:.2f}"
              + (f" Cnb={res['Cnb']:.4f} Clb={res['Clb']:.4f}" if stab else "")
              + (f" Cm_de={res['Cm_de']:.3f}" if elevator else ""), flush=True)
    return res


def spanwise_stall(d: Design, lod: list, CL: np.ndarray, A: dict, V: float) -> dict:
    """Critical-section CLmax + root-first stall verification from VSPAERO strip loads."""
    alphas, ratios_max, e_list, per_case = [], [], [], []
    for c in lod:
        w = c["strips"][1]
        y, cl, ch = w["Yavg"], w["Cl"], w["Chord"]
        Re_stall = A["rho"] * SPEC["speeds"]["V_stall_max"] * ch / A["mu"]   # worst case: stall speed
        clmax = np.array([fx_clmax(r) for r in Re_stall])
        r = cl / clmax
        alphas.append(c["AoA"])
        ratios_max.append(r.max())
        order = np.argsort(y)
        e_list.append(oswald_from_loading(y[order], (cl * ch)[order], d.semi))
        per_case.append(dict(AoA=c["AoA"], y=y[order], cl=cl[order], chord=ch[order],
                             clmax=clmax[order], ratio=r[order]))
    alphas = np.array(alphas)
    rm = np.array(ratios_max)
    if rm.max() >= 1.0:
        k = int(np.argmax(rm >= 1.0))
        a_st = alphas[k - 1] + (1 - rm[k - 1]) * (alphas[k] - alphas[k - 1]) / (rm[k] - rm[k - 1])
    else:
        a_st = alphas[-1]
    CLmax_vlm = float(np.interp(a_st, alphas, CL))
    j = int(np.argmin(np.abs(alphas - a_st)))
    pc = per_case[j]
    y_st = float(pc["y"][np.argmax(pc["ratio"])])
    inner = np.abs(pc["y"]) < 0.5 * d.semi
    outer = np.abs(pc["y"]) >= SPEC["geometry"]["aileron_eta"][0] * d.semi
    root_first = bool(pc["ratio"][inner].max() > pc["ratio"][outer].max())
    cap = SPEC["speeds"]["CLmax_clean_cap"]
    i_lin = (alphas >= -4) & (alphas <= 8)
    return dict(alpha_stall=float(a_st), CLmax_vlm=CLmax_vlm, CLmax_clean=min(CLmax_vlm, cap),
                y_stall=abs(y_st), y_stall_frac=abs(y_st) / d.semi, root_first=root_first,
                tip_margin=float(pc["ratio"][inner].max() - pc["ratio"][outer].max()),
                e_inv=float(np.interp(2.75, alphas, e_list)), e_by_alpha=e_list, spanwise=per_case)


if __name__ == "__main__":  # unit test on the default design
    d = Design()
    d.i_wing_deg = -3.0
    d.i_tail_deg = -2.0
    r = analyse(d, WORK / "aero_unit", xcg=0.55)
    print({k: round(v, 4) for k, v in r["der_vlm"].items()})
    print("fuselage increments:", {k: round(v, 4) for k, v in r["fus"].items()})
    for row in r["cd0"]["rows"]:
        print(f"  {row['name']:48s} Swet={row['Swet']:.4f} Re={row['Re']:.3g} Cf={row['Cf']:.5f} "
              f"FF={row['FF']:.3f} Q={row['Q']:.2f} CD0={row['CD0']:.5f}")
    print("CD0 total", round(r["cd0"]["CD0"], 5))
    assert 4.0 < r["CLa"] < 6.5, "lift-curve slope out of physical range"
    assert 0.85 < r["e_inv"] <= 1.0, "span efficiency out of range"
    assert r["root_first"], "tip stalls before root"
    print("aero_vspaero unit test PASSED")
