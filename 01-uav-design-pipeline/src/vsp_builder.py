"""A. OpenVSP parametric geometry for the twin-boom pusher ISR UAV.

Builds wing (2 sections, FX 63-137 file airfoil, washout, outer dihedral, flaps + ailerons),
10-station lofted pod, twin carbon booms at y = ±0.50 m, H-tail (boom-to-boom stabilizer +
twin fins with elevator / rudders), and a 2-blade pusher propeller.  Writes outputs/uav_master.vsp3.

Coordinate frame (OpenVSP): x aft, y starboard, z up; origin at the pod nose apex.
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import openvsp as vsp

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import (AIRFOILS, OUT, POD_LENGTH, POD_STATIONS, ROOT, SPEC, THRUST_LINE_Z, Design,
                    airfoil_props, read_selig, write_af_file)

AERO_SET = vsp.SET_FIRST_USER          # geoms analysed by VSPAERO (prop excluded)
RAW_AF = ROOT / "data" / "airfoils_raw"
BOOM_D = 0.025                         # carbon tube OD (fairing-free)
FIN_TAPER = 0.65
FIN_SWEEP_LE = 25.0
Z_WING = 0.110                         # wing root chord-line height (sits in pod saddle, top at z≈0.098)
HT_TC = 0.09                           # NACA 0009 tail sections


def wing_airfoil_file() -> Path:
    af = AIRFOILS / "fx63137.dat"
    if not af.exists():
        xy = read_selig(RAW_AF / "fx_fx63137sm.dat")
        write_af_file(xy, "FX 63-137 (smoothed, UIUC)", af)
    return af


def wing_airfoil_props() -> dict:
    return airfoil_props(read_selig(RAW_AF / "fx_fx63137sm.dat"))


# ------------------------------------------------------------------------- layout helpers
def layout(d: Design) -> dict:
    """All component placements (single source of truth for VSP, mass ledger, CAD, plots)."""
    g = SPEC["geometry"]
    yb = g["boom_y"]
    # quarter-chord line is unswept (straight spar), so the LE moves aft outboard
    x_c4 = d.x_wing + 0.25 * d.c_root
    x_mac_le = x_c4 - 0.25 * d.mac
    # tail: inverted-U H-tail — stabilizer spans boom-to-boom on top of the twin fins, which lifts it
    # ~0.25 m clear of the wing wake and above the pusher slipstream (and off the ground on belly landing)
    x_ac_ht = x_c4 + d.l_tail
    ht_c = d.ht_chord
    x_ht_le = x_ac_ht - 0.25 * ht_c
    z_boom = Z_WING - 0.018 - BOOM_D / 2
    tan_sw = math.tan(math.radians(FIN_SWEEP_LE))
    # fin sized by V_V with its *actual* arm; fin tip LE aligned with stabilizer LE (fixed-point iteration)
    S_vt = d.VV * d.S * d.b / d.l_tail
    for _ in range(30):
        vt_h = math.sqrt(d.vt_AR * 0.5 * S_vt)
        vt_cm = 0.5 * S_vt / vt_h
        vt_cr = 2 * vt_cm / (1 + FIN_TAPER)
        vt_ct = vt_cr * FIN_TAPER
        vt_mac = 2 / 3 * vt_cr * (1 + FIN_TAPER + FIN_TAPER ** 2) / (1 + FIN_TAPER)
        z_mac_v = vt_h / 3 * (1 + 2 * FIN_TAPER) / (1 + FIN_TAPER)
        x_vt_le = x_ht_le - vt_h * tan_sw
        x_ac_vt = x_vt_le + z_mac_v * tan_sw + 0.25 * vt_mac
        l_v = x_ac_vt - x_c4
        S_vt = d.VV * d.S * d.b / l_v
    z_ht = z_boom + vt_h
    x_boom0 = d.x_wing - 0.10
    x_boom1 = x_vt_le + vt_cr + 0.03
    # propeller: motor flange at pod tail, 30 mm motor + hub
    x_prop = POD_LENGTH + 0.030
    R = 0.5 * d.prop_D
    clearance = yb - BOOM_D / 2 - R
    return dict(x_c4=x_c4, x_mac_le=x_mac_le, y_mac=d.y_mac, z_wing=Z_WING,
                x_wing_te_root=d.x_wing + d.c_root,
                x_ht_le=x_ht_le, x_ac_ht=x_ac_ht, ht_c=ht_c, ht_span=d.ht_span,
                vt_h=vt_h, vt_cr=vt_cr, vt_ct=vt_ct, vt_mac=vt_mac, x_vt_le=x_vt_le, x_ac_vt=x_ac_vt,
                l_v=l_v, S_vt_total=2 * vt_h * vt_cm, z_ht=z_ht,
                VV_actual=2 * vt_h * vt_cm * l_v / (d.S * d.b),
                VH_actual=d.S_ht * d.l_tail / (d.S * d.mac),
                z_boom=z_boom, x_boom0=x_boom0, x_boom1=x_boom1, boom_len=x_boom1 - x_boom0,
                boom_y=yb, x_prop=x_prop, z_prop=THRUST_LINE_Z, prop_R=R,
                prop_boom_clearance=clearance,
                prop_te_gap=x_prop - 0.02 - (d.x_wing + d.c_root),     # hub/blade root ~20 mm ahead of disk
                prop_ht_gap=x_ht_le - (x_prop + 0.02),
                prop_top_to_stab=z_ht - (THRUST_LINE_Z + R))


# ------------------------------------------------------------------------- builders
def _set(gid, name, group, val):
    pid = vsp.GetParm(gid, name, group)
    if not pid:
        raise KeyError(f"{name}/{group}")
    vsp.SetParmValUpdate(pid, float(val))


def _ss_set(ss, values: dict):
    """Set SS_Control parameters on a subsurface by name."""
    pid = {vsp.GetParmName(q): q for q in vsp.GetSubSurfParmIDs(ss)}
    for k, v in values.items():
        vsp.SetParmVal(pid[k], float(v))


def build_wing(d: Design, L: dict, control_surfaces: bool = True) -> str:
    af = str(wing_airfoil_file())
    w = vsp.AddGeom("WING")
    vsp.SetGeomName(w, "MainWing")
    vsp.InsertXSec(w, 1, vsp.XS_FILE_AIRFOIL)      # -> 2 sections: centre + outer
    vsp.Update()
    _set(w, "RelativeTwistFlag", "WingGeom", 0)
    _set(w, "RelativeDihedralFlag", "WingGeom", 0)
    for i in (1, 2):
        vsp.SetDriverGroup(w, i, vsp.SPAN_WSECT_DRIVER, vsp.ROOTC_WSECT_DRIVER, vsp.TIPC_WSECT_DRIVER)
    vsp.Update()
    yb, s = d.y_break, d.semi
    # section 1: rectangular centre panel
    for k, v in dict(Span=yb, Root_Chord=d.c_root, Tip_Chord=d.c_root, Sweep=0.0, Sweep_Location=0.25,
                     Dihedral=0.0, Twist=0.0, Twist_Location=0.25).items():
        _set(w, k, "XSec_1", v)
    # section 2: tapered outer panel with washout + dihedral
    for k, v in dict(Span=s - yb, Root_Chord=d.c_root, Tip_Chord=d.c_tip, Sweep=0.0, Sweep_Location=0.25,
                     Dihedral=d.dihedral_deg, Twist=d.washout_deg, Twist_Location=0.25).items():
        _set(w, k, "XSec_2", v)
    xs = vsp.GetXSecSurf(w, 0)
    for i in range(vsp.GetNumXSec(xs)):
        vsp.ChangeXSecShape(xs, i, vsp.XS_FILE_AIRFOIL)
        vsp.ReadFileAirfoil(vsp.GetXSec(xs, i), af)
    for i in (1, 2):
        vsp.SetParmVal(vsp.GetXSecParm(vsp.GetXSec(xs, i), "SectTess_U"), 9 if i == 1 else 14)
    _set(w, "Tess_W", "Shape", 25)
    _set(w, "X_Rel_Location", "XForm", d.x_wing)
    _set(w, "Z_Rel_Location", "XForm", L["z_wing"])
    _set(w, "Y_Rel_Rotation", "XForm", d.i_wing_deg)
    vsp.Update()
    if not control_surfaces:          # VLM model: uniform spanwise lattice (subsurface edges create sliver strips)
        return w
    # control surfaces — eta = y / semispan (half-wing span fraction)
    gcs = SPEC["geometry"]
    cf = gcs["cs_chord_frac"]
    gap = 0.02 / s                                           # boom pylon cut-out (±20 mm)
    eb = yb / s
    flap_in = (gcs["flap_eta"][0], eb - gap)
    flap_out = (eb + gap, gcs["flap_eta"][1])
    for name, (e0, e1) in (("Flap_In", flap_in), ("Flap_Out", flap_out), ("Aileron", tuple(gcs["aileron_eta"]))):
        ss = vsp.AddSubSurf(w, vsp.SS_CONTROL)
        vsp.SetSubSurfName(w, ss, name)
        _ss_set(ss, dict(EtaFlag=1, EtaStart=e0, EtaEnd=e1, Length_C_Start=cf, Length_C_End=cf,
                         Abs_Rel_Flag=1, SE_Const_Flag=1))
    vsp.Update()
    return w


def build_pod() -> str:
    f = vsp.AddGeom("FUSELAGE")
    vsp.SetGeomName(f, "Pod")
    xs = vsp.GetXSecSurf(f, 0)
    while vsp.GetNumXSec(xs) < len(POD_STATIONS):
        vsp.InsertXSec(f, vsp.GetNumXSec(xs) - 2, vsp.XS_ELLIPSE)
        xs = vsp.GetXSecSurf(f, 0)
    _set(f, "Length", "Design", POD_LENGTH)
    vsp.Update()
    # set x-locations back-to-front then front-to-back to avoid neighbour clamping
    for sweep in (reversed(list(enumerate(POD_STATIONS))), enumerate(POD_STATIONS)):
        for i, (x, *_r) in sweep:
            xsec = vsp.GetXSec(xs, i)
            vsp.SetParmVal(vsp.GetXSecParm(xsec, "XLocPercent"), x / POD_LENGTH)
        vsp.Update()
    for i, (x, w, h, zc, typ) in enumerate(POD_STATIONS):
        if typ == "point":
            vsp.ChangeXSecShape(xs, i, vsp.XS_POINT)
        elif typ == "ellipse":
            vsp.ChangeXSecShape(xs, i, vsp.XS_ELLIPSE)
        else:
            vsp.ChangeXSecShape(xs, i, vsp.XS_ROUNDED_RECTANGLE)
        xsec = vsp.GetXSec(xs, i)
        vsp.SetParmVal(vsp.GetXSecParm(xsec, "ZLocPercent"), zc / POD_LENGTH)
        if typ == "ellipse":
            vsp.SetParmVal(vsp.GetXSecParm(xsec, "Ellipse_Width"), w)
            vsp.SetParmVal(vsp.GetXSecParm(xsec, "Ellipse_Height"), h)
        elif typ == "rrect":
            vsp.SetParmVal(vsp.GetXSecParm(xsec, "RoundedRect_Width"), w)
            vsp.SetParmVal(vsp.GetXSecParm(xsec, "RoundedRect_Height"), h)
            vsp.SetParmVal(vsp.GetXSecParm(xsec, "RoundRectXSec_Radius"), 0.045)
    vsp.Update()
    return f


def build_boom(d: Design, L: dict, side: int) -> str:
    b = vsp.AddGeom("FUSELAGE")
    vsp.SetGeomName(b, f"Boom_{'R' if side > 0 else 'L'}")
    _set(b, "Length", "Design", L["boom_len"])
    xs = vsp.GetXSecSurf(b, 0)
    n = vsp.GetNumXSec(xs)
    for i in range(n):
        if i in (0, n - 1):
            vsp.ChangeXSecShape(xs, i, vsp.XS_POINT)
            continue
        vsp.ChangeXSecShape(xs, i, vsp.XS_CIRCLE)
        dia = BOOM_D * (1.6 if i == 1 else 1.0)              # faired wing-boom junction pod
        vsp.SetParmVal(vsp.GetXSecParm(vsp.GetXSec(xs, i), "Circle_Diameter"), dia)
    x_pct = [0.0, 0.06, 0.25, 0.97, 1.0]
    for i in reversed(range(n)):
        vsp.SetParmVal(vsp.GetXSecParm(vsp.GetXSec(xs, i), "XLocPercent"), x_pct[i])
    vsp.Update()
    _set(b, "X_Rel_Location", "XForm", L["x_boom0"])
    _set(b, "Y_Rel_Location", "XForm", side * L["boom_y"])
    _set(b, "Z_Rel_Location", "XForm", L["z_boom"])
    vsp.Update()
    return b


def _four_series(gid, tc):
    xs = vsp.GetXSecSurf(gid, 0)
    for i in range(vsp.GetNumXSec(xs)):
        vsp.ChangeXSecShape(xs, i, vsp.XS_FOUR_SERIES)
        xsec = vsp.GetXSec(xs, i)
        vsp.SetParmVal(vsp.GetXSecParm(xsec, "ThickChord"), tc)
        vsp.SetParmVal(vsp.GetXSecParm(xsec, "Camber"), 0.0)


def build_htail(d: Design, L: dict) -> str:
    h = vsp.AddGeom("WING")
    vsp.SetGeomName(h, "HTail")
    vsp.SetDriverGroup(h, 1, vsp.SPAN_WSECT_DRIVER, vsp.ROOTC_WSECT_DRIVER, vsp.TIPC_WSECT_DRIVER)
    vsp.Update()
    for k, v in dict(Span=0.5 * L["ht_span"], Root_Chord=L["ht_c"], Tip_Chord=L["ht_c"], Sweep=0.0,
                     Dihedral=0.0, Twist=0.0).items():
        _set(h, k, "XSec_1", v)
    _four_series(h, HT_TC)
    _set(h, "X_Rel_Location", "XForm", L["x_ht_le"])
    _set(h, "Z_Rel_Location", "XForm", L["z_ht"])
    _set(h, "Y_Rel_Rotation", "XForm", d.i_tail_deg)
    vsp.SetParmVal(vsp.GetXSecParm(vsp.GetXSec(vsp.GetXSecSurf(h, 0), 1), "SectTess_U"), 10)
    vsp.Update()
    ss = vsp.AddSubSurf(h, vsp.SS_CONTROL)
    vsp.SetSubSurfName(h, ss, "Elevator")
    _ss_set(ss, dict(EtaFlag=1, EtaStart=0.02, EtaEnd=0.96, Length_C_Start=0.30, Length_C_End=0.30,
                     Abs_Rel_Flag=1))
    vsp.Update()
    return h


def build_fin(d: Design, L: dict, side: int) -> str:
    v = vsp.AddGeom("WING")
    vsp.SetGeomName(v, f"Fin_{'R' if side > 0 else 'L'}")
    _set(v, "Sym_Planar_Flag", "Sym", 0)
    vsp.SetDriverGroup(v, 1, vsp.SPAN_WSECT_DRIVER, vsp.ROOTC_WSECT_DRIVER, vsp.TIPC_WSECT_DRIVER)
    vsp.Update()
    for k, val in dict(Span=L["vt_h"], Root_Chord=L["vt_cr"], Tip_Chord=L["vt_ct"], Sweep=FIN_SWEEP_LE,
                       Sweep_Location=0.0, Dihedral=0.0, Twist=0.0).items():
        _set(v, k, "XSec_1", val)
    _four_series(v, HT_TC)
    _set(v, "X_Rel_Location", "XForm", L["x_vt_le"])
    _set(v, "Y_Rel_Location", "XForm", side * L["boom_y"])
    _set(v, "Z_Rel_Location", "XForm", L["z_boom"])
    _set(v, "X_Rel_Rotation", "XForm", 90.0)
    vsp.SetParmVal(vsp.GetXSecParm(vsp.GetXSec(vsp.GetXSecSurf(v, 0), 1), "SectTess_U"), 8)
    vsp.Update()
    ss = vsp.AddSubSurf(v, vsp.SS_CONTROL)
    vsp.SetSubSurfName(v, ss, "Rudder")
    _ss_set(ss, dict(EtaFlag=1, EtaStart=0.08, EtaEnd=0.95, Length_C_Start=0.35, Length_C_End=0.35,
                       Abs_Rel_Flag=1))
    vsp.Update()
    return v


def build_prop(d: Design, L: dict) -> str:
    p = vsp.AddGeom("PROP")
    vsp.SetGeomName(p, "PusherProp")
    _set(p, "PropMode", "Design", vsp.PROP_BLADES)
    _set(p, "Diameter", "Design", d.prop_D)
    _set(p, "NumBlade", "Design", 2)
    # 3/4-radius blade angle from the geometric pitch
    beta34 = math.degrees(math.atan(d.prop_P / (math.pi * 0.75 * d.prop_D)))
    _set(p, "UseBeta34Flag", "Design", 1)
    _set(p, "Beta34", "Design", beta34)
    _set(p, "ReverseFlag", "Design", 1)            # pusher handedness
    _set(p, "X_Rel_Location", "XForm", L["x_prop"])
    _set(p, "Z_Rel_Location", "XForm", L["z_prop"])
    vsp.Update()
    return p


def build(d: Design, vsp3_path: Path | None = None, verbose: bool = True, wing_cs: bool = True) -> dict:
    """Build the full aircraft; return layout + VSP geom ids."""
    vsp.ClearVSPModel()
    vsp.SetSetName(AERO_SET, "AERO")
    L = layout(d)
    ids = {}
    ids["wing"] = build_wing(d, L, control_surfaces=wing_cs)
    ids["pod"] = build_pod()
    ids["boom_r"] = build_boom(d, L, +1)
    ids["boom_l"] = build_boom(d, L, -1)
    ids["htail"] = build_htail(d, L)
    ids["fin_r"] = build_fin(d, L, +1)
    ids["fin_l"] = build_fin(d, L, -1)
    ids["prop"] = build_prop(d, L)
    for k, gid in ids.items():
        vsp.SetSetFlag(gid, AERO_SET, k != "prop")
    vsp.Update()
    # control groups for VSPAERO (each subsurface + its mirror in one group)
    vsp.AutoGroupVSPAEROControlSurfaces()
    vsp.Update()
    if vsp3_path is None:
        vsp3_path = OUT / "uav_master.vsp3"
    vsp.SetVSP3FileName(str(vsp3_path))
    vsp.WriteVSPFile(str(vsp3_path), vsp.SET_ALL)
    # report what OpenVSP itself computes for the wing (cross-check of our closed-form planform)
    L["vsp_wing_area"] = vsp.GetParmVal(ids["wing"], "TotalArea", "WingGeom")
    L["vsp_wing_span"] = vsp.GetParmVal(ids["wing"], "TotalSpan", "WingGeom")
    L["vsp_wing_mac"] = vsp.GetParmVal(ids["wing"], "MAC", "WingGeom")
    L["ids"] = ids
    if verbose:
        print(f"[vsp_builder] wrote {vsp3_path.name}: S_vsp={L['vsp_wing_area']:.4f} (design {d.S:.4f}) "
              f"b={L['vsp_wing_span']:.3f} MAC={L['vsp_wing_mac']:.4f} (design {d.mac:.4f}) "
              f"prop clearance {1000*L['prop_boom_clearance']:.0f} mm")
    return L


def open_model(path: Path):
    vsp.ClearVSPModel()
    vsp.ReadVSPFile(str(path))
    vsp.Update()


if __name__ == "__main__":  # unit test
    d = Design()
    L = build(d)
    assert abs(L["vsp_wing_area"] - d.S) / d.S < 0.01, "planform area mismatch"
    assert abs(L["vsp_wing_span"] - d.b) < 1e-3
    assert abs(L["vsp_wing_mac"] - d.mac) / d.mac < 0.01, "MAC mismatch"
    print("airfoil:", wing_airfoil_props())
    print({k: (round(v, 4) if isinstance(v, float) else v) for k, v in L.items() if k != "ids"})
    print("vsp_builder unit test PASSED")
