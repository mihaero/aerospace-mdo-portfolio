"""F. Manufacturing CAD: OpenVSP OML export (STEP in mm, STL) + cadquery internal structure
(wing ribs every 150 mm with main/rear spar cut-outs and lightening holes; pod bulkheads with battery
tray, gimbal and mission-computer hardpoints, motor-mount bulkhead).  All parts are generated in the
OpenVSP vehicle frame (x aft, y starboard, z up, origin at the pod nose) in millimetres, so
internal_structure.step overlays uav_oml.step directly.
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import OUT, POD_LENGTH, POD_STATIONS, POD_WALL, ROOT, THRUST_LINE_Z, Design, airfoil_upper_lower, read_selig
import weights_balance as wb

MM = 1000.0
RIB_T = 2.0            # mm (2 mm aero-ply)
BULK_T = 3.0           # mm (3 mm ply / carbon sandwich)
REAR_SPAR_OD = 10.0    # mm
SPAR_CLEAR = 0.2       # mm diametral clearance


# ------------------------------------------------------------------------- OML
def export_oml(vsp3_path: Path, step_path: Path, stl_path: Path) -> dict:
    import openvsp as vsp
    import trimesh
    vsp.ClearVSPModel()
    vsp.ReadVSPFile(str(vsp3_path))
    vsp.Update()
    veh = vsp.FindContainer("Vehicle", 0)
    vsp.SetParmVal(vsp.FindParm(veh, "LenUnit", "STEPSettings"), vsp.LEN_MM)
    vsp.SetParmVal(vsp.FindParm(veh, "ExportPropMainSurf", "STEPSettings"), 0)
    vsp.Update()
    vsp.ExportFile(str(step_path), vsp.SET_ALL, vsp.EXPORT_STEP)
    tmp = stl_path.with_suffix(".m.stl")
    vsp.ExportFile(str(tmp), vsp.SET_ALL, vsp.EXPORT_STL)
    mesh = trimesh.load(str(tmp), force="mesh")
    mesh.apply_scale(MM)                     # STL delivered in mm to match the STEP files
    mesh.export(str(stl_path))
    tmp.unlink(missing_ok=True)
    return dict(stl_faces=int(len(mesh.faces)), stl_bounds_mm=mesh.bounds.round(1).tolist(),
                step_bytes=step_path.stat().st_size)


# ------------------------------------------------------------------------- geometry helpers
def _airfoil():
    xy = read_selig(ROOT / "data" / "airfoils_raw" / "fx_fx63137sm.dat")
    return airfoil_upper_lower(xy, 61)


def _rot_y(x, z, xc, zc, deg):
    """Rotate about a y-axis through (xc, zc); positive = nose-up (OpenVSP Y_Rel_Rotation convention)."""
    t = math.radians(deg)
    dx, dz = x - xc, z - zc
    return xc + dx * math.cos(t) + dz * math.sin(t), zc - dx * math.sin(t) + dz * math.cos(t)


def section_points(d: Design, L: dict, y: float):
    """Global (x, z) outline of the wing section at span station y (m) plus helper transform."""
    xc, yu, yl = _airfoil()
    c = float(d.chord(y))
    tw = float(d.twist(y))
    yb = d.y_break
    dz = max(0.0, abs(y) - yb) * math.tan(math.radians(d.dihedral_deg))
    x_le = d.x_wing + 0.25 * (d.c_root - c)
    z0 = L["z_wing"] + dz
    def xf(xn, zn):
        x, z = x_le + xn * c, z0 + zn * c
        x, z = _rot_y(x, z, x_le + 0.25 * c, z0, tw)                 # section twist about c/4
        return _rot_y(x, z, d.x_wing, L["z_wing"], d.i_wing_deg)    # wing incidence about root LE
    up = [xf(a, b) for a, b in zip(xc[::-1], yu[::-1])]
    lo = [xf(a, b) for a, b in zip(xc[1:-1], yl[1:-1])]
    return up + lo, xf, c, (xc, yu, yl)


# ------------------------------------------------------------------------- wing ribs
def wing_ribs(d: Design, L: dict):
    import cadquery as cq
    spacing = wb.COMP["structure"]["rib_spacing_m"]
    ys = np.arange(0.0, d.semi - 0.01, spacing).tolist() + [d.semi - 0.012]
    stations = sorted(set([round(s * y, 4) for y in ys for s in (1, -1)]))
    parts = []
    for y in stations:
        pts, xf, c, (xc, yu, yl) = section_points(d, L, y)
        plane = cq.Plane(origin=(0, y * MM + RIB_T / 2, 0), xDir=(1, 0, 0), normal=(0, -1, 0))
        rib = cq.Workplane(plane).polyline([(x * MM, z * MM) for x, z in pts]).close().extrude(RIB_T)
        # main spar (inner tube inboard of the joiner, outer tube outboard)
        inner = abs(y) <= d.y_break + 1e-6
        od = (d.spar_OD if inner else d.spar_OD_outer) * MM + SPAR_CLEAR
        cam = lambda xn: 0.5 * (np.interp(xn, xc, yu) + np.interp(xn, xc, yl))
        th = lambda xn: np.interp(xn, xc, yu) - np.interp(xn, xc, yl)
        holes = [(0.25, od)]
        holes.append((0.68, REAR_SPAR_OD + SPAR_CLEAR))
        # lightening holes between spars, sized to 50 % of local depth
        for xn in (0.40, 0.53):
            dia = 0.50 * th(xn) * c * MM
            if dia > 6.0:
                holes.append((xn, dia))
        dia_f = 0.45 * th(0.10) * c * MM
        if dia_f > 6.0:
            holes.append((0.10, dia_f))
        for xn, dia in holes:
            hx, hz = xf(xn, cam(xn))
            cut = cq.Workplane(plane).moveTo(hx * MM, hz * MM).circle(dia / 2).extrude(RIB_T)
            rib = rib.cut(cut)
        parts.append((f"rib_y{y*MM:+.0f}", rib))
    return parts


# ------------------------------------------------------------------------- pod bulkheads
def _pod_section(x: float):
    xs = [p[0] for p in POD_STATIONS]
    w = float(np.interp(x, xs, [p[1] for p in POD_STATIONS]))
    h = float(np.interp(x, xs, [p[2] for p in POD_STATIONS]))
    zc = float(np.interp(x, xs, [p[3] for p in POD_STATIONS]))
    i = int(np.searchsorted(xs, x))
    typ = POD_STATIONS[min(i, len(xs) - 1)][4]
    return w, h, zc, typ


def bulkheads(d: Design, L: dict, batt: dict, x_batt: float):
    import cadquery as cq
    x_spar = d.x_wing + 0.25 * d.c_root
    x_rear = d.x_wing + 0.68 * d.c_root
    frames = [
        ("F1_gimbal_frame", 0.112),
        ("F2_avionics_front", 0.200),
        ("F3_wing_main_spar", x_spar),
        ("F4_wing_rear_spar", x_rear),
        ("F5_motor_mount", POD_LENGTH - 0.012),
    ]
    parts = []
    for name, x in frames:
        w, h, zc, typ = _pod_section(x)
        wi, hi = (w - 2 * POD_WALL) * MM, (h - 2 * POD_WALL) * MM
        plane = cq.Plane(origin=(x * MM - BULK_T / 2, 0, zc * MM), xDir=(0, 1, 0), normal=(1, 0, 0))
        wp = cq.Workplane(plane)
        if typ == "rrect":
            frame = wp.rect(wi, hi).extrude(BULK_T).edges("|X").fillet(min(30.0, 0.3 * min(wi, hi)))
        else:
            frame = wp.ellipse(wi / 2, hi / 2).extrude(BULK_T)
        if name.startswith("F5"):
            # motor mount: 4x M4 on 30 mm PCD + 12 mm shaft/bearing clearance, thrust line offset
            zl = (THRUST_LINE_Z - zc) * MM
            frame = frame.cut(cq.Workplane(plane).moveTo(0, zl).circle(6.0).extrude(BULK_T))
            for k in range(4):
                a = math.pi / 4 + k * math.pi / 2
                frame = frame.cut(cq.Workplane(plane).moveTo(15 * math.cos(a), zl + 15 * math.sin(a)).circle(2.1).extrude(BULK_T))
        elif name.startswith("F1"):
            # gimbal hardpoints: 4x M4 inserts on a 100 mm square + 60 mm cable pass-through
            frame = frame.cut(cq.Workplane(plane).circle(30.0).extrude(BULK_T))
            for sx in (-50, 50):
                for sz in (-50, 50):
                    frame = frame.cut(cq.Workplane(plane).moveTo(sx, sz).circle(2.1).extrude(BULK_T))
        else:
            # wiring / cooling-air lightening cut-out (keeps a 25 mm frame web)
            frame = frame.cut(cq.Workplane(plane).rect(max(wi - 50, 20), max(hi - 50, 20)).extrude(BULK_T)
                              .edges("|X").fillet(8.0))
            if name.startswith("F3") or name.startswith("F4"):
                # wing-bolt hardpoints in the upper web: 2x M6
                for sy in (-45, 45):
                    frame = frame.cut(cq.Workplane(plane).moveTo(sy, hi / 2 - 12).circle(3.2).extrude(BULK_T))
        parts.append((name, frame))
    # battery tray on the floor rail with strap slots
    x0, x1 = wb.RAIL_X0 * MM, wb.RAIL_X1 * MM
    tw = (0.204 - 2 * POD_WALL) * MM - 10
    z_floor = wb.BAY_FLOOR_Z * MM
    tray = cq.Workplane("XY").box(x1 - x0, tw, 2.0, centered=(False, True, False)).translate((x0, 0, z_floor - 2.0))
    for xs in np.arange(x0 + 40, x1 - 20, 60):
        tray = tray.cut(cq.Workplane("XY").box(8, tw - 40, 2.0, centered=(False, True, False)).translate((xs, 0, z_floor - 2.0)))
    for sy in (-1, 1):   # L-section rails with detent holes every 10 mm
        rail = cq.Workplane("XY").box(x1 - x0, 3.0, 12.0, centered=(False, True, False)).translate(
            (x0, sy * (tw / 2 - 1.5), z_floor))
        for xs in np.arange(x0 + 10, x1 - 5, 10):
            rail = rail.cut(cq.Workplane("XZ").center(xs, z_floor + 6).circle(1.6).extrude(5, both=True)
                            .translate((0, sy * (tw / 2 - 1.5), 0)))
        tray = tray.union(rail)
    parts.append(("battery_tray_rail", tray))
    # mission computer + LiDAR mounting plate with 4x M3 hardpoints (Jetson carrier pattern 86x58 mm)
    xm = 0.160 * MM
    plate = cq.Workplane("XY").box(100, 110, 2.0).translate((xm, 0, -0.072 * MM))
    for sx in (-43, 43):
        for sy in (-29, 29):
            plate = plate.cut(cq.Workplane("XY").center(xm + sx, sy).circle(1.6).extrude(10, both=True).translate((0, 0, -0.072 * MM)))
    plate = plate.cut(cq.Workplane("XY").center(xm, 0).rect(60, 60).extrude(10, both=True).translate((0, 0, -0.072 * MM)))
    parts.append(("mission_computer_plate", plate))
    # battery pack envelope (reference body, not manufactured) — useful for fit-check in CAD
    pack = cq.Workplane("XY").box(batt["lx"] * MM, batt["ly"] * MM, batt["lz"] * MM).translate(
        (x_batt * MM, 0, (wb.BAY_FLOOR_Z + 0.5 * batt["lz"]) * MM))
    parts.append((f"REF_battery_{batt['ns']}S{batt['mp']}P_envelope", pack))
    return parts


def spars(d: Design, L: dict):
    """Main and rear spar tubes (reference solids for rib cut-out fit check)."""
    import cadquery as cq
    parts = []
    _, xf0, _, (xc, yu, yl) = section_points(d, L, 0.0)
    cam = 0.5 * (np.interp(0.25, xc, yu) + np.interp(0.25, xc, yl))
    hx, hz = xf0(0.25, cam)
    tube = (cq.Workplane(cq.Plane(origin=(hx * MM, -0.5 * MM, hz * MM), xDir=(1, 0, 0), normal=(0, 1, 0)))
            .circle(d.spar_OD * MM / 2).circle(d.spar_OD * MM / 2 - d.spar_t * MM).extrude(1.0 * MM))
    parts.append(("REF_main_spar_centre", tube))
    return parts


def build_internal(d: Design, L: dict, batt: dict, x_batt: float, step_path: Path) -> dict:
    import cadquery as cq
    parts = wing_ribs(d, L) + bulkheads(d, L, batt, x_batt) + spars(d, L)
    assy = cq.Assembly(name="uav_internal_structure")
    for name, wp in parts:
        assy.add(wp, name=name)
    assy.export(str(step_path))
    n_ribs = sum(1 for n, _ in parts if n.startswith("rib"))
    vol = sum(wp.val().Volume() for n, wp in parts if not n.startswith("REF"))
    return dict(n_ribs=n_ribs, n_parts=len(parts), manufactured_volume_cm3=vol / 1000.0,
                parts=[n for n, _ in parts])


if __name__ == "__main__":
    import vsp_builder as vb
    d = Design()
    L = vb.build(d, vsp3_path=OUT / "cad_unit.vsp3", verbose=False)
    print(export_oml(OUT / "cad_unit.vsp3", OUT / "cad_unit_oml.step", OUT / "cad_unit_oml.stl"))
    b = wb.battery_pack(d.E_batt_Wh)
    print(build_internal(d, L, b, 0.42, OUT / "cad_unit_internal.step"))
    for f in ("cad_unit.vsp3", "cad_unit_oml.step", "cad_unit_oml.stl", "cad_unit_internal.step"):
        (OUT / f).unlink(missing_ok=True)
    print("cad_internals unit test PASSED")
