"""
Hydraulic Service Jack (20.5 kN, 100-480 mm) -- SolidWorks model generator
==========================================================================

Builds the jack from the report "Machine Design Project II - Hydraulic Service
Jack" as SolidWorks parts, two assemblies (lowest and highest position) and an
A1 drawing with side (front) and top views, an isometric view and a BOM.

REQUIREMENTS (Windows PC with SolidWorks)
    pip install pywin32            (matplotlib is only needed for --dry-run)
    SolidWorks running (or installed; the script starts it)
    Default part/assembly/drawing templates set in
        Tools > Options > System Options > Default Templates

RUN
    python jack_solidworks.py                  # build everything in SolidWorks
    python jack_solidworks.py --dry-run        # no SolidWorks: checks + preview PNG
    python jack_solidworks.py --out C:\\cad\\jack

COORDINATES (all values in mm in this file; converted to metres for the API)
    origin  = on the floor, vertically below pin 2 (lift-arm pivot)
    +X      = forward, towards the saddle
    +Y      = up
    +Z      = sideways (the jack is symmetric about Z = 0)
    So the SolidWorks *Front* view is the side elevation and *Top* is the plan.

HOW PARTS ARE MODELLED (keeps the API calls unambiguous)
    * plates/lugs : profile sketched on the Front plane at its real (x, y)
                    position, extruded MID-PLANE, then placed in Z.
    * ram, pump, saddle stem : revolved on the Front plane about a centreline
                    drawn at the real position/angle.
    * pins, axles, wheels, bosses : revolved on the Right plane about the
                    part's own axis (= model Z), then translated to (x, y, z).
    Moving parts are drawn at the lift-arm angle of each assembly, so every
    component is placed by translation only and fixed (no mates needed).
"""

import argparse
import datetime
import math
import os
import sys

# =============================================================================
# 1. DESIGN DATA FROM THE REPORT  (mm, kN, degrees)
# =============================================================================
W = 20.5                    # rated load, kN
H_MIN, H_MAX = 100.0, 480.0
H_CUP = 35.0                # report: saddle top above pin 3
BETA, GAMMA = 24.0, 65.0    # arm angle below / above horizontal
BELL_ANGLE = 95.0           # included angle lift arm / bell crank
L_CLOSED = 300.0            # ram pin-to-pin closed length
LINK_DX, LINK_DY = 44.0, -44.0   # pin 3 -> pin 4 offset (parallelogram)

DH = H_MAX - H_MIN
L1 = DH / (math.sin(math.radians(GAMMA)) + math.sin(math.radians(BETA)))   # 289.404
L2 = L1 * math.sin(math.radians(BETA)) / math.sin(math.radians(GAMMA))      # 129.880
HM = L1 * math.sin(math.radians(BETA)) + (H_MIN - H_CUP)                    # 182.711

THETA_MIN, THETA_MAX = -BETA, GAMMA

# Pins (report, ISO 2341-B):   d,   head D, head k
PIN = {
    "pin1": dict(d=33, D=47, k=8),
    "pin2": dict(d=36, D=50, k=8),
    "pin3": dict(d=24, D=36, k=6),
    "pin4": dict(d=18, D=28, k=5),
    "pin5": dict(d=20, D=30, k=5),
    "pinB": dict(d=33, D=47, k=8),   # ram base pin: NOT in report, taken = pin 1
}
HOLE_CLEAR = 0.5            # hole diameter = pin d + 0.5

# Hydraulics (report)
BORE, ROD_D = 63.0, 34.0
BARREL_T = 5.0
RES_ID, RES_T = 96.0, 4.0
PUMP_BORE, PUMP_T = 20.0, 3.5
HANDLE_LEN = 1250.0

# Saddle (report: stem d40 x 35, cup base t16, cup width 70)
STEM_D, STEM_LEN = 40.0, 35.0
CUP_BASE_T, CUP_W = 16.0, 70.0
PAD_D, PAD_T = 90.0, 8.0     # pad not sized in report

# =============================================================================
# 2. MY ASSUMPTIONS (not specified in the report) -- change freely
# =============================================================================
# Side-by-side stacking across the width, |z| ranges in mm.  Chosen so every
# pin keeps the plate/washer arrangement used in Chapter 5 (g = 1 mm washer).
Z = dict(
    rod_eye=(0, 17),        # rod eye width 34 = rod diameter
    arm=(18, 28),           # lift-arm / bell-crank plates (one plate per side)
    cup=(29, 35),           # saddle side plates (cup walls)
    link=(37, 47),          # parallel-link bars
    boss2=(29, 56),         # pin-2 boss welded inside each frame plate
    boss5=(48, 56),         # pin-5 boss
    frame=(56, 64),         # frame side plates
    wheel=(65, 85),
)
ARM_R = dict(pin2=40.0, pin1=30.0, pin3=25.0)   # plate radius around each pin
LINK_HALF = 15.0            # link bar 30 wide
CUP_R3, CUP_R4 = 20.0, 15.0
FRAME_BOTTOM = 8.0
X_FRONT_AXLE, Y_FRONT_AXLE, R_FRONT_WHEEL = 360.0, 35.0, 35.0
X_REAR_AXLE, Y_REAR_AXLE, R_REAR_WHEEL = -445.0, 25.0, 25.0
X_PUMP = -425.0
HANDLE_ANGLE = 150.0        # handle direction (deg from +X), pointing up-back

# Ram stack along its axis, measured from pin B (report Section 13 budget):
#   base eye 25 | piston 25 | stroke | gland 35 | rod eye 37  = 300 closed
U_CAP_FRONT = 25.0          # inner face of the end cap = piston rear at closed
U_CAP_REAR = 20.0           # gives only a 5 mm cap -- see notes printed by checks
U_BARREL_END = L_CLOSED - 37.0          # 263: front face of barrel/gland
U_GLAND = U_BARREL_END - 35.0           # 228
U_RES_START = 27.0

# =============================================================================
# 3. KINEMATICS
# =============================================================================
def rad(a):
    return math.radians(a)


def add(p, q):
    return (p[0] + q[0], p[1] + q[1])


def sub(p, q):
    return (p[0] - q[0], p[1] - q[1])


def mul(p, s):
    return (p[0] * s, p[1] * s)


def norm(p):
    return math.hypot(p[0], p[1])


P2 = (0.0, HM)
PB = add(P2, (-L2 * math.cos(rad(61.0)) - L_CLOSED, -L2 * math.sin(rad(61.0))))
P5 = add(P2, (LINK_DX, LINK_DY))


def pose(theta):
    """All joint positions (mm) for lift-arm angle theta (deg above horizontal)."""
    p3 = add(P2, (L1 * math.cos(rad(theta)), L1 * math.sin(rad(theta))))
    p1 = add(P2, (L2 * math.cos(rad(theta - BELL_ANGLE)),
                  L2 * math.sin(rad(theta - BELL_ANGLE))))
    p4 = add(p3, (LINK_DX, LINK_DY))
    v = sub(p1, PB)
    L = norm(v)
    a = mul(v, 1.0 / L)                 # ram axis unit vector
    alpha = math.degrees(math.atan2(v[1], v[0]))
    r = (p1[0] - P2[0]) * math.sin(rad(alpha)) - (p1[1] - P2[1]) * math.cos(rad(alpha))
    F = W * L1 * math.cos(rad(theta)) / r
    return dict(theta=theta, p1=p1, p2=P2, p3=p3, p4=p4, p5=P5, pB=PB,
                ram_len=L, ram_dir=a, alpha=alpha, arm_r=r, F=F)


def saddle_levels(p3):
    """Heights of the saddle stack above the floor for pin 3 at p3."""
    base_bot = p3[1] + ARM_R["pin3"] + 1.0         # must clear the arm tip
    base_top = base_bot + CUP_BASE_T
    stem_top = base_top + STEM_LEN
    pad_top = stem_top + PAD_T
    return base_bot, base_top, stem_top, pad_top


# =============================================================================
# 4. 2-D GEOMETRY HELPERS
# =============================================================================
def convex_hull_outline(circles, n=720):
    """Outline of the convex hull of circles [(cx, cy, r), ...] (r may be 0).

    Returns (segments, polygon).  segments: ('L', p, q) or ('A', p, q, mid),
    counter-clockwise, closed.  polygon: dense point list for plotting.
    """
    pts = []
    for ci, (cx, cy, r) in enumerate(circles):
        if r <= 0:
            pts.append((cx, cy, ci, 0.0))
        else:
            for k in range(n):
                t = 2 * math.pi * k / n
                pts.append((cx + r * math.cos(t), cy + r * math.sin(t), ci, t))
    pts.sort(key=lambda p: (p[0], p[1]))

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 1e-12:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 1e-12:
            upper.pop()
        upper.append(p)
    hull = lower[:-1] + upper[:-1]          # CCW

    # rotate so that hull[0] starts a new run (different circle than hull[-1])
    start = 0
    for i in range(len(hull)):
        if hull[i][2] != hull[i - 1][2]:
            start = i
            break
    hull = hull[start:] + hull[:start]
    runs, cur = [], [hull[0]]
    for p in hull[1:]:
        if p[2] == cur[-1][2]:
            cur.append(p)
        else:
            runs.append(cur)
            cur = [p]
    runs.append(cur)

    segs, verts = [], []
    for run in runs:
        ci = run[0][2]
        cx, cy, r = circles[ci]
        a0, a1 = run[0][3], run[-1][3]
        span = (a1 - a0) % (2 * math.pi)
        p_start, p_end = (run[0][0], run[0][1]), (run[-1][0], run[-1][1])
        if r > 0 and len(run) >= 3 and span > rad(2.0):
            am = a0 + span / 2
            mid = (cx + r * math.cos(am), cy + r * math.sin(am))
            verts.append(("arc", p_start, p_end, mid))
        else:
            verts.append(("pt", p_start, p_end, None))
    for i, v in enumerate(verts):
        kind, ps, pe, mid = v
        if kind == "arc":
            segs.append(("A", ps, pe, mid))
        elif norm(sub(pe, ps)) > 1e-6:
            segs.append(("L", ps, pe))
        nxt = verts[(i + 1) % len(verts)][1]
        if norm(sub(nxt, pe)) > 1e-6:
            segs.append(("L", pe, nxt))
    polygon = [(p[0], p[1]) for p in hull]
    return segs, polygon


def polygon_segments(points):
    return [("L", points[i], points[(i + 1) % len(points)]) for i in range(len(points))]


def axis_profile(origin, direction, ur_points):
    """Map (u along axis, r radial) points to absolute XY for a revolve."""
    a = direction
    nvec = (-a[1], a[0])
    return [add(origin, add(mul(a, u), mul(nvec, r))) for u, r in ur_points]


# =============================================================================
# 5. PART DEFINITIONS
# =============================================================================
# A part = dict(name, desc, material, features, instances)
#   features:
#     ("extrude", segments, holes[(cx,cy,r)], depth)     Front plane, mid-plane
#     ("revolve_xy", profile_points, axis_p0, axis_p1)   Front plane
#     ("revolve_z", profile_points_sr)                   Right plane, axis = Z
#   instances: list of (tx, ty, tz) translations in mm


def hole(p, d):
    return (p[0], p[1], (d + HOLE_CLEAR) / 2.0)


def zc(rng):
    return (rng[0] + rng[1]) / 2.0


def zlen(rng):
    return rng[1] - rng[0]


def pin_profile(d, D, k, half_len, plain=False):
    """Revolve profile (s, r) for a pin centred on s = 0.

    Outer extent is symmetric (+-(half_len + k)) so it does not matter on
    which side SolidWorks puts the head.
    """
    r, R = d / 2.0, D / 2.0
    if plain:   # plain pin with two retaining rings (collars) at the ends
        c = r + 3.0
        return [(-half_len, 0), (-half_len, c), (-half_len + 1.5, c), (-half_len + 1.5, r),
                (half_len - 1.5, r), (half_len - 1.5, c), (half_len, c), (half_len, 0)]
    return [(-half_len - k, 0), (-half_len - k, R), (-half_len, R), (-half_len, r),
            (half_len + k, r), (half_len + k, 0)]


def ring_profile(r_in, r_out, half_len):
    return [(-half_len, r_in), (-half_len, r_out), (half_len, r_out), (half_len, r_in)]


def static_parts():
    parts = []
    # Frame side plates
    fp = [(-470, FRAME_BOTTOM), (395, FRAME_BOTTOM), (395, 62), (140, 62),
          (75, 232), (-55, 232), (-135, 150), (-470, 150)]
    holes = [hole(P2, PIN["pin2"]["d"]), hole(P5, PIN["pin5"]["d"]), hole(PB, PIN["pinB"]["d"]),
             (X_FRONT_AXLE, Y_FRONT_AXLE, 10.25), (X_REAR_AXLE, Y_REAR_AXLE, 8.25)]
    parts.append(dict(name="01_frame_side_plate", desc="Frame side plate 8 mm",
                      material="Steel plate (AISI 1020 HR)",
                      features=[("extrude", polygon_segments(fp), holes, zlen(Z["frame"]))],
                      instances=[(0, 0, zc(Z["frame"])), (0, 0, -zc(Z["frame"]))],
                      outline=fp))
    inner = 2 * Z["frame"][0]
    rp = [(-470, FRAME_BOTTOM), (-460, FRAME_BOTTOM), (-460, 150), (-470, 150)]
    parts.append(dict(name="02_rear_cross_plate", desc="Rear cross plate 10 mm",
                      material="Steel plate (AISI 1020 HR)",
                      features=[("extrude", polygon_segments(rp), [], inner)],
                      instances=[(0, 0, 0)], outline=rp))
    bp = [(-460, 34), (-400, 34), (-400, 44), (-460, 44)]
    parts.append(dict(name="03_pump_base_plate", desc="Pump base plate 10 mm",
                      material="Steel plate (AISI 1020 HR)",
                      features=[("extrude", polygon_segments(bp), [], inner)],
                      instances=[(0, 0, 0)], outline=bp))
    # Bosses
    parts.append(dict(name="04_pin2_boss", desc="Pin-2 boss, welded to frame plate",
                      material="AISI 1020 HR",
                      features=[("revolve_z", ring_profile(18.25, 33.0, zlen(Z["boss2"]) / 2))],
                      instances=[(P2[0], P2[1], zc(Z["boss2"])), (P2[0], P2[1], -zc(Z["boss2"]))],
                      axial=(18.25, 33.0)))
    parts.append(dict(name="05_pin5_boss", desc="Pin-5 boss, welded to frame plate",
                      material="AISI 1020 HR",
                      features=[("revolve_z", ring_profile(10.25, 20.0, zlen(Z["boss5"]) / 2))],
                      instances=[(P5[0], P5[1], zc(Z["boss5"])), (P5[0], P5[1], -zc(Z["boss5"]))],
                      axial=(10.25, 20.0)))
    # Axles and wheels
    zw = zc(Z["wheel"])
    parts.append(dict(name="06_front_axle", desc="Front axle d20", material="AISI 1045",
                      features=[("revolve_z", [(-Z["wheel"][1] - 3, 0), (-Z["wheel"][1] - 3, 10),
                                               (Z["wheel"][1] + 3, 10), (Z["wheel"][1] + 3, 0)])],
                      instances=[(X_FRONT_AXLE, Y_FRONT_AXLE, 0)], axial=(0, 10)))
    parts.append(dict(name="07_rear_axle", desc="Rear castor axle d16", material="AISI 1045",
                      features=[("revolve_z", [(-Z["wheel"][1] - 3, 0), (-Z["wheel"][1] - 3, 8),
                                               (Z["wheel"][1] + 3, 8), (Z["wheel"][1] + 3, 0)])],
                      instances=[(X_REAR_AXLE, Y_REAR_AXLE, 0)], axial=(0, 8)))
    hw = zlen(Z["wheel"]) / 2
    parts.append(dict(name="08_front_wheel", desc="Front wheel d70", material="Steel",
                      features=[("revolve_z", ring_profile(10.25, R_FRONT_WHEEL, hw))],
                      instances=[(X_FRONT_AXLE, Y_FRONT_AXLE, zw), (X_FRONT_AXLE, Y_FRONT_AXLE, -zw)],
                      axial=(10.25, R_FRONT_WHEEL)))
    parts.append(dict(name="09_rear_castor_wheel", desc="Rear castor wheel d50", material="Steel",
                      features=[("revolve_z", ring_profile(8.25, R_REAR_WHEEL, hw - 1))],
                      instances=[(X_REAR_AXLE, Y_REAR_AXLE, zw), (X_REAR_AXLE, Y_REAR_AXLE, -zw)],
                      axial=(8.25, R_REAR_WHEEL)))
    # Pump (vertical, revolved about x = X_PUMP)
    ro, ri = PUMP_BORE / 2 + PUMP_T, PUMP_BORE / 2
    pump = [(X_PUMP, 44), (X_PUMP + ro, 44), (X_PUMP + ro, 160), (X_PUMP + ri, 160),
            (X_PUMP + ri, 54), (X_PUMP, 54)]
    parts.append(dict(name="10_pump_cylinder", desc="Pump cylinder bore 20, t 3.5",
                      material="AISI 1020 CD",
                      features=[("revolve_xy", pump, (X_PUMP, 40), (X_PUMP, 200))],
                      instances=[(0, 0, 0)], outline=pump))
    plunger = [(X_PUMP, 120), (X_PUMP + ri, 120), (X_PUMP + ri, 145), (X_PUMP + 6, 145),
               (X_PUMP + 6, 200), (X_PUMP, 200)]
    parts.append(dict(name="11_pump_plunger", desc="Pump plunger d20 / rod d12",
                      material="AISI 1020 CD",
                      features=[("revolve_xy", plunger, (X_PUMP, 110), (X_PUMP, 210))],
                      instances=[(0, 0, 0)], outline=plunger))
    hd = (math.cos(rad(HANDLE_ANGLE)), math.sin(rad(HANDLE_ANGLE)))
    h0 = (X_PUMP, 205.0)
    handle = axis_profile(h0, hd, [(0, 10.5), (0, 12.5), (HANDLE_LEN, 12.5), (HANDLE_LEN, 10.5)])
    parts.append(dict(name="12_handle", desc="Handle tube d25 x 1250", material="Steel tube",
                      features=[("revolve_xy", handle, h0, add(h0, mul(hd, HANDLE_LEN)))],
                      instances=[(0, 0, 0)], outline=handle))
    # Pins (placement depends on pose -> instances filled in per assembly)
    half = dict(
        pin1=Z["arm"][1] + 1,
        pin2=Z["frame"][1] + 1,
        pin3=Z["cup"][1] + 1.5,
        pin4=Z["link"][1] + 1,
        pin5=(Z["frame"][1] + 1 - (Z["link"][0] - 1)) / 2,
        pinB=Z["frame"][1] + 1,
    )
    for key, num in (("pin1", "13"), ("pin2", "14"), ("pin3", "15"), ("pin4", "16"),
                     ("pin5", "17"), ("pinB", "18")):
        p = PIN[key]
        plain = key == "pin3"
        desc = (f"Pin 3 d{p['d']} plain + retaining rings" if plain
                else f"Clevis pin ISO 2341-B d{p['d']}" + (" (ram base, assumed)" if key == "pinB" else ""))
        parts.append(dict(name=f"{num}_{key}", desc=desc, material="see report table 1",
                          features=[("revolve_z", pin_profile(p["d"], p["D"], p["k"], half[key], plain))],
                          instances=None, pin=key, axial=(0, p["D"] / 2 if not plain else p["d"] / 2 + 3),
                          half=half[key] + (0 if plain else p["k"])))
    # Ram-base spacers (outside the barrel radius only)
    sp_lo = BORE / 2 + BARREL_T + 1.0
    sp = (sp_lo, Z["frame"][0] - 1.0)
    parts.append(dict(name="19_pinB_spacer", desc="Spacer tube on ram base pin",
                      material="AISI 1020", features=[("revolve_z", ring_profile(16.75, 25.0, zlen(sp) / 2))],
                      instances=[(PB[0], PB[1], zc(sp)), (PB[0], PB[1], -zc(sp))], axial=(16.75, 25.0),
                      zr=sp))
    return parts


def moving_parts(ps, suffix):
    """Parts whose geometry depends on the pose ps (drawn in absolute XY)."""
    parts = []
    p1, p2, p3, p4, p5, pB = ps["p1"], ps["p2"], ps["p3"], ps["p4"], ps["p5"], ps["pB"]
    # Lift arm + bell crank plate (one plate per side)
    segs, poly = convex_hull_outline([(p2[0], p2[1], ARM_R["pin2"]),
                                      (p1[0], p1[1], ARM_R["pin1"]),
                                      (p3[0], p3[1], ARM_R["pin3"])])
    holes = [hole(p1, PIN["pin1"]["d"]), hole(p2, PIN["pin2"]["d"]), hole(p3, PIN["pin3"]["d"])]
    parts.append(dict(name="20_lift_arm_plate" + suffix, desc="Lift arm / bell crank plate 10 mm",
                      material="AISI 1035 HR (report: cast iron/steel)",
                      features=[("extrude", segs, holes, zlen(Z["arm"]))],
                      instances=[(0, 0, zc(Z["arm"])), (0, 0, -zc(Z["arm"]))], outline=poly))
    # Parallel link bar
    segs, poly = convex_hull_outline([(p5[0], p5[1], LINK_HALF), (p4[0], p4[1], LINK_HALF)])
    holes = [hole(p5, PIN["pin5"]["d"]), hole(p4, PIN["pin4"]["d"])]
    parts.append(dict(name="21_parallel_link_bar" + suffix, desc="Parallel link bar 30 x 10",
                      material="AISI 1035 HR",
                      features=[("extrude", segs, holes, zlen(Z["link"]))],
                      instances=[(0, 0, zc(Z["link"])), (0, 0, -zc(Z["link"]))], outline=poly))
    # Saddle side plate (cup wall)
    base_bot, base_top, stem_top, pad_top = saddle_levels(p3)
    segs, poly = convex_hull_outline([(p3[0], p3[1], CUP_R3), (p4[0], p4[1], CUP_R4),
                                      (p3[0] - CUP_W / 2, base_top, 0), (p3[0] + CUP_W / 2, base_top, 0)])
    holes = [hole(p3, PIN["pin3"]["d"]), hole(p4, PIN["pin4"]["d"])]
    parts.append(dict(name="22_saddle_side_plate" + suffix, desc="Cup side wall 6 mm",
                      material="Ductile iron 65-45-12",
                      features=[("extrude", segs, holes, zlen(Z["cup"]))],
                      instances=[(0, 0, zc(Z["cup"])), (0, 0, -zc(Z["cup"]))], outline=poly))
    # Cup base + stem + pad
    x3 = p3[0]
    base = [(x3 - CUP_W / 2, base_bot), (x3 + CUP_W / 2, base_bot),
            (x3 + CUP_W / 2, base_top), (x3 - CUP_W / 2, base_top)]
    sr, pr = STEM_D / 2, PAD_D / 2
    stem = [(x3, base_top - 2), (x3 + sr, base_top - 2), (x3 + sr, stem_top),
            (x3 + pr, stem_top), (x3 + pr, pad_top), (x3, pad_top)]
    parts.append(dict(name="23_saddle_cup" + suffix, desc="Cup base t16 + stem d40 + pad d90",
                      material="Ductile iron 65-45-12 / AISI 1020 HR",
                      features=[("extrude", polygon_segments(base), [], 2 * Z["cup"][0]),
                                ("revolve_xy", stem, (x3, base_top - 4), (x3, pad_top + 2))],
                      instances=[(0, 0, 0)], outline=base + stem))
    # Ram: barrel with base eye, reservoir, rod with piston and rod eye
    a = ps["ram_dir"]
    nvec = (-a[1], a[0])
    ro, ri = BORE / 2 + BARREL_T, BORE / 2
    barrel_ur = [(U_CAP_REAR, 0), (U_CAP_REAR, ro), (U_BARREL_END, ro), (U_BARREL_END, ROD_D / 2 + 0.5),
                 (U_GLAND, ROD_D / 2 + 0.5), (U_GLAND, ri), (U_CAP_FRONT, ri), (U_CAP_FRONT, 0)]
    barrel = axis_profile(pB, a, barrel_ur)
    eye_end = add(pB, mul(a, U_CAP_FRONT - 2))
    segs, poly = convex_hull_outline([(pB[0], pB[1], 25.0),
                                      (*add(eye_end, mul(nvec, 17)), 0), (*add(eye_end, mul(nvec, -17)), 0)])
    parts.append(dict(name="24_ram_barrel" + suffix, desc="Ram cylinder bore 63, t 5, with base eye",
                      material="AISI 1015 CD",
                      features=[("revolve_xy", barrel, pB, add(pB, mul(a, L_CLOSED))),
                                ("extrude", segs, [hole(pB, PIN["pinB"]["d"])], 2 * Z["rod_eye"][1])],
                      instances=[(0, 0, 0)], outline=barrel + poly))
    rr_o, rr_i = RES_ID / 2 + RES_T, RES_ID / 2
    res_ur = [(U_RES_START, ro), (U_RES_START, rr_o), (U_BARREL_END, rr_o), (U_BARREL_END, ro),
              (U_BARREL_END - RES_T, ro), (U_BARREL_END - RES_T, rr_i),
              (U_RES_START + RES_T, rr_i), (U_RES_START + RES_T, ro)]
    res = axis_profile(pB, a, res_ur)
    parts.append(dict(name="25_reservoir" + suffix, desc="Annular reservoir d96/104",
                      material="AISI 1010 HR",
                      features=[("revolve_xy", res, pB, add(pB, mul(a, L_CLOSED)))],
                      instances=[(0, 0, 0)], outline=res))
    L = ps["ram_len"]
    e = L - L_CLOSED
    rod_ur = [(U_CAP_FRONT + e, 0), (U_CAP_FRONT + e, ri), (U_CAP_FRONT + 25 + e, ri),
              (U_CAP_FRONT + 25 + e, ROD_D / 2), (L - 20, ROD_D / 2), (L - 20, 0)]
    rod = axis_profile(pB, a, rod_ur)
    eye_start = add(pB, mul(a, L - 37))
    segs, poly = convex_hull_outline([(p1[0], p1[1], 30.0),
                                      (*add(eye_start, mul(nvec, 17)), 0), (*add(eye_start, mul(nvec, -17)), 0)])
    parts.append(dict(name="26_piston_and_rod" + suffix, desc="Piston d63 + rod d34 + rod eye",
                      material="AISI 1020 CD",
                      features=[("revolve_xy", rod, pB, add(pB, mul(a, L))),
                                ("extrude", segs, [hole(p1, PIN["pin1"]["d"])], 2 * Z["rod_eye"][1])],
                      instances=[(0, 0, 0)], outline=rod + poly))
    return parts


def pin_instances(ps):
    zp5 = (Z["link"][0] - 1 + Z["frame"][1] + 1) / 2
    return dict(
        pin1=[(ps["p1"][0], ps["p1"][1], 0)],
        pin2=[(ps["p2"][0], ps["p2"][1], 0)],
        pin3=[(ps["p3"][0], ps["p3"][1], 0)],
        pin4=[(ps["p4"][0], ps["p4"][1], 0)],
        pin5=[(ps["p5"][0], ps["p5"][1], zp5), (ps["p5"][0], ps["p5"][1], -zp5)],
        pinB=[(ps["pB"][0], ps["pB"][1], 0)],
    )


def assembly_layout(theta, suffix):
    """Returns (parts_to_build, placements[(part_name, (tx,ty,tz))], pose)."""
    ps = pose(theta)
    st = static_parts()
    mv = moving_parts(ps, suffix)
    pins = pin_instances(ps)
    placements = []
    for p in st + mv:
        inst = pins[p["pin"]] if p.get("pin") else p["instances"]
        for t in inst:
            placements.append((p["name"], t))
    return st, mv, placements, ps


# =============================================================================
# 6. CHECKS (printed in both modes)
# =============================================================================
def run_checks():
    out = []
    pmin, pmax = pose(THETA_MIN), pose(THETA_MAX)
    out.append("=== Geometry (report values reproduced) ===")
    out.append(f"l1 = {L1:.3f} mm, l2 = {L2:.3f} mm, hm = {HM:.3f} mm")
    out.append(f"ram length min/max = {pmin['ram_len']:.1f} / {pmax['ram_len']:.1f} mm, "
               f"stroke = {pmax['ram_len'] - L_CLOSED:.1f} mm")
    out.append(f"ram force lowest = {pmin['F']:.3f} kN, highest = {pmax['F']:.3f} kN")

    out.append("\n=== Saddle height (the h_cup = 35 mm stack-up) ===")
    for tag, ps in (("lowest", pmin), ("highest", pmax)):
        top = saddle_levels(ps["p3"])[3]
        out.append(f"{tag:8s}: pin 3 at {ps['p3'][1]:6.1f} mm, saddle top at {top:6.1f} mm "
                   f"(report: {H_MIN if tag == 'lowest' else H_MAX:.0f} mm)")
    stack = saddle_levels((0, 0))[3]
    out.append(f"  parts stack {stack:.0f} mm above pin 3 (arm tip r{ARM_R['pin3']:.0f}+1, base {CUP_BASE_T:.0f}, "
               f"stem {STEM_LEN:.0f}, pad {PAD_T:.0f}); report assumes {H_CUP:.0f} mm.")
    out.append("  -> set STEM_LEN / PAD_T smaller to approach 100 mm, or re-run the geometry with a")
    out.append("     larger h_cup (lower pin 3), which changes l1, l2 and all the forces.")

    out.append("\n=== Floor clearances over the full lift ===")
    min_res, th_res, min_link = 1e9, None, 1e9
    rr = RES_ID / 2 + RES_T
    th = THETA_MIN
    while th <= THETA_MAX + 1e-9:
        ps = pose(th)
        a = ps["ram_dir"]
        cos_a = math.cos(rad(ps["alpha"]))
        for u in (U_RES_START, U_BARREL_END):
            yc = ps["pB"][1] + u * a[1]
            low = yc - rr * cos_a
            if low < min_res:
                min_res, th_res = low, th
        min_link = min(min_link, ps["p4"][1] - LINK_HALF)
        th += 0.5
    out.append(f"reservoir lowest point: {min_res:.1f} mm above floor at arm angle {th_res:+.1f} deg "
               f"(report checked only the lowest position: 17.1 mm)")
    if min_res < FRAME_BOTTOM:
        out.append(f"  WARNING: below the frame bottom edge ({FRAME_BOTTOM:.0f} mm) -- the reservoir "
                   "front end dips when the ram tilts down at mid-lift.")
    out.append(f"link / saddle bracket lowest point: {min_link:.1f} mm above floor")

    out.append("\n=== Fit checks for the chosen layout ===")
    out.append(f"rod d{ROD_D:.0f} between arm plates: radial gap {Z['arm'][0] - ROD_D / 2:.1f} mm each side")
    arm_min_x = min(x for x, _ in convex_hull_outline([(P2[0], P2[1], ARM_R['pin2']),
                                                         (*pmin['p1'], ARM_R['pin1']),
                                                         (*pmin['p3'], ARM_R['pin3'])])[1])
    res_front = pmin["pB"][0] + U_BARREL_END
    out.append(f"arm plate to barrel/reservoir front at lowest position: {arm_min_x - res_front:.1f} mm")
    dmin = 1e9
    th = THETA_MIN
    while th <= THETA_MAX + 1e-9:
        ps = pose(th)
        u = (math.cos(rad(th)), math.sin(rad(th)))
        v = sub(ps["p3"], ps["p5"])
        dmin = min(dmin, abs(v[0] * u[1] - v[1] * u[0]))
        th += 0.5
    out.append(f"link bar passes {dmin:.1f} mm from pin 3 axis (bar half-width {LINK_HALF:.0f}) -> "
               "pin 3 cannot have a protruding head; modelled as a plain pin with retaining rings")
    out.append(f"ram end cap thickness = {U_CAP_FRONT - U_CAP_REAR:.0f} mm "
               "(report's 25 mm base-eye allowance in Lc leaves no room for a realistic 15-20 mm cap)")

    out.append("\n=== Pin re-check with the plate stacking used in the model ===")
    def chk(name, F, d, a, b, g, Sy, central=False, single=False):
        V = F if single else F / 2
        e = a / 2 + g + (b / 4 if central else b / 2)
        sb = 32 * V * e / (math.pi * d ** 3)
        return f"{name}: e = {e:4.1f} mm, sigma_b = {sb:6.1f} MPa, n_b = {Sy / sb:4.2f}"
    out.append(chk("pin 1 (eye b=34)", 57254.3, 33, 10, 34, 1, 210, central=True) + "   (report e = 13.5)")
    out.append(chk("pin 3", 39159.4, 24, 10, 6, 1, 270) + "   (same as report)")
    out.append(chk("pin 4 (g = 2 mm)", 22063.2, 18, 10, 6, 2, 310) + "   (report e = 9)")
    out.append(chk("pin 5 (each side)", 11031.6, 20, 8, 10, 1, 370, single=True) + "   (same as report)")
    out.append(chk("pin 2", 84377.3, 36, 10, 10, 1, 210) + "   (same as report)")
    return "\n".join(out)


# =============================================================================
# 7. DRY-RUN PREVIEW (matplotlib)
# =============================================================================
def preview(png_path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Rectangle, Circle

    fig, axes = plt.subplots(3, 1, figsize=(13, 14), gridspec_kw=dict(height_ratios=[3, 3, 1.4]))
    colors = {}
    palette = ["#4C72B0", "#DD8452", "#55A868", "#C44E52", "#8172B3", "#937860",
               "#DA8BC3", "#8C8C8C", "#CCB974", "#64B5CD"]

    def col(name):
        key = name.split("_max")[0]
        if key not in colors:
            colors[key] = palette[len(colors) % len(palette)]
        return colors[key]

    for ax, theta, title in ((axes[0], THETA_MIN, "Side view - lowest position"),
                             (axes[1], THETA_MAX, "Side view - highest position")):
        st, mv, placements, ps = assembly_layout(theta, "")
        for p in st + mv:
            c = col(p["name"])
            if "outline" in p:
                ax.add_patch(Polygon(p["outline"], closed=True, fc=c, ec="k", lw=0.6, alpha=0.45))
            elif p.get("pin"):
                for (tx, ty, tz) in pin_instances(ps)[p["pin"]]:
                    ax.add_patch(Circle((tx, ty), PIN[p["pin"]]["d"] / 2, fc=c, ec="k", lw=0.6))
            else:
                for (tx, ty, tz) in p["instances"]:
                    ax.add_patch(Circle((tx, ty), p["axial"][1], fc=c, ec="k", lw=0.6, alpha=0.6))
        ax.axhline(0, color="k", lw=1.5)
        top = saddle_levels(ps["p3"])[3]
        ax.axhline(H_MIN if theta == THETA_MIN else H_MAX, color="r", ls="--", lw=0.8)
        ax.text(400, (H_MIN if theta == THETA_MIN else H_MAX) + 8, "report height", color="r", fontsize=8)
        ax.set_title(f"{title}  (arm {theta:+.0f} deg, saddle top {top:.0f} mm)")
        ax.set_aspect("equal")
        ax.set_xlim(-1550, 450)
        ax.set_ylim(-20, 880)
        ax.grid(alpha=0.2)

    ax = axes[2]
    st, mv, placements, ps = assembly_layout(THETA_MIN, "")
    for p in st + mv:
        c = col(p["name"])
        if p.get("pin"):
            insts = pin_instances(ps)[p["pin"]]
        else:
            insts = p["instances"]
        for (tx, ty, tz) in insts:
            f = p["features"][0]
            if f[0] == "extrude":
                xs = [q[0] for q in p["outline"]]
                ax.add_patch(Rectangle((min(xs), tz - f[3] / 2), max(xs) - min(xs), f[3],
                                       fc=c, ec="k", lw=0.5, alpha=0.4))
            elif f[0] == "revolve_z":
                s = [q[0] for q in f[1]]
                r = max(q[1] for q in f[1])
                ax.add_patch(Rectangle((tx - r, tz + min(s)), 2 * r, max(s) - min(s),
                                       fc=c, ec="k", lw=0.5, alpha=0.6))
            else:
                xs = [q[0] for q in p["outline"]]
                r = max(abs(q[1] - (p["outline"][0][1])) for q in p["outline"])
                if p["name"].startswith(("24", "25", "26")):
                    r = (RES_ID / 2 + RES_T) if p["name"].startswith("25") else BORE / 2 + BARREL_T
                    if p["name"].startswith("26"):
                        r = ROD_D / 2
                elif p["name"].startswith("23"):
                    r = PAD_D / 2
                else:
                    r = 13.5
                ax.add_patch(Rectangle((min(xs), -r), max(xs) - min(xs), 2 * r,
                                       fc=c, ec="k", lw=0.5, alpha=0.4))
    ax.set_title("Top view - lowest position (approximate, for layout checking)")
    ax.set_aspect("equal")
    ax.set_xlim(-1550, 450)
    ax.set_ylim(-110, 110)
    ax.grid(alpha=0.2)
    fig.tight_layout()
    fig.savefig(png_path, dpi=110)
    print(f"preview written: {png_path}")


# =============================================================================
# 8. SOLIDWORKS BUILDER (COM API via pywin32)
# =============================================================================
MM = 0.001   # mm -> m


def _c0(obj, name):
    """Call a zero-argument COM method.

    With late binding, pywin32 often *invokes* a zero-argument SolidWorks
    method as soon as the attribute is read (it can't tell methods from
    properties), so obj.Method() would then try to call the result.  This
    works in both cases.
    """
    import types
    v = getattr(obj, name)
    if isinstance(v, (types.MethodType, types.FunctionType)):
        return v()
    return v


class SolidWorksBuilder:
    def __init__(self, outdir):
        import pythoncom
        import win32com.client as wc
        self.wc, self.pc = wc, pythoncom
        try:
            self.app = wc.GetActiveObject("SldWorks.Application")
        except Exception:
            self.app = wc.Dispatch("SldWorks.Application")
        self.app.Visible = True
        self.outdir = outdir
        self.tpl = dict(part=self.app.GetUserPreferenceStringValue(8),
                        asm=self.app.GetUserPreferenceStringValue(9),
                        drw=self.app.GetUserPreferenceStringValue(10))
        for k, v in self.tpl.items():
            if not v or not os.path.exists(v):
                raise RuntimeError(f"No default {k} template found ({v!r}). Set it in Tools > Options > "
                                   "System Options > Default Templates.")
        self.paths = {}
        self.centers = {}   # part bounding-box centre (mm) in part coordinates

    # ---- small COM helpers ---------------------------------------------------
    def _null(self):
        return self.wc.VARIANT(self.pc.VT_DISPATCH, None)

    def _darray(self, values):
        return self.wc.VARIANT(self.pc.VT_ARRAY | self.pc.VT_R8, [float(v) for v in values])

    @staticmethod
    def _planes(model):
        planes, f = [], _c0(model, "FirstFeature")
        while f is not None and len(planes) < 3:
            if _c0(f, "GetTypeName2") == "RefPlane":
                planes.append(f)
            f = _c0(f, "GetNextFeature")
        if len(planes) < 3:
            raise RuntimeError("Could not find the three default planes in the part template.")
        return planes   # Front, Top, Right

    def _sketch(self, model, plane, draw):
        model.ClearSelection2(True)
        plane.Select2(False, 0)
        skm = model.SketchManager
        skm.InsertSketch(True)
        skm.AddToDB = True
        try:
            extra = draw(skm)
        finally:
            skm.AddToDB = False
        skm.InsertSketch(True)
        return model.FeatureByPositionReverse(0), extra

    @staticmethod
    def _draw_segments(skm, segs, holes):
        for s in segs:
            if s[0] == "L":
                (x1, y1), (x2, y2) = s[1], s[2]
                skm.CreateLine(x1 * MM, y1 * MM, 0, x2 * MM, y2 * MM, 0)
            else:
                (x1, y1), (x2, y2), (xm, ym) = s[1], s[2], s[3]
                skm.Create3PointArc(x1 * MM, y1 * MM, 0, x2 * MM, y2 * MM, 0, xm * MM, ym * MM, 0)
        for (cx, cy, r) in holes:
            skm.CreateCircleByRadius(cx * MM, cy * MM, 0, r * MM)

    def _extrude_mid(self, model, sketch_feat, depth, part_name=""):
        fm = model.FeatureManager
        f = None
        for attempt in range(2):
            model.ClearSelection2(True)
            if attempt == 0:
                ok = sketch_feat.Select2(False, 0)
            else:   # retry: select the sketch by name through the document itself
                ok = model.Extension.SelectByID2(_c0(sketch_feat, "Name"), "SKETCH",
                                                 0, 0, 0, False, 0, self._null(), 0)
            if not ok:
                continue
            f = fm.FeatureExtrusion2(
                True, False, False, 6, 0, depth * MM, 0, False, False, False, False, 0, 0,
                False, False, False, False, True, True, True, 0, 0, False)
            if f is not None:
                return
        # ---- diagnostics so the next failure tells us why ----
        info = []
        try:
            info.append(f"model={_c0(model, 'GetTitle')!r}, active={_c0(_c0(self.app, 'ActiveDoc'), 'GetTitle')!r}")
        except Exception:
            pass
        try:
            sk = _c0(sketch_feat, "GetSpecificFeature2")
            segs = sk.GetSketchSegments() or ()
            info.append(f"sketch {_c0(sketch_feat, 'Name')!r} has {len(segs)} segments")
            info.append(f"sketch contours: {len(sk.GetSketchContours() or ())}")
        except Exception as ex:
            info.append(f"(could not inspect sketch: {ex})")
        raise RuntimeError(f"Extrusion failed in {part_name}: " + "; ".join(info))

    def _revolve(self, model, sketch_feat, centerline):
        # 1st try: sketch only (its single centreline is used as the axis);
        # then retry with the centreline explicitly selected as the axis.
        for mark in (None, 16, 4):
            model.ClearSelection2(True)
            sketch_feat.Select2(False, 0)
            if mark is not None:
                try:
                    sd = _c0(model.SelectionManager, "CreateSelectData")
                    sd.Mark = mark
                    centerline.Select4(True, sd)
                except Exception:
                    continue
            f = model.FeatureManager.FeatureRevolve2(
                True, True, False, False, False, False, 0, 0, 2 * math.pi, 0,
                False, False, 0, 0, 0, 0, 0, True, True, True)
            if f is not None:
                return
        raise RuntimeError("Revolve failed")

    def _save(self, model, path):
        try:
            err = model.SaveAs3(path, 0, 1)
            if err == 0:
                return
        except Exception:
            pass
        e = self.wc.VARIANT(self.pc.VT_BYREF | self.pc.VT_I4, 0)
        w = self.wc.VARIANT(self.pc.VT_BYREF | self.pc.VT_I4, 0)
        ok = model.Extension.SaveAs(path, 0, 1, self._null(), e, w)
        if not ok:
            raise RuntimeError(f"Could not save {path} (error {e.value})")

    # ---- parts -----------------------------------------------------------------
    def build_part(self, p):
        path = os.path.join(self.outdir, p["name"] + ".SLDPRT")
        model = self.app.NewDocument(self.tpl["part"], 0, 0, 0)
        if model is None:
            raise RuntimeError("Could not create a new part")
        front, top, right = self._planes(model)
        for f in p["features"]:
            if f[0] == "extrude":
                _, segs, holes, depth = f
                sk, _ = self._sketch(model, front, lambda skm: self._draw_segments(skm, segs, holes))
                self._extrude_mid(model, sk, depth, p["name"])
            elif f[0] == "revolve_xy":
                _, pts, a0, a1 = f

                def draw(skm, pts=pts, a0=a0, a1=a1):
                    self._draw_segments(skm, polygon_segments(pts), [])
                    return skm.CreateCenterLine(a0[0] * MM, a0[1] * MM, 0, a1[0] * MM, a1[1] * MM, 0)
                sk, cl = self._sketch(model, front, draw)
                self._revolve(model, sk, cl)
            elif f[0] == "revolve_z":
                _, pts = f
                smin = min(q[0] for q in pts) - 5
                smax = max(q[0] for q in pts) + 5

                def draw(skm, pts=pts, smin=smin, smax=smax):
                    self._draw_segments(skm, polygon_segments(pts), [])
                    return skm.CreateCenterLine(smin * MM, 0, 0, smax * MM, 0, 0)
                sk, cl = self._sketch(model, right, draw)
                self._revolve(model, sk, cl)
        try:
            cpm = model.Extension.CustomPropertyManager("")
            cpm.Add3("Description", 30, p["desc"], 2)
            cpm.Add3("Material", 30, p["material"], 2)
        except Exception:
            pass
        _c0(model, "EditRebuild3")
        try:
            b = list(model.GetPartBox(True))        # metres: xmin,ymin,zmin,xmax,ymax,zmax
            self.centers[p["name"]] = tuple((b[i] + b[i + 3]) / 2 / MM for i in range(3))
        except Exception as ex:
            print(f"  WARNING: no bounding box for {p['name']} ({ex})")
        self._save(model, path)
        # close it so the next new part is the only (and therefore active) document
        self._close_doc(model)
        self.paths[p["name"]] = path
        print(f"  part  {p['name']}")

    def _close_doc(self, doc):
        for key in ("GetPathName", "GetTitle"):
            try:
                name = _c0(doc, key)
                if name:
                    self.app.CloseDoc(name)
                    return
            except Exception:
                pass

    def _open_docs(self):
        docs = []
        try:
            d = _c0(self.app, "GetFirstDocument")
            while d is not None:
                docs.append(d)
                d = _c0(d, "GetNext")
        except Exception:
            pass
        return docs

    @staticmethod
    def _stem(name):
        return os.path.splitext(os.path.basename(name or ""))[0].lower()

    def _close_same_title(self, path):
        """Close any open document with the same file name but a different path
        (e.g. a part left open by an earlier, failed run)."""
        want = self._stem(path)
        closed = 0
        for d in self._open_docs():
            try:
                other = _c0(d, "GetPathName") or _c0(d, "GetTitle")
            except Exception:
                continue
            if self._stem(other) == want and os.path.normcase(other) != os.path.normcase(path):
                self._close_doc(d)
                closed += 1
        return closed

    def _cleanup_previous_runs(self):
        """Close documents left open by earlier (failed) runs of this script:
        anything saved in a jack_cad_* folder, and unsaved assemblies/drawings
        that only reference jack_cad_* parts.  Other documents are left alone."""
        def ours(p):
            return "jack_cad_" in (p or "").lower()

        closed = 0
        for doc_type in (3, 2, 1):            # drawings, assemblies, then parts
            for d in self._open_docs():
                try:
                    if _c0(d, "GetType") != doc_type:
                        continue
                    path = _c0(d, "GetPathName")
                except Exception:
                    continue
                kill = ours(path)
                if not path and doc_type == 2:   # unsaved assembly from a crash
                    try:
                        comps = d.GetComponents(False) or ()
                        paths = [_c0(c, "GetPathName") for c in comps]
                        kill = bool(paths) and all(ours(p) for p in paths)
                    except Exception:
                        kill = False
                if kill:
                    try:
                        self.app.CloseDoc(path or _c0(d, "GetTitle"))
                        closed += 1
                    except Exception:
                        pass
        if closed:
            print(f"  closed {closed} document(s) left open by earlier runs")

    def _open_parts_silently(self, names):
        """AddComponent5 needs the part files loaded in memory."""
        self.app.DocumentVisible(False, 1)
        try:
            for n in dict.fromkeys(names):
                path = self.paths[n]
                try:
                    if self.app.GetOpenDocumentByName(path) is not None:
                        continue                      # already loaded from this folder
                except Exception:
                    pass
                for attempt in range(2):
                    e = self.wc.VARIANT(self.pc.VT_BYREF | self.pc.VT_I4, 0)
                    w = self.wc.VARIANT(self.pc.VT_BYREF | self.pc.VT_I4, 0)
                    doc = self.app.OpenDoc6(path, 1, 1, "", e, w)   # swDocPART, Silent
                    if doc is not None:
                        break
                    # 65536 = swFileWithSameTitleAlreadyOpen -> close the stale copy and retry
                    if attempt == 0 and e.value == 65536 and self._close_same_title(path):
                        continue
                    raise RuntimeError(
                        f"Could not open {path} (error {e.value}). If a part with the same name "
                        "is open in SolidWorks, close it (or restart SolidWorks) and run again.")
        finally:
            self.app.DocumentVisible(True, 1)

    # ---- component placement helpers -------------------------------------------
    def _make_transform(self, mu, comp, tx, ty, tz):
        """Pure-translation MathTransform; several routes because pywin32 late
        binding sometimes reports 'Member not found' for CreateTransform."""
        arr = [1, 0, 0, 0, 1, 0, 0, 0, 1, tx * MM, ty * MM, tz * MM, 1, 0, 0, 0]
        try:
            return mu.CreateTransform(self._darray(arr))
        except Exception:
            pass
        try:
            mu._FlagAsMethod("CreateTransform")
            return mu.CreateTransform(self._darray(arr))
        except Exception:
            pass
        try:                      # reuse the component's own transform object
            t = _c0(comp, "Transform2")
            t.ArrayData = self._darray(arr)
            return t
        except Exception:
            return None

    @staticmethod
    def _origin(comp):
        try:
            d = list(_c0(comp, "Transform2").ArrayData)
            return d[9] / MM, d[10] / MM, d[11] / MM
        except Exception:
            return None

    def _at(self, comp, tx, ty, tz, tol=0.01):
        o = self._origin(comp)
        return o is not None and max(abs(o[0] - tx), abs(o[1] - ty), abs(o[2] - tz)) < tol

    def _reinsert(self, asm, comp, pname, tx, ty, tz):
        o = self._origin(comp)
        if o is None:
            return comp
        # AddComponent5 places the part by its bounding-box centre, so the part
        # origin lands at (insert point - c).  Insert again corrected by the error.
        nx, ny, nz = 2 * tx - o[0], 2 * ty - o[1], 2 * tz - o[2]
        asm.ClearSelection2(True)
        comp.Select4(False, self._null(), False)
        _c0(asm, "EditDelete")
        new = asm.AddComponent5(self.paths[pname], 0, "", False, "", nx * MM, ny * MM, nz * MM)
        return new if new is not None else comp

    # ---- assembly --------------------------------------------------------------
    def build_assembly(self, name, placements):
        try:
            return self._build_assembly(name, placements)
        except Exception:
            # close the half-built (unsaved) assembly so it can't block the next run
            try:
                self._cleanup_previous_runs()
            except Exception:
                pass
            raise

    def _build_assembly(self, name, placements):
        path = os.path.join(self.outdir, name + ".SLDASM")
        self._open_parts_silently([pn for pn, _ in placements])
        asm = self.app.NewDocument(self.tpl["asm"], 0, 0, 0)
        mu = _c0(self.app, "GetMathUtility")
        for pname, (tx, ty, tz) in placements:
            # AddComponent5 puts the part's bounding-box centre at the given point,
            # so offset by that centre to put the part ORIGIN at (tx, ty, tz).
            cx, cy, cz = self.centers.get(pname, (0.0, 0.0, 0.0))
            comp = asm.AddComponent5(self.paths[pname], 0, "", False, "",
                                     (tx + cx) * MM, (ty + cy) * MM, (tz + cz) * MM)
            if comp is None:
                raise RuntimeError(f"Could not insert {pname}")
            asm.ClearSelection2(True)
            comp.Select4(False, self._null(), False)
            try:
                _c0(asm, "UnfixComponent")
            except Exception:
                pass
            if not self._at(comp, tx, ty, tz):
                xf = self._make_transform(mu, comp, tx, ty, tz)
                if xf is not None:
                    placed = False
                    try:
                        placed = bool(comp.SetTransformAndSolve2(xf))
                    except Exception:
                        pass
                    if not placed:
                        try:
                            comp.Transform2 = xf
                        except Exception:
                            pass
            if not self._at(comp, tx, ty, tz):
                comp = self._reinsert(asm, comp, pname, tx, ty, tz)
            if not self._at(comp, tx, ty, tz):
                o = self._origin(comp)
                got = "unknown" if o is None else f"({o[0]:.1f}, {o[1]:.1f}, {o[2]:.1f})"
                print(f"  WARNING: {pname} origin should be ({tx:.1f}, {ty:.1f}, {tz:.1f}) mm, is {got}")
            asm.ClearSelection2(True)
            comp.Select4(False, self._null(), False)
            _c0(asm, "FixComponent")
        asm.ClearSelection2(True)
        _c0(asm, "EditRebuild3")
        try:
            asm.ShowNamedView2("*Isometric", 7)
            _c0(asm, "ViewZoomtofit2")
        except Exception:
            pass
        try:
            box = asm.GetBox(0)
            print(f"  {name} bounding box (mm): x {box[0] / MM:.0f}..{box[3] / MM:.0f}, "
                  f"y {box[1] / MM:.0f}..{box[4] / MM:.0f}, z {box[2] / MM:.0f}..{box[5] / MM:.0f}")
        except Exception:
            pass
        self._save(asm, path)
        print(f"  assembly {name}")
        return path

    # ---- drawing ---------------------------------------------------------------
    def build_drawing(self, asm_min, asm_max, scale=5, first_angle=True):
        path = os.path.join(self.outdir, "hydraulic_jack_drawing.SLDDRW")
        w, h = 0.841, 0.594                       # A1 landscape
        drw = self.app.NewDocument(self.tpl["drw"], 12, w, h)
        try:
            _c0(drw, "GetCurrentSheet").SetProperties2(12, 12, 1, scale, first_angle, w, h, True)
        except Exception:
            pass
        views = []

        def view(asm_path, name, x, y, sc, label):
            v = drw.CreateDrawViewFromModelView3(asm_path, name, x, y, 0)
            if v is None:
                print(f"  could not create view {name}")
                return None
            try:
                v.ScaleDecimal = 1.0 / sc
            except Exception:
                pass
            try:
                v.SetDisplayMode3(False, 2, False, True)       # hidden lines removed
            except Exception:
                pass
            try:
                note = drw.InsertNote(label)
                _c0(note, "GetAnnotation").SetPosition2(x - 0.17, y + 0.10, 0)
            except Exception:
                pass
            views.append(v)
            return v

        # First-angle (ISO): plan view BELOW the elevation
        top_y = 0.33 if first_angle else 0.50
        side_y = 0.46 if first_angle else 0.33
        v_side = view(asm_min, "*Front", 0.24, side_y, scale, "SIDE VIEW - LOWEST POSITION")
        view(asm_min, "*Top", 0.24, top_y, scale, "TOP VIEW - LOWEST POSITION")
        view(asm_max, "*Front", 0.24, 0.17, scale, "SIDE VIEW - HIGHEST POSITION")
        view(asm_min, "*Isometric", 0.63, 0.44, scale * 2, "ISOMETRIC")
        _c0(drw, "EditRebuild3")

        if v_side is not None:   # BOM + balloons (optional; skipped quietly if the API differs)
            try:
                bom_tpl = os.path.join(_c0(self.app, "GetExecutablePath"), "lang", "english", "bom-standard.sldbomtbt")
                v_side.InsertBomTable4(True, 0.83, 0.58, 2, 1, v_side.ReferencedConfiguration,
                                       bom_tpl if os.path.exists(bom_tpl) else "", False, 1, False)
            except Exception as ex:
                print(f"  BOM not inserted ({ex}); add it via Insert > Tables > Bill of Materials")
            try:
                drw.ClearSelection2(True)
                drw.Extension.SelectByID2(_c0(v_side, "GetName2"), "DRAWINGVIEW", 0, 0, 0, False, 0,
                                          self._null(), 0)
                drw.AutoBalloon5(_c0(drw, "CreateAutoBalloonOptions"))
            except Exception:
                print("  balloons not inserted; use Insert > Annotations > Auto Balloon")
        self._save(drw, path)
        try:
            self._save(drw, path.replace(".SLDDRW", ".PDF"))
        except Exception:
            pass
        print(f"  drawing {path}")
        return path

    def run(self):
        st, mv_min, pl_min, _ = assembly_layout(THETA_MIN, "")
        _, mv_max, pl_max, _ = assembly_layout(THETA_MAX, "_max")
        # Parts are built as normal (visible) documents and closed after saving.
        # Building them hidden left the previous part as the active document,
        # so the 2nd part's sketch/extrude went wrong ("Extrusion failed").
        self._cleanup_previous_runs()
        for p in st + mv_min + mv_max:
            self.build_part(p)
        a_min = self.build_assembly("hydraulic_jack_lowest", pl_min)
        a_max = self.build_assembly("hydraulic_jack_highest", pl_max)
        self.build_drawing(a_min, a_max)


# =============================================================================
# 9. MAIN
# =============================================================================
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dry-run", action="store_true", help="no SolidWorks: print checks and save a preview PNG")
    ap.add_argument("--out", default=None, help="output folder (default: new timestamped folder)")
    args = ap.parse_args()

    outdir = args.out or os.path.abspath("jack_cad_" + datetime.datetime.now().strftime("%Y%m%d_%H%M"))
    os.makedirs(outdir, exist_ok=True)
    print(run_checks())
    print()
    if args.dry_run:
        preview(os.path.join(outdir, "jack_layout_preview.png"))
        st, mv, pl, _ = assembly_layout(THETA_MIN, "")
        print(f"{len(st) + 2 * len(mv)} part files and {len(pl)} components per assembly would be created")
        return
    if sys.platform != "win32":
        sys.exit("SolidWorks automation needs Windows. Use --dry-run on other systems.")
    print(f"Building in SolidWorks -> {outdir}")
    SolidWorksBuilder(outdir).run()
    print("Done.")


if __name__ == "__main__":
    main()
