#!/usr/bin/env python3
"""
Hydraulic service jack (20.5 kN, 100-480 mm) - 2D engineering drawings as DXF.

Generates five DXF files with ezdxf (>= 1.0):
    JACK-00_assembly.dxf        side + plan view, BOM balloons, parts list
    JACK-13_frame_side_plate.dxf
    JACK-03_lift_arm.dxf        lift-arm weldment (arm plates + bell-crank plates)
    JACK-04_parallel_link.dxf
    JACK-PINS_pins_1-5.dxf

Every kinematic length, hole diameter and plate thickness comes from the
calculation report "Hydraulic_Service_Jack_corrected" (Machine Design Project II).
Values the report does not give (plate outlines, wheel axle positions, side-by-side
spacing of the plates, pump/handle layout) are layout assumptions; they are listed
in the ASSUMED dictionary and marked with * on the drawings.

Usage:
    pip install "ezdxf>=1.0" matplotlib
    python jack_drawings.py            # DXF files into ./jack_dxf
    python jack_drawings.py --png      # also render each DXF to PNG with ezdxf
    python jack_drawings.py --check    # print the clearance check over the full lift

Geometry convention (all views): mm, x forward (towards the saddle), y up from the
floor, z sideways (+z = side nearest the viewer of the side view). Origin of x is the
lift-arm pivot (pin 2). First-angle projection (plan view placed below the side view).
"""
import argparse
import math
import os

import ezdxf
from ezdxf.enums import TextEntityAlignment

# =============================================================================
# 1. DATA FROM THE CALCULATION REPORT  (section numbers refer to the report)
# =============================================================================
W_KN = 20.5                      # capacity, kN
H_MIN, H_MAX = 100.0, 480.0      # saddle-top heights, mm (Ch.1)
H_CUP = 35.0                     # pin 3 -> saddle top (3.3)
BETA, GAMMA = 24.0, 65.0         # lift-arm angles below / above horizontal (3.3)
L1 = 289.404                     # pin2 - pin3 (lift arm)                 (3.3)
L2 = 129.880                     # pin2 - pin1 (bell crank)               (3.3)
HM = 182.711                     # pin 2 height above floor               (3.3)
C1 = 142.076                     # horizontal travel of the saddle        (3.3)
BELL_ANGLE = 95.0                # included angle lift arm / bell crank   (3.4)
LC = 300.0                       # closed pin-to-pin length of ram        (3.4, 13)
RAM_STROKE = 177.929             # real ram stroke                        (3.4)
RAM_EXT = 477.929                # extended ram length                    (4.2)
LINK_OFF = (44.0, -44.0)         # pin3 -> pin4 and pin2 -> pin5           (Ch.4)
# ram axial build-up (13): base eye 25 + piston 25 + stroke 178 + gland 35 + rod eye 37 = 300
RAM_BASE_EYE, RAM_PISTON, RAM_GLAND, RAM_ROD_EYE = 25.0, 25.0, 35.0, 37.0
BORE, CYL_T = 63.0, 5.0          # large cylinder (6.1): di 63, t 5 -> do 73
CYL_OD = BORE + 2 * CYL_T
ROD_D = 34.0                     # piston rod (13)
RES_ID, RES_T, RES_L = 96.0, 4.0, 240.0   # reservoir (8)
RES_OD = RES_ID + 2 * RES_T      # 104
PUMP_BORE, PUMP_T = 20.0, 3.5    # small cylinder (7): do 27
PUMP_OD = PUMP_BORE + 2 * PUMP_T
PLUNGER_D = 12.0                 # smaller piston rod (11)
PUMP_LEVER = 40.0                # l2 of handle (3.5)
HANDLE_L = 1250.0                # l1 of handle (3.5)
STEM_D = 40.0                    # saddle stem (9)
CUP_SPAN, CUP_LEN, CUP_BASE_T = 60.0, 70.0, 16.0   # cup (10): L, H, t
T_CUP_WALL = 6.0                 # cup side walls / saddle-bracket plates, b = 6 (5.2, 5.3)
T_ARM = 10.0                     # lift-arm (bell-crank) plates, a = 10 (5.2, 5.5)
T_LINK, B_LINK = 10.0, 30.0      # parallel link bar 30 x 10 (12)
T_FRAME = 8.0                    # frame side plate (5.4, Table 10)
T_FRAME_AT_PIN2 = 10.0           # min. bearing thickness at pin 2 (5.6, 2nd trial)
FRONT_WHEEL_D, CASTOR_D = 70.0, 50.0   # Table 10
SPRING_KN = "0.4-0.6 kN"

# Pins, ISO 2341 type B values exactly as listed in the report (5.2-5.6, Result table)
PINS = {
    1: dict(d=33, D=47, k=8, d2=8.0, le=10, C=4, mat="AISI 1020 HR", Sy=210, nb=1.917, nc=2.421, lr=(65, 200), F=47.712),
    2: dict(d=36, D=50, k=8, d2=8.0, le=10, C=4, mat="AISI 1020 HR", Sy=210, nb=2.073, nc=1.792, lr=(70, 200), F=70.314),
    3: dict(d=24, D=36, k=6, d2=6.3, le=9, C=4, mat="AISI 1035 HR", Sy=270, nb=2.079, nc=1.986, lr=(50, 200), F=32.633),
    4: dict(d=18, D=28, k=5, d2=5.0, le=7, C=3, mat="AISI 1045 HR", Sy=310, nb=1.788, nc=3.035, lr=(35, 180), F=18.386),
    5: dict(d=20, D=30, k=5, d2=5.0, le=8, C=4, mat="AISI 1060 HR", Sy=370, nb=2.634, nc=5.366, lr=(40, 200), F=18.386),
}
WASHER = 1.0                     # thrust washer g = 1 mm between plates (5.1)

# =============================================================================
# 2. LAYOUT ASSUMPTIONS (not in the report) - marked * on the drawings
# =============================================================================
ASSUMED = {
    "pad": "saddle pad dia 70 x 6, stem dia 40 engages 10 deep in cup base",
    "arm_profile": "lift-arm / bell-crank plate outlines (hub R30, ends R22 / R27)",
    "frame_profile": "frame side-plate outline, lower edge 10 above floor",
    "front_axle": "front wheel stub axles welded to outer face of frame, at x = 330",
    "castor": "rear castors on a cross plate, x = -445",
    "pump": "pump, lever and handle socket positions (schematic)",
    "base_pin": "ram base pin dia 33 (= pin 1), not sized in the report",
    "anchor": "spring anchor rod dia 10 at x = 200, 30 above floor",
    "stack": "side-by-side plate spacing (see Z_* constants)",
}

# Side-by-side (z) stack-up, half-width from the jack centre plane, mm.
# The report's pin offsets need: rod eye between bell-crank plates (pin 1), cup walls
# against the arm plates (pin 3), bracket plates against the link bars (pin 4), link bar
# against the frame plate (pin 5), arm plate against frame plate (pin 2).
# The link bars cannot share a slot with the arm plates (they overlap in side view), so
# they run between the arm plates and the frame plates; pin 2 therefore needs an 11 mm
# welded boss on the inside of the frame plate (see notes / chat summary).
Z_ROD_EYE = 15.0                 # rod eye 30 wide
Z_BELL = (18.0, 28.0)            # bell-crank plates (3 mm washer at pin 1 so the dia 34 rod clears)
Z_HUB = (28.0, 37.0)             # hub spacer ring, welded (part of lift-arm weldment)
Z_CUP = (30.0, 36.0)             # cup side walls, inner span 60
Z_ARM = (37.0, 47.0)             # lift-arm plates (10 thk)
Z_BRK = (41.0, 47.0)             # saddle-bracket outer plates carrying pin 4 (6 thk, in the arm slot, ahead of the arm)
Z_LINK = (48.0, 58.0)            # link bars (10 thk)
Z_FRAME = (59.0, 67.0)           # frame side plates (8 thk) -> inner gap 118 clears reservoir dia 104
Z_BOSS = (48.0, 59.0)            # welded boss at pin 2, inside face of frame
Z_WHEEL = (68.0, 93.0)           # front wheels, outboard, 25 wide*
WHEEL_W = Z_WHEEL[1] - Z_WHEEL[0]

# pin lengths (under head -> end) chosen from the stack and the report's l-range
PIN_LEN = {1: 75.0, 2: 150.0, 3: 2 * Z_ARM[1], 4: 2 * Z_LINK[1], 5: 40.0}

# frame / wheels / pump layout* (jack coordinates)
FRAME_LOW = 10.0
FRAME_REAR = -470.0
FRONT_AXLE = (330.0, FRONT_WHEEL_D / 2)
CASTOR_X = -445.0
ANCHOR = (200.0, 30.0)
PUMP_X = -418.0
PUMP_Y0, PUMP_Y1 = 100.0, 200.0
LEVER_Y = 228.0
HANDLE_ANG = 35.0                # handle rises to the rear at 35 deg (drawn shortened)
PAD_D, PAD_T = 70.0, 6.0

# =============================================================================
# 3. SMALL 2D VECTOR TOOLKIT
# =============================================================================
def vadd(a, b): return (a[0] + b[0], a[1] + b[1])
def vsub(a, b): return (a[0] - b[0], a[1] - b[1])
def vmul(a, k): return (a[0] * k, a[1] * k)
def vdot(a, b): return a[0] * b[0] + a[1] * b[1]
def vcross(a, b): return a[0] * b[1] - a[1] * b[0]
def vlen(a): return math.hypot(a[0], a[1])
def vunit(a):
    L = vlen(a)
    return (a[0] / L, a[1] / L)
def vperp(a): return (-a[1], a[0])
def polar(r, deg): return (r * math.cos(math.radians(deg)), r * math.sin(math.radians(deg)))
def vang(a): return math.degrees(math.atan2(a[1], a[0]))
def vrot(p, deg, c=(0.0, 0.0)):
    s, co = math.sin(math.radians(deg)), math.cos(math.radians(deg))
    x, y = p[0] - c[0], p[1] - c[1]
    return (c[0] + x * co - y * s, c[1] + x * s + y * co)


def tangent_point(P, C, R, side):
    """Tangent point on circle (C,R) of the tangent from external point P.
    side=+1 -> the tangent point counter-clockwise from the line C->P, -1 -> clockwise."""
    d = vsub(P, C)
    phi = vang(d)
    a = math.degrees(math.acos(R / vlen(d)))
    return vadd(C, polar(R, phi + side * a))


def fmt(v, nd=3):
    s = f"{v:.{nd}f}".rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


# =============================================================================
# 4. PROFILES (closed outlines made of lines and arcs) AND PRIMITIVES
#    primitive: ('L', p0, p1) | ('A', c, r, a0, a1)  (ccw, a0 < a1) | ('C', c, r)
# =============================================================================
class Profile:
    def __init__(self, start):
        self.start = start
        self.cur = start
        self.segs = []                        # ('L',p0,p1) | ('A',c,r,a_start,sweep)

    def line(self, p):
        if vlen(vsub(p, self.cur)) > 1e-9:
            self.segs.append(("L", self.cur, p))
        self.cur = p
        return self

    def arc(self, c, p, ccw=True):
        r = vlen(vsub(self.cur, c))
        a0, a1 = vang(vsub(self.cur, c)), vang(vsub(p, c))
        if ccw:
            sw = (a1 - a0) % 360.0
            sw = 360.0 if sw < 1e-9 else sw
        else:
            sw = -((a0 - a1) % 360.0)
            sw = -360.0 if sw > -1e-9 else sw
        self.segs.append(("A", c, r, a0, sw))
        self.cur = p
        return self

    def close(self):
        return self.line(self.start)

    def prims(self):
        out = []
        for s in self.segs:
            if s[0] == "L":
                out.append(s)
            else:
                _, c, r, a0, sw = s
                lo = a0 if sw > 0 else a0 + sw
                out.append(("A", c, r, lo, lo + abs(sw)))
        return out

    def poly(self, step=3.0):
        pts = []
        for s in self.segs:
            if s[0] == "L":
                pts.append(s[1])
            else:
                _, c, r, a0, sw = s
                n = max(2, int(abs(sw) / step) + 1)
                for i in range(n):
                    pts.append(vadd(c, polar(r, a0 + sw * i / n)))
        return pts

    def transformed(self, rot=0.0, off=(0.0, 0.0)):
        f = lambda p: vadd(vrot(p, rot), off)
        q = Profile(f(self.start))
        for s in self.segs:
            if s[0] == "L":
                q.segs.append(("L", f(s[1]), f(s[2])))
            else:
                q.segs.append(("A", f(s[1]), s[2], s[3] + rot, s[4]))
        q.cur = f(self.cur)
        return q


def rect(x0, y0, x1, y1):
    return Profile((x0, y0)).line((x1, y0)).line((x1, y1)).line((x0, y1)).close()


def circle_prof(c, r):
    p = Profile(vadd(c, (r, 0.0)))
    p.segs.append(("A", c, r, 0.0, 360.0))
    return p


def stadium(c1, r1, c2, r2):
    """Convex hull of two circles (lever / link outline)."""
    d = vsub(c2, c1)
    phi = vang(d)
    a = math.degrees(math.acos((r1 - r2) / vlen(d)))
    p1a, p1b = vadd(c1, polar(r1, phi - a)), vadd(c1, polar(r1, phi + a))
    p2a, p2b = vadd(c2, polar(r2, phi - a)), vadd(c2, polar(r2, phi + a))
    return Profile(p1a).line(p2a).arc(c2, p2b).line(p1b).arc(c1, p1a)


def prim_transform(pr, rot, off):
    f = lambda p: vadd(vrot(p, rot), off)
    if pr[0] == "L":
        return ("L", f(pr[1]), f(pr[2]))
    if pr[0] == "A":
        return ("A", f(pr[1]), pr[2], pr[3] + rot, pr[4] + rot)
    return ("C", f(pr[1]), pr[2])


# =============================================================================
# 5. KINEMATICS (report 3.3, 3.4, Ch.4)
# =============================================================================
P2 = (0.0, HM)
P5 = vadd(P2, LINK_OFF)


def kin(theta):
    """Pin positions for lift-arm angle theta (deg above horizontal)."""
    P3 = vadd(P2, polar(L1, theta))
    P1 = vadd(P2, polar(L2, theta - BELL_ANGLE))
    P4 = vadd(P3, LINK_OFF)
    return dict(P1=P1, P2=P2, P3=P3, P4=P4, P5=P5)


K_MIN, K_MAX = kin(-BETA), kin(GAMMA)
PB = (K_MIN["P1"][0] - LC, K_MIN["P1"][1])          # ram base pin, ram horizontal at lowest (3.4)


def ram_state(theta):
    P1 = kin(theta)["P1"]
    d = vsub(P1, PB)
    return vlen(d), vang(d)


# =============================================================================
# 6. PART OUTLINES
# =============================================================================
ARM_HUB_R, ARM_END_R, BELL_END_R = 30.0, 22.0, 27.0


def arm_plate_profile():
    """Lift-arm side plate in arm coordinates (u along pin2->pin3, v up). Outline is an
    assumption (report sizes only l1, holes and thickness); the lower edge near the hub is
    relieved so pin 5's split-pin end clears the plate over the whole lift."""
    C0, C3 = (0.0, 0.0), (L1, 0.0)
    q_low, q_mid = (58.0, -8.0), (110.0, -12.0)
    q_top = [(230.0, 40.0), (150.0, 85.0), (45.0, 100.0)]
    t_hub_low = tangent_point(q_low, C0, ARM_HUB_R, -1)
    t_end_low = tangent_point(q_mid, C3, ARM_END_R, +1)
    t_end_top = tangent_point(q_top[0], C3, ARM_END_R, -1)
    t_hub_top = tangent_point(q_top[-1], C0, ARM_HUB_R, +1)
    p = Profile(t_hub_low).line(q_low).line(q_mid).line(t_end_low).arc(C3, t_end_top)
    for q in q_top:
        p.line(q)
    p.line(t_hub_top).arc(C0, t_hub_low)
    return p


def bell_plate_profile():
    """Bell-crank plate in arm coordinates: pin 2 hub to pin 1, l2 at 95 deg."""
    P1l = polar(L2, -BELL_ANGLE)
    return stadium((0.0, 0.0), ARM_HUB_R, P1l, BELL_END_R)


def cup_wall_profile():
    """Cup side wall in saddle coordinates (origin pin 3)."""
    tR = tangent_point((CUP_LEN / 2, 5.0), (0, 0), ARM_END_R, -1)
    tL = (-tR[0], tR[1])
    y_top = H_CUP - PAD_T
    return (Profile((-CUP_LEN / 2, y_top)).line((CUP_LEN / 2, y_top)).line((CUP_LEN / 2, 5.0))
            .line(tR).arc((0, 0), tL, ccw=False).line((-CUP_LEN / 2, 5.0)).close())


def bracket_profile():
    """Outer saddle-bracket plate carrying pin 4 (saddle coordinates, origin pin 3).
    It sits in the arm-plate slot but always ahead of the arm: its rear edge keeps 4 mm
    from the arm's lower edge at the top position (gamma = 65) and 4 mm from the arm end."""
    P4l = LINK_OFF
    r4 = B_LINK / 2
    n_f = (math.sin(math.radians(GAMMA)), -math.cos(math.radians(GAMMA)))
    P0 = vmul(n_f, ARM_END_R)
    Po = vadd(P0, vmul(n_f, 4.0))
    y_top = H_CUP - PAD_T
    t_left = tangent_point(Po, P4l, r4, +1)
    t_right = tangent_point((50.0, y_top), P4l, r4, -1)
    return (Profile((26.0, y_top)).line((50.0, y_top)).line(t_right).arc(P4l, t_left, ccw=False)
            .line(Po).line((26.0, -8.0)).close())


def frame_profile():
    """Frame side plate outline* in jack coordinates."""
    ax = FRONT_AXLE
    r = 25.0
    return (Profile((FRAME_REAR, FRAME_LOW)).line((ax[0], FRAME_LOW)).arc(ax, (ax[0], ax[1] + r))
            .line((210.0, 60.0)).line((60.0, 215.0)).line((-45.0, 215.0)).line((-130.0, 140.0))
            .line((FRAME_REAR, 140.0)).close())


def arm_world(theta):
    return arm_plate_profile().transformed(theta, P2)


def bell_world(theta):
    return bell_plate_profile().transformed(theta, P2)


def link_world(theta):
    k = kin(theta)
    return stadium(k["P5"], B_LINK / 2, k["P4"], B_LINK / 2)


def saddle_world(theta, prof):
    return prof.transformed(0.0, kin(theta)["P3"])


# =============================================================================
# 7. HIDDEN-LINE ENGINE
# =============================================================================
def _pip(pt, poly, tol=1e-4):
    """Point strictly inside polygon (points on the boundary count as outside)."""
    x, y = pt
    inside = False
    n = len(poly)
    for i in range(n):
        a, b = poly[i], poly[(i + 1) % n]
        # boundary test
        ab = vsub(b, a)
        L2_ = vdot(ab, ab)
        if L2_ > 0:
            t = max(0.0, min(1.0, vdot(vsub(pt, a), ab) / L2_))
            if vlen(vsub(pt, vadd(a, vmul(ab, t)))) < tol:
                return False
        if (a[1] > y) != (b[1] > y):
            xi = a[0] + (y - a[1]) * (b[0] - a[0]) / (b[1] - a[1])
            if xi > x:
                inside = not inside
    return inside


def _bbox(poly):
    xs, ys = [p[0] for p in poly], [p[1] for p in poly]
    return (min(xs), min(ys), max(xs), max(ys))


def _seg_t(p0, p1, q0, q1):
    r, s = vsub(p1, p0), vsub(q1, q0)
    den = vcross(r, s)
    if abs(den) < 1e-12:
        return None
    qp = vsub(q0, p0)
    t, u = vcross(qp, s) / den, vcross(qp, r) / den
    if -1e-9 <= t <= 1 + 1e-9 and -1e-9 <= u <= 1 + 1e-9:
        return t
    return None


def _circ_seg_angles(c, r, q0, q1):
    d = vsub(q1, q0)
    f = vsub(q0, c)
    a, b, cc = vdot(d, d), 2 * vdot(f, d), vdot(f, f) - r * r
    disc = b * b - 4 * a * cc
    out = []
    if a < 1e-12 or disc < 0:
        return out
    sq = math.sqrt(disc)
    for t in ((-b - sq) / (2 * a), (-b + sq) / (2 * a)):
        if -1e-9 <= t <= 1 + 1e-9:
            out.append(vang(vsub(vadd(q0, vmul(d, t)), c)))
    return out


def clip_prim(pr, occ):
    """Split a primitive against occluder polygons -> [(piece, visible)]."""
    if pr[0] == "C":
        pr = ("A", pr[1], pr[2], 0.0, 360.0)
    if pr[0] == "L":
        p0, p1 = pr[1], pr[2]
        bb = (min(p0[0], p1[0]), min(p0[1], p1[1]), max(p0[0], p1[0]), max(p0[1], p1[1]))
    else:
        c, r = pr[1], pr[2]
        bb = (c[0] - r, c[1] - r, c[0] + r, c[1] + r)
    polys = [(poly, pb) for poly, pb in occ
             if not (pb[2] < bb[0] or pb[0] > bb[2] or pb[3] < bb[1] or pb[1] > bb[3])]
    if not polys:
        return [(pr, True)]
    if pr[0] == "L":
        ts = {0.0, 1.0}
        for poly, _ in polys:
            for i in range(len(poly)):
                t = _seg_t(p0, p1, poly[i], poly[(i + 1) % len(poly)])
                if t is not None:
                    ts.add(min(1.0, max(0.0, t)))
        ts = sorted(ts)
        at = lambda t: vadd(p0, vmul(vsub(p1, p0), t))
        pieces = []
        for t0, t1 in zip(ts, ts[1:]):
            if t1 - t0 < 1e-9:
                continue
            m = at((t0 + t1) / 2)
            vis = not any(_pip(m, poly) for poly, _ in polys)
            if pieces and pieces[-1][2] == vis:
                pieces[-1][1] = t1
            else:
                pieces.append([t0, t1, vis])
        return [(("L", at(a), at(b)), v) for a, b, v in pieces]
    # arc
    _, c, r, a0, a1 = pr
    angs = {a0, a1}
    for poly, _ in polys:
        for i in range(len(poly)):
            for a in _circ_seg_angles(c, r, poly[i], poly[(i + 1) % len(poly)]):
                while a < a0:
                    a += 360.0
                while a > a0 + 360.0:
                    a -= 360.0
                if a0 < a < a1:
                    angs.add(a)
    angs = sorted(angs)
    pieces = []
    for b0, b1 in zip(angs, angs[1:]):
        if b1 - b0 < 1e-7:
            continue
        m = vadd(c, polar(r, (b0 + b1) / 2))
        vis = not any(_pip(m, poly) for poly, _ in polys)
        if pieces and pieces[-1][2] == vis:
            pieces[-1][1] = b1
        else:
            pieces.append([b0, b1, vis])
    if len(pieces) == 1 and abs(pieces[0][1] - pieces[0][0] - 360.0) < 1e-6:
        return [(("C", c, r), pieces[0][2])]
    return [(("A", c, r, a, b), v) for a, b, v in pieces]


class Part:
    """A drawable part in one view. zf = depth of its nearest face (bigger = closer)."""
    def __init__(self, name, outline=None, zf=0.0, extra=(), holes=(), occludes=True,
                 layer="OUTLINE", centre=True):
        self.name, self.outline, self.zf = name, outline, zf
        self.extra, self.holes = list(extra), list(holes)
        self.occludes, self.layer, self.centre = occludes, layer, centre
        self.poly = outline.poly() if outline is not None else None
        self.bbox = _bbox(self.poly) if self.poly else None


def draw_parts(sh, parts, hidden=False):
    """Draw parts with hidden-line removal (painter-free exact clipping)."""
    for p in parts:
        occ = [(q.poly, q.bbox) for q in parts
               if q is not p and q.occludes and q.poly and q.zf > p.zf + 1e-6]
        prims = (p.outline.prims() if p.outline else []) + p.extra + [("C", c, r) for c, r in p.holes]
        for pr in prims:
            for piece, vis in clip_prim(pr, occ):
                if vis:
                    sh.prim(piece, p.layer)
                elif hidden:
                    sh.prim(piece, "HIDDEN")
        if p.centre:
            for c, r in p.holes:
                if not any(_pip(c, q[0]) for q in occ):
                    sh.centre_mark(c, r)


# =============================================================================
# 8. DXF SHEET WRITER (border, title block, dimensions, balloons, tables)
# =============================================================================
PAPER = {"A4": (297.0, 210.0), "A3": (420.0, 297.0), "A2": (594.0, 420.0)}
ALIGN = {
    "MC": TextEntityAlignment.MIDDLE_CENTER, "ML": TextEntityAlignment.MIDDLE_LEFT,
    "MR": TextEntityAlignment.MIDDLE_RIGHT, "BL": TextEntityAlignment.BOTTOM_LEFT,
    "BC": TextEntityAlignment.BOTTOM_CENTER, "BR": TextEntityAlignment.BOTTOM_RIGHT,
    "TL": TextEntityAlignment.TOP_LEFT, "TC": TextEntityAlignment.TOP_CENTER,
    "TR": TextEntityAlignment.TOP_RIGHT,
}
TXT = 3.5          # standard text height on paper, mm
DIMTXT = 3.0
ARROW_L, ARROW_W = 3.0, 1.0


def text_w(s, h):
    return 0.62 * h * len(s)


class Sheet:
    def __init__(self, paper, scale_den, title, number):
        self.W, self.H = PAPER[paper]
        self.paper, self.k = paper, float(scale_den)      # model mm per paper mm
        self.title, self.number = title, number
        self.o = (0.0, 0.0)                                 # current view offset
        doc = ezdxf.new("R2010", setup=True)
        doc.units = 4                                       # millimetres
        doc.header["$INSUNITS"] = 4
        doc.header["$MEASUREMENT"] = 1
        doc.header["$LTSCALE"] = self.k
        doc.header["$LWDISPLAY"] = 1
        for name, pat, desc in (("JK_HIDDEN", [4.5, 3.0, -1.5], "Hidden __ __ __"),
                                ("JK_CENTER", [20.0, 12.0, -3.0, 2.0, -3.0], "Center ____ _ ____"),
                                ("JK_PHANTOM", [23.5, 12.0, -2.5, 2.0, -2.5, 2.0, -2.5], "Phantom ____ _ _ ____")):
            if name not in doc.linetypes:
                doc.linetypes.add(name, pattern=pat, description=desc)
        if "JK" not in doc.styles:
            doc.styles.add("JK", font="arial.ttf")
        for name, col, lt, lw in (("OUTLINE", 7, "Continuous", 50), ("THIN", 7, "Continuous", 25),
                                  ("HIDDEN", 8, "JK_HIDDEN", 25), ("CENTER", 1, "JK_CENTER", 18),
                                  ("PHANTOM", 5, "JK_PHANTOM", 25), ("FRAME_PH", 8, "JK_PHANTOM", 25),
                                  ("DIM", 7, "Continuous", 18), ("TEXT", 7, "Continuous", 25),
                                  ("BALLOON", 7, "Continuous", 25), ("HATCH", 8, "Continuous", 13),
                                  ("BORDER", 7, "Continuous", 70), ("TITLE", 7, "Continuous", 35)):
            doc.layers.add(name, color=col, linetype=lt, lineweight=lw)
        self.doc, self.msp = doc, doc.modelspace()

    # ---- basic entities (all coordinates in model mm, current offset applied) ----
    def _t(self, p):
        return (p[0] + self.o[0], p[1] + self.o[1])

    def P(self, mm):                      # paper mm -> model mm
        return mm * self.k

    def line(self, a, b, layer="OUTLINE"):
        self.msp.add_line(self._t(a), self._t(b), dxfattribs={"layer": layer})

    def circle(self, c, r, layer="OUTLINE"):
        self.msp.add_circle(self._t(c), r, dxfattribs={"layer": layer})

    def arc(self, c, r, a0, a1, layer="OUTLINE"):
        self.msp.add_arc(self._t(c), r, a0 % 360.0, a1 % 360.0, dxfattribs={"layer": layer})

    def pline(self, pts, layer="OUTLINE", closed=False):
        self.msp.add_lwpolyline([self._t(p) for p in pts], format="xy", close=closed,
                                dxfattribs={"layer": layer})

    def solid(self, pts, layer="DIM"):
        self.msp.add_solid([self._t(p) for p in pts], dxfattribs={"layer": layer})

    def prim(self, pr, layer="OUTLINE"):
        if pr[0] == "L":
            self.line(pr[1], pr[2], layer)
        elif pr[0] == "A":
            if pr[4] - pr[3] >= 359.999:
                self.circle(pr[1], pr[2], layer)
            else:
                self.arc(pr[1], pr[2], pr[3], pr[4], layer)
        else:
            self.circle(pr[1], pr[2], layer)

    def profile(self, prof, layer="OUTLINE"):
        for pr in prof.prims():
            self.prim(pr, layer)

    def text(self, s, p, h=TXT, layer="TEXT", align="MC", rot=0.0):
        t = self.msp.add_text(s, height=self.P(h), rotation=rot,
                              dxfattribs={"layer": layer, "style": "JK"})
        t.set_placement(self._t(p), align=ALIGN[align])

    # ---- annotation helpers ----
    def centre_mark(self, c, r, ext=2.5, angle=0.0):
        e = r + self.P(ext)
        for a in (angle, angle + 90.0):
            d = polar(e, a)
            self.line(vsub(c, d), vadd(c, d), "CENTER")

    def centre_line(self, a, b, ext=2.5):
        u = vunit(vsub(b, a))
        self.line(vsub(a, vmul(u, self.P(ext))), vadd(b, vmul(u, self.P(ext))), "CENTER")

    def arrow(self, tip, toward_tip):
        u = vunit(toward_tip)
        n = vperp(u)
        base = vsub(tip, vmul(u, self.P(ARROW_L)))
        w = self.P(ARROW_W) / 2
        self.solid([tip, vadd(base, vmul(n, w)), vsub(base, vmul(n, w))])

    def _dim_text(self, s, mid, u, h=DIMTXT, gap=1.2):
        ang = vang(u)
        if ang > 90.001 or ang <= -89.999:
            u = vmul(u, -1)
            ang = vang(u)
        n = vperp(u)
        self.text(s, vadd(mid, vmul(n, self.P(gap + h / 2))), h, "DIM", "MC", ang)

    def dim(self, p1, p2, off, kind="a", text=None, h=DIMTXT, outside=None, tshift=0.0):
        """Linear dimension. kind 'h': off = y of dim line; 'v': off = x of dim line;
        'a': off = signed distance from the p1-p2 line (left of p1->p2 is +)."""
        if kind == "h":
            a1, a2, u = (p1[0], off), (p2[0], off), (1.0, 0.0)
        elif kind == "v":
            a1, a2, u = (off, p1[1]), (off, p2[1]), (0.0, 1.0)
        else:
            u = vunit(vsub(p2, p1))
            n = vperp(u)
            a1, a2 = vadd(p1, vmul(n, off)), vadd(p2, vmul(n, off))
        meas = abs(vdot(vsub(p2, p1), u))
        s = text if text is not None else fmt(meas)
        for p, a in ((p1, a1), (p2, a2)):
            d = vsub(a, p)
            if vlen(d) > self.P(1.0):
                e = vunit(d)
                self.line(vadd(p, vmul(e, self.P(1.0))), vadd(a, vmul(e, self.P(2.0))), "DIM")
        L = vlen(vsub(a2, a1))
        ud = vunit(vsub(a2, a1)) if L > 1e-9 else u
        need = self.P(2 * ARROW_L + text_w(s, h) + 2.0)
        if outside is None:
            outside = L < self.P(2 * ARROW_L + 2.0)
        mid = vmul(vadd(a1, a2), 0.5)
        if not outside:
            self.line(a1, a2, "DIM")
            self.arrow(a1, vsub(a1, a2))
            self.arrow(a2, vsub(a2, a1))
            if L < need:   # text beside the dimension line
                tp = vadd(a2, vmul(ud, self.P(2.0 + text_w(s, h) / 2)))
                self._dim_text(s, tp, ud, h, gap=-h / 2)
            else:
                self._dim_text(s, vadd(mid, vmul(ud, self.P(tshift))), ud, h)
        else:
            ext = self.P(ARROW_L + 4.0)
            self.line(vsub(a1, vmul(ud, ext)), vadd(a2, vmul(ud, ext)), "DIM")
            self.arrow(a1, ud)
            self.arrow(a2, vmul(ud, -1))
            tp = vadd(a2, vmul(ud, ext + self.P(1.0 + text_w(s, h) / 2)))
            self._dim_text(s, tp, ud, h, gap=-h / 2)

    def leader_note(self, tip, ang, length, s, h=DIMTXT, arrow=True, land=None):
        """Leader from tip outwards at angle ang (deg), horizontal landing, text on top."""
        q = vadd(tip, polar(self.P(length), ang))
        if arrow:
            self.arrow(tip, vsub(tip, q))
            self.line(tip, q, "DIM")
        right = math.cos(math.radians(ang)) >= 0
        wl = self.P(text_w(s, h) + 2.0) if land is None else self.P(land)
        e = vadd(q, (wl if right else -wl, 0.0))
        self.line(q, e, "DIM")
        tx = vadd(vmul(vadd(q, e), 0.5), (0.0, self.P(1.0 + h / 2)))
        self.text(s, tx, h, "DIM", "MC")

    def dia(self, c, r, ang, s, length=8.0):
        tip = vadd(c, polar(r, ang))
        self.leader_note(tip, ang, length, s)

    def angle_dim(self, c, r, a0, a1, s, h=DIMTXT):
        self.arc(c, r, a0, a1, "DIM")
        for a, sgn in ((a0, -1), (a1, +1)):
            tip = vadd(c, polar(r, a))
            tang = polar(1.0, a + 90.0 * sgn)
            self.arrow(tip, tang)
        am = (a0 + a1) / 2
        self.text(s, vadd(c, polar(r + self.P(1.5 + h), am)), h, "DIM", "MC")

    def balloon(self, anchor, pos, n, r=4.5):
        R = self.P(r)
        d = vsub(anchor, pos)
        e = vadd(pos, vmul(vunit(d), R))
        self.line(e, anchor, "BALLOON")
        self.msp.add_circle(self._t(anchor), self.P(0.6), dxfattribs={"layer": "BALLOON"})
        self.solid([vadd(anchor, (self.P(0.6), 0)), vadd(anchor, (0, self.P(0.6))),
                    vadd(anchor, (0, -self.P(0.6))), vadd(anchor, (-self.P(0.6), 0))], "BALLOON")
        self.circle(pos, R, "BALLOON")
        self.text(str(n), pos, 4.0, "BALLOON", "MC")

    def hatch_floor(self, x0, x1, y=0.0, depth=3.0, pitch=4.0):
        self.line((x0, y), (x1, y), "OUTLINE")
        d, p = self.P(depth), self.P(pitch)
        x = x0
        while x + d <= x1:
            self.line((x + d, y), (x, y - d), "HATCH")
            x += p

    # ---- sheet furniture (paper coordinates; offset ignored) ----
    def table(self, x0, y_top, cols, rows, rh=6.0, h=2.5, bold_first=True):
        """cols: list of (title, width_mm, align) ; rows: list of lists of str. Paper mm."""
        o, self.o = self.o, (0.0, 0.0)
        k = self.P
        W = sum(c[1] for c in cols)
        allrows = [[c[0] for c in cols]] + rows
        n = len(allrows)
        for i in range(n + 1):
            y = y_top - i * rh
            self.line((k(x0), k(y)), (k(x0 + W), k(y)), "TITLE" if i in (0, 1, n) else "THIN")
        x = x0
        for j, c in enumerate(cols + [("", 0, "")]):
            self.line((k(x), k(y_top)), (k(x), k(y_top - n * rh)), "TITLE" if j in (0, len(cols)) else "THIN")
            x += c[1]
        for i, row in enumerate(allrows):
            x = x0
            y = y_top - (i + 0.5) * rh
            for (title, w, al), s in zip(cols, row):
                if al == "L":
                    self.text(s, (k(x + 1.5), k(y)), h, "TEXT", "ML")
                elif al == "R":
                    self.text(s, (k(x + w - 1.5), k(y)), h, "TEXT", "MR")
                else:
                    self.text(s, (k(x + w / 2), k(y)), h, "TEXT", "MC")
                x += w
        self.o = o
        return y_top - n * rh

    def border(self, scale_txt, notes=(), material="", qty="", notes_xy=None):
        o, self.o = self.o, (0.0, 0.0)
        k = self.P
        W, H = self.W, self.H
        self.pline([(0, 0), (k(W), 0), (k(W), k(H)), (0, k(H))], "THIN", closed=True)
        self.pline([(k(20), k(10)), (k(W - 10), k(10)), (k(W - 10), k(H - 10)), (k(20), k(H - 10))],
                   "BORDER", closed=True)
        # title block 180 x 40 at bottom right
        x0, y0, x1, y1 = W - 10 - 180, 10, W - 10, 50
        self.pline([(k(x0), k(y0)), (k(x1), k(y0)), (k(x1), k(y1)), (k(x0), k(y1))], "BORDER", closed=True)
        for y in (20, 30, 40):
            self.line((k(x0), k(y)), (k(x1), k(y)), "TITLE")
        for x in (x0 + 110, x0 + 145):
            self.line((k(x), k(y0)), (k(x), k(y1)), "TITLE")
        lab = lambda s, x, y: self.text(s, (k(x), k(y)), 1.8, "TEXT", "TL")
        val = lambda s, x, y, h=3.0: self.text(s, (k(x), k(y)), h, "TEXT", "ML")
        lab("TITLE", x0 + 1, 49.5); val(self.title, x0 + 2, 44.0, min(4.0, 104.0 / (0.86 * len(self.title))))
        lab("PROJECT", x0 + 1, 39.5); val("MDP II - Hydraulic service jack 20.5 kN, 100-480 mm", x0 + 2, 34.0, 2.6)
        lab("MATERIAL", x0 + 1, 29.5); val(material, x0 + 2, 24.5, 2.6)
        lab("DRAWN / CHECKED / DATE", x0 + 1, 19.5); val("", x0 + 2, 14.5)
        lab("DWG No.", x0 + 111, 49.5); val(self.number, x0 + 112, 44.5, 3.2)
        lab("SCALE", x0 + 146, 49.5); val(scale_txt, x0 + 147, 44.5, 3.2)
        lab("SHEET", x0 + 111, 39.5); val(self.paper, x0 + 112, 34.5)
        lab("QTY", x0 + 146, 39.5); val(qty, x0 + 147, 34.5)
        lab("UNITS", x0 + 111, 29.5); val("mm", x0 + 112, 24.5)
        lab("PROJECTION", x0 + 146, 29.5)
        self._first_angle_symbol(x0 + 162, 23.0)
        lab("GENERAL TOL.", x0 + 111, 19.5); val("ISO 2768-m", x0 + 112, 14.5, 2.6)
        lab("REVISION", x0 + 146, 19.5); val("A", x0 + 147, 14.5)
        # notes block (default: above the title block)
        nx, y = notes_xy if notes_xy else (x0, 50 + 4 + 4.2 * len(notes))
        for i, s in enumerate(notes):
            self.text(s, (k(nx), k(y - 4.2 * i)), 2.5, "TEXT", "ML")
        self.o = o

    def _first_angle_symbol(self, x, y):
        k = self.P
        # truncated cone side view (left) and end view circles (right)  - ISO 128 first angle
        self.pline([(k(x - 9), k(y - 2)), (k(x - 9), k(y + 2)), (k(x - 1), k(y + 3.5)), (k(x - 1), k(y - 3.5))],
                   "TITLE", closed=True)
        self.circle((k(x + 6), k(y)), k(3.5), "TITLE")
        self.circle((k(x + 6), k(y)), k(2.0), "TITLE")
        self.line((k(x - 11), k(y)), (k(x + 11), k(y)), "CENTER")

    def save(self, path):
        self.doc.saveas(path)


# =============================================================================
# 9. ASSEMBLY DRAWING
# =============================================================================
def side_parts(theta=-BETA):
    """All parts of the side view at lift-arm angle theta (near-side instances)."""
    k = kin(theta)
    P1, P3, P4 = k["P1"], k["P3"], k["P4"]
    ram_len, ram_ang = ram_state(theta)
    parts = []
    # --- outboard items (nearest the viewer)
    parts.append(Part("front_wheel", circle_prof(FRONT_AXLE, FRONT_WHEEL_D / 2), Z_WHEEL[1],
                      holes=[(FRONT_AXLE, 8.0)], extra=[("C", FRONT_AXLE, 14.0)]))
    pins_side = [("pin2", P2, PINS[2]["D"] / 2, PINS[2]["d"] / 2, Z_FRAME[1] + PINS[2]["k"]),
                 ("basepin", PB, PINS[1]["D"] / 2, PINS[1]["d"] / 2, Z_FRAME[1] + PINS[1]["k"]),
                 ("pin5", P5, PINS[5]["D"] / 2, PINS[5]["d"] / 2, Z_FRAME[1] + 2 + PINS[5]["k"])]
    for name, c, R, r, zf in pins_side:
        parts.append(Part(name, circle_prof(c, R), zf, holes=[(c, r)]))
    parts.append(Part("anchor", circle_prof(ANCHOR, 5.0), Z_FRAME[1] + 1, centre=False,
                      extra=[], holes=[]))
    # --- link bar, pin 4 flush end
    parts.append(Part("link", link_world(theta), Z_LINK[1]))
    parts.append(Part("pin4", circle_prof(P4, PINS[4]["d"] / 2), Z_LINK[1] + 0.01, holes=[(P4, PINS[4]["d"] / 2)],
                      occludes=False))
    # --- arm slot: lift-arm plate, saddle-bracket outer plate, pin 3 flush end
    parts.append(Part("arm", arm_world(theta), Z_ARM[1]))
    parts.append(Part("bracket", saddle_world(theta, bracket_profile()), Z_BRK[1]))
    parts.append(Part("pin3", circle_prof(P3, PINS[3]["d"] / 2), Z_ARM[1] + 0.01, holes=[(P3, PINS[3]["d"] / 2)],
                      occludes=False))
    # --- cup + saddle pad
    parts.append(Part("cup_wall", saddle_world(theta, cup_wall_profile()), Z_CUP[1]))
    pad = rect(-PAD_D / 2, H_CUP - PAD_T, PAD_D / 2, H_CUP)
    parts.append(Part("pad", pad.transformed(0, P3), PAD_D / 2))
    # --- pin 1 head, bell crank
    parts.append(Part("pin1", circle_prof(P1, PINS[1]["D"] / 2), Z_BELL[1] + PINS[1]["k"], holes=[(P1, PINS[1]["d"] / 2)]))
    parts.append(Part("bell", bell_world(theta), Z_BELL[1]))
    # --- ram (rotates about the base pin)
    rot = lambda prof: prof.transformed(ram_ang, PB)
    res = rect(RAM_BASE_EYE - 2.0, -RES_OD / 2, RAM_BASE_EYE - 2.0 + RES_L, RES_OD / 2)
    parts.append(Part("reservoir", rot(res), RES_OD / 2))
    lug = (Profile((RAM_BASE_EYE - 2.0, -25.0)).line((RAM_BASE_EYE - 2.0, 25.0)).line((0.0, 25.0))
           .arc((0, 0), (0.0, -25.0)).close())
    parts.append(Part("base_lug", rot(lug), 20.0))
    x_gl = RES_L + RAM_BASE_EYE - 2.0               # reservoir / gland front face
    eye_c = ram_len                                  # pin 1 on the ram axis
    x_tr = eye_c - RAM_ROD_EYE                       # end of round rod, start of eye
    t_lo = tangent_point((x_tr, -ROD_D / 2), (eye_c, 0.0), 30.0, -1)
    t_hi = tangent_point((x_tr, ROD_D / 2), (eye_c, 0.0), 30.0, +1)
    eye = (Profile((x_gl, -ROD_D / 2)).line((x_tr, -ROD_D / 2)).line(t_lo).arc((eye_c, 0.0), t_hi)
           .line((x_tr, ROD_D / 2)).line((x_gl, ROD_D / 2)).close())
    parts.append(Part("rod_eye", rot(eye), Z_ROD_EYE))
    # --- pump, lever, handle (schematic*)
    parts.append(Part("pump_base", rect(-445.0, 75.0, -395.0, PUMP_Y0), 25.0))
    parts.append(Part("pump_cyl", rect(PUMP_X - PUMP_OD / 2, PUMP_Y0, PUMP_X + PUMP_OD / 2, PUMP_Y1), PUMP_OD / 2,
                      extra=[("L", (PUMP_X - PUMP_OD / 2 + 4, PUMP_Y1 - 12), (PUMP_X + PUMP_OD / 2 - 4, PUMP_Y1 - 12))]))
    parts.append(Part("plunger", rect(PUMP_X - PLUNGER_D / 2, PUMP_Y1, PUMP_X + PLUNGER_D / 2, LEVER_Y), PLUNGER_D / 2))
    O = (PUMP_X - PUMP_LEVER, LEVER_Y)
    parts.append(Part("post", rect(O[0] - 6, PUMP_Y0, O[0] + 6, O[1]), 12.0))
    parts.append(Part("lever", stadium(O, 9.0, (PUMP_X, LEVER_Y), 7.0), 16.0,
                      holes=[(O, 4.0), ((PUMP_X, LEVER_Y), 3.0)]))
    ud = polar(1.0, 180.0 - HANDLE_ANG)
    n = vperp(ud)
    s0 = vadd(O, vmul(ud, 12.0))
    s1 = vadd(O, vmul(ud, 110.0))
    sock = (Profile(vadd(s0, vmul(n, 15))).line(vadd(s1, vmul(n, 15))).line(vsub(s1, vmul(n, 15)))
            .line(vsub(s0, vmul(n, 15))).close())
    parts.append(Part("socket", sock, 15.0))
    h1 = vadd(O, vmul(ud, 300.0))
    hand = (Profile(vadd(s1, vmul(n, 12.5))).line(vadd(h1, vmul(n, 12.5))).line(vsub(h1, vmul(n, 12.5)))
            .line(vsub(s1, vmul(n, 12.5))).close())
    parts.append(Part("handle", hand, 12.5))
    # --- rear cross plate + castor
    parts.append(Part("cross_plate", rect(FRAME_REAR, 65.0, -395.0, 75.0), Z_FRAME[0]))
    cz = 50.0
    fork = (Profile((CASTOR_X - 15, 65.0)).line((CASTOR_X + 15, 65.0)).line((CASTOR_X + 15, 58.0))
            .line((CASTOR_X + 7, 58.0)).line((CASTOR_X + 7, 25.0)).line((CASTOR_X - 7, 25.0))
            .line((CASTOR_X - 7, 58.0)).line((CASTOR_X - 15, 58.0)).close())
    parts.append(Part("castor_wheel", circle_prof((CASTOR_X, CASTOR_D / 2), CASTOR_D / 2), cz,
                      holes=[((CASTOR_X, CASTOR_D / 2), 4.0)]))
    parts.append(Part("castor_fork", fork, cz + 1))
    return parts, dict(P1=P1, P3=P3, P4=P4, ram_len=ram_len, ram_ang=ram_ang, O=O, h1=h1, ud=ud)


def spring_points(a, b, coils=9, amp=5.0):
    d = vsub(b, a)
    L = vlen(d)
    u, n = vunit(d), vperp(vunit(d))
    pts = [a, vadd(a, vmul(u, 8.0))]
    m = coils * 2
    for i in range(1, m):
        t = 8.0 + (L - 16.0) * i / m
        pts.append(vadd(vadd(a, vmul(u, t)), vmul(n, amp if i % 2 else -amp)))
    pts += [vsub(b, vmul(u, 8.0)), b]
    return pts


def plan_parts():
    """Plan view (looking down) at the lowest position. Returns parts in (x, -z) coordinates
    so the near side (+z) is at the bottom (first-angle projection)."""
    k = K_MIN
    P1, P3, P4 = k["P1"], k["P3"], k["P4"]
    parts = []

    def box(name, x0, x1, z0, z1, ytop, both=True, **kw):
        for s in ((1, -1) if both else (1,)):
            za, zb = sorted((s * z0, s * z1))
            parts.append(Part(name, rect(x0, -zb, x1, -za), ytop, **kw))

    xs = lambda prof: (min(p[0] for p in prof.poly()), max(p[0] for p in prof.poly()))
    ys = lambda prof: max(p[1] for p in prof.poly())
    fp = frame_profile()
    box("frame", FRAME_REAR, FRONT_AXLE[0] + 25.0, *Z_FRAME, 215.0)
    box("boss", -30.0, 30.0, *Z_BOSS, HM + 30.0)
    a = arm_world(-BETA); box("arm", *xs(a), *Z_ARM, ys(a))
    b = bell_world(-BETA); box("bell", *xs(b), *Z_BELL, ys(b))
    box("hub", -30.0, 30.0, *Z_HUB, HM + 30.0)
    l = link_world(-BETA); box("link", *xs(l), *Z_LINK, ys(l))
    br = saddle_world(-BETA, bracket_profile()); box("bracket", *xs(br), *Z_BRK, ys(br))
    box("cup_wall", P3[0] - CUP_LEN / 2, P3[0] + CUP_LEN / 2, *Z_CUP, P3[1] + H_CUP - PAD_T)
    box("cup_base", P3[0] - CUP_LEN / 2, P3[0] + CUP_LEN / 2, 0.0, CUP_SPAN / 2, P3[1] + H_CUP - PAD_T)
    parts.append(Part("pad", circle_prof((P3[0], 0.0), PAD_D / 2), P3[1] + H_CUP, holes=[((P3[0], 0.0), 0.01)]))
    box("wheel", FRONT_AXLE[0] - FRONT_WHEEL_D / 2, FRONT_AXLE[0] + FRONT_WHEEL_D / 2, *Z_WHEEL, FRONT_WHEEL_D)
    box("stub", FRONT_AXLE[0] - 8, FRONT_AXLE[0] + 8, Z_FRAME[1], Z_WHEEL[1] + 6, FRONT_AXLE[1] + 8)
    # pins: (name, x, half-dia, z_far_end, z_head_face, head D/2, head k, y_top)
    p2 = PINS[2]
    box("pin2", -p2["d"] / 2, p2["d"] / 2, -(PIN_LEN[2] - Z_FRAME[1]), Z_FRAME[1], HM + p2["d"] / 2, both=False)
    box("pin2h", -p2["D"] / 2, p2["D"] / 2, Z_FRAME[1], Z_FRAME[1] + p2["k"], HM + p2["D"] / 2, both=False)
    p1 = PINS[1]
    box("basepin", PB[0] - p1["d"] / 2, PB[0] + p1["d"] / 2, -(150.0 - Z_FRAME[1]), Z_FRAME[1], PB[1] + p1["d"] / 2, both=False)
    box("basepinh", PB[0] - p1["D"] / 2, PB[0] + p1["D"] / 2, Z_FRAME[1], Z_FRAME[1] + p1["k"], PB[1] + p1["D"] / 2, both=False)
    box("pin1", P1[0] - p1["d"] / 2, P1[0] + p1["d"] / 2, -(PIN_LEN[1] - Z_BELL[1]), Z_BELL[1], P1[1] + p1["d"] / 2, both=False)
    box("pin1h", P1[0] - p1["D"] / 2, P1[0] + p1["D"] / 2, Z_BELL[1], Z_BELL[1] + p1["k"], P1[1] + p1["D"] / 2, both=False)
    p5 = PINS[5]
    zh = Z_FRAME[1] + 2.0
    box("pin5", P5[0] - p5["d"] / 2, P5[0] + p5["d"] / 2, zh - PIN_LEN[5], zh, P5[1] + p5["d"] / 2)
    box("pin5h", P5[0] - p5["D"] / 2, P5[0] + p5["D"] / 2, zh, zh + p5["k"], P5[1] + p5["D"] / 2)
    box("pin4", P4[0] - PINS[4]["d"] / 2, P4[0] + PINS[4]["d"] / 2, -Z_LINK[1], Z_LINK[1], P4[1] + PINS[4]["d"] / 2, both=False)
    box("anchor", ANCHOR[0] - 5, ANCHOR[0] + 5, -Z_FRAME[1] - 1, Z_FRAME[1] + 1, ANCHOR[1] + 5, both=False)
    # ram, reservoir, rod eye
    box("reservoir", PB[0] + RAM_BASE_EYE - 2, PB[0] + RAM_BASE_EYE - 2 + RES_L, 0.0, RES_OD / 2, PB[1] + RES_OD / 2)
    box("base_lug", PB[0] - 25.0, PB[0] + RAM_BASE_EYE - 2, 0.0, 20.0, PB[1] + 25.0)
    box("rod_eye", PB[0] + RAM_BASE_EYE - 2 + RES_L, P1[0] + 30.0, 0.0, Z_ROD_EYE, P1[1] + 30.0)
    # pump / handle / cross plate
    box("cross_plate", FRAME_REAR, -395.0, 0.0, Z_FRAME[0], 75.0)
    box("pump_base", -445.0, -395.0, 0.0, 25.0, PUMP_Y0)
    parts.append(Part("pump_cyl", circle_prof((PUMP_X, 0.0), PUMP_OD / 2), PUMP_Y1, holes=[((PUMP_X, 0.0), PLUNGER_D / 2)]))
    O = (PUMP_X - PUMP_LEVER, LEVER_Y)
    box("lever", O[0] - 9.0, PUMP_X + 7.0, 0.0, 10.0, LEVER_Y + 9.0)
    xh = O[0] - 300.0 * math.cos(math.radians(HANDLE_ANG))
    xs0 = O[0] - 110.0 * math.cos(math.radians(HANDLE_ANG))
    box("socket", xs0, O[0] - 10.0, 0.0, 15.0, LEVER_Y + 70.0)
    box("handle", xh, xs0, 0.0, 12.5, LEVER_Y + 200.0)
    return parts, xh


def draw_assembly(path):
    sh = Sheet("A2", 4, "HYDRAULIC JACK - GENERAL ASSEMBLY", "JACK-00")
    k = sh.P
    # ---------------- side view ----------------
    sh.o = (k(215.0), k(245.0))
    parts, info = side_parts(-BETA)
    draw_parts(sh, parts)
    P1, P3, P4 = info["P1"], info["P3"], info["P4"]
    # spring (schematic), visible pieces only
    occ = [(q.poly, q.bbox) for q in parts if q.occludes and q.zf > 3.0]
    sp = spring_points(P4, ANCHOR)
    for a, b in zip(sp, sp[1:]):
        for piece, vis in clip_prim(("L", a, b), occ):
            if vis:
                sh.prim(piece, "THIN")
    # frame plate as phantom (transparent) outline
    sh.profile(frame_profile(), "FRAME_PH")
    # max position (phantom)
    sh.profile(arm_world(GAMMA), "PHANTOM")
    sh.profile(link_world(GAMMA), "PHANTOM")
    sh.profile(saddle_world(GAMMA, cup_wall_profile()), "PHANTOM")
    sh.profile(saddle_world(GAMMA, bracket_profile()), "PHANTOM")
    sh.profile(rect(-PAD_D / 2, H_CUP - PAD_T, PAD_D / 2, H_CUP).transformed(0, K_MAX["P3"]), "PHANTOM")
    # handle break line
    h1, ud = info["h1"], info["ud"]
    n = vperp(ud)
    zz = [vadd(h1, vmul(n, 16)), vadd(vadd(h1, vmul(n, 5)), vmul(ud, 4)), vadd(vadd(h1, vmul(n, -5)), vmul(ud, -4)),
          vadd(h1, vmul(n, -16))]
    sh.pline(zz, "THIN")
    sh.text("1250 (shortened)", vadd(vadd(info["O"], vmul(ud, 200.0)), vmul(n, -30.0)), 2.5, "TEXT", "MC",
            vang(vmul(ud, -1)))
    # floor
    sh.hatch_floor(-720.0, 450.0)
    # centre lines of the mechanism (lowest position)
    sh.centre_line(P2, (P2[0] + 245.0, P2[1]))
    sh.centre_line(PB, P1)
    # --- dimensions (side view)
    sh.dim((380.0, 0.0), (P3[0] + PAD_D / 2, H_MIN), 400.0, "v", "100  (h min)")
    sh.dim((380.0, 0.0), (K_MAX["P3"][0] + PAD_D / 2, H_MAX), 440.0, "v", "480  (h max)")
    sh.dim((K_MAX["P3"][0], H_MAX), (P3[0], H_MIN), 525.0, "h", fmt(C1) + "  (C1)")
    sh.dim(PB, P1, -32.0, "h", "300  (ram closed, Lc)")
    sh.dim((FRAME_REAR, FRAME_LOW), (FRONT_AXLE[0] + FRONT_WHEEL_D / 2, FRONT_AXLE[1]), -68.0, "h")
    sh.angle_dim(P2, 110.0, -BETA, 0.0, "24° (β)")
    sh.angle_dim(P2, 230.0, 0.0, GAMMA, "65°  (γ)")
    sh.text("SIDE VIEW  (lowest position; max. position in phantom)", (-260.0, 600.0), 5.0, "TEXT", "ML")
    # --- balloons (side view): (item, anchor on a visible edge/face, balloon centre)
    B = [
        (1, (P3[0] + 22.0, H_MIN - 2.0), (290.0, 160.0)),
        (2, (P3[0] + CUP_LEN / 2 - 2.0, 85.0), (330.0, 160.0)),
        (11, vadd(FRONT_AXLE, polar(FRONT_WHEEL_D / 2 - 3, 50)), (370.0, 160.0)),
        (15, vadd(P3, (0.0, 10.5)), (230.0, 230.0)),
        (3, (120.0, 170.0), (170.0, 280.0)),
        (4, (150.0, 89.0), (110.0, 40.0)),
        (14, spring_points(P4, ANCHOR)[9], (230.0, -35.0)),
        (5, vadd(P2, polar(PINS[2]["D"] / 2 - 3, 135)), (-110.0, 290.0)),
        (6, vadd(P1, polar(PINS[1]["D"] / 2 - 3, -30)), (10.0, 28.0)),
        (8, (-82.0, P1[1] + 26.0), (-95.0, 152.0)),
        (7, (-220.0, PB[1] + RES_OD / 2 - 6), (-250.0, 200.0)),
        (13, (-300.0, 140.0), (-330.0, 185.0)),
        (9, (PUMP_X + 6, 160.0), (-375.0, 250.0)),
        (10, vadd(info["O"], vmul(ud, 250.0)), (-600.0, 270.0)),
        (12, (CASTOR_X - 10, 18.0), (-520.0, 40.0)),
        (18, vadd(PB, polar(PINS[1]["D"] / 2 - 3, 240)), (-395.0, 15.0)),
    ]
    for n_, a, p in B:
        sh.balloon(a, p, n_)
    # ---------------- plan view ----------------
    sh.o = (k(215.0), k(150.0))
    pparts, xh = plan_parts()
    draw_parts(sh, pparts)
    sh.centre_line((xh - 10.0, 0.0), (FRONT_AXLE[0] + 50.0, 0.0))
    sh.line((xh, 16.0), (xh, -16.0), "THIN")
    zw = Z_WHEEL[1]
    sh.dim((FRONT_AXLE[0] + 36.0, -zw), (FRONT_AXLE[0] + 36.0, zw), 410.0, "v", fmt(2 * zw))
    sh.dim((FRAME_REAR, -Z_FRAME[1]), (FRAME_REAR, Z_FRAME[1]), FRAME_REAR - 32.0, "v", fmt(2 * Z_FRAME[1]),
           tshift=10.0)
    sh.dim((-300.0, -Z_FRAME[0]), (-300.0, Z_FRAME[0]), -300.0, "v", fmt(2 * Z_FRAME[0]),
           tshift=7.0)
    sh.text("PLAN VIEW  (lowest position)", (-260.0, -150.0), 5.0, "TEXT", "ML")
    PB2 = [
        (13, (-200.0, Z_FRAME[1] - 3.0), (-200.0, 120.0)),
        (17, (P5[0], Z_FRAME[1] + 5.0), (20.0, 120.0)),
        (4, (180.0, Z_LINK[1] - 3.0), (190.0, 120.0)),
        (3, (120.0, -(Z_ARM[0] + 3)), (120.0, -120.0)),
        (16, (P4[0], -30.0), (300.0, -120.0)),
    ]
    for n_, a, p in PB2:
        sh.balloon(a, p, n_)
    # ---------------- parts list ----------------
    sh.o = (0.0, 0.0)
    bom = [
        ["18", "Ram base pin Ø33 x 150*", "AISI 1020 HR", "1"],
        ["17", "Pin 5 Ø20 x 40 (ISO 2341-B)", "AISI 1060 HR", "2"],
        ["16", "Pin 4 Ø18 x 116, flush ends", "AISI 1045 HR", "1"],
        ["15", "Pin 3 Ø24 x 94, flush ends", "AISI 1035 HR", "1"],
        ["14", "Return spring " + SPRING_KN, "Cold drawn wire", "1"],
        ["13", "Frame side plate t8 (JACK-13)", "Steel plate", "2"],
        ["12", "Rear castor Ø50", "Steel", "2"],
        ["11", "Front wheel Ø70", "Steel", "2"],
        ["10", "Handle, l = 1250", "Steel tube", "1"],
        ["9", "Pump, bore Ø20, OD Ø27; valve 23 MPa", "AISI 1020 CD", "1"],
        ["8", "Ram: bore Ø63, OD Ø73, rod Ø34, Lc 300", "AISI 1015/1020 CD", "1"],
        ["7", "Reservoir Ø96/Ø104 x 240", "AISI 1010 HR", "1"],
        ["6", "Pin 1 Ø33 x 75 (ISO 2341-B)", "AISI 1020 HR", "1"],
        ["5", "Pin 2 Ø36 x 150 (ISO 2341-B)", "AISI 1020 HR", "1"],
        ["4", "Parallel link bar 30x10 (JACK-04)", "AISI 1035 HR", "2"],
        ["3", "Lift-arm weldment (JACK-03)", "Steel, Sy 270", "1"],
        ["2", "Cup + saddle bracket", "Ductile iron 65-45-12", "1"],
        ["1", "Saddle, stem Ø40", "AISI 1020 HR", "1"],
    ]
    cols = [("ITEM", 10, "C"), ("DESCRIPTION", 74, "L"), ("MATERIAL", 40, "L"), ("QTY", 10, "C")]
    sh.table(PAPER["A2"][0] - 10 - 134, 52 + 6 * 19 + 2, cols, bom, rh=6.0, h=2.4)
    notes = [
        "NOTES",
        "1. All lengths, hole diameters and plate thicknesses from the calculation report; * = layout assumption.",
        "2. Near-side frame plate (13) drawn as a grey phantom outline; hidden lines omitted for clarity.",
        "3. Blue phantom = lift arm, link, cup and saddle at the maximum position (h = 480).",
        "4. Stack from centre: rod eye 30 | bell-crank plate 10 | arm plate 10 | link bar 10 | frame plate 8.",
        "5. Pins 3 and 4 end flush (link bar / frame plate pass 1 mm away); thrust washers g = 1 mm (report 5.1).",
        "6. Pump, lever, handle socket and castors are schematic; handle shown shortened (l = 1250).",
    ]
    sh.border("1:4", notes, "see parts list", "1", notes_xy=(25.0, 98.0))
    sh.save(path)


# =============================================================================
# 10. DETAIL: FRAME SIDE PLATE (item 13)
# =============================================================================
def draw_frame_plate(path):
    sh = Sheet("A3", 4, "FRAME SIDE PLATE (ITEM 13)", "JACK-13")
    k = sh.P
    # elevation: origin = pin 2 axis (x) and plate lower edge (y = 0)
    sh.o = (k(160.0), k(165.0))
    dy = -FRAME_LOW
    fp = frame_profile().transformed(0.0, (0.0, dy))
    # holes: tag, centre, radius, dia text, X text, Y text, note
    yb = HM - 113.595                      # ram axis height, report 8: hm - 113.595 = 69.116
    holes = [("A", vadd(P2, (0, dy)), PINS[2]["d"] / 2, "36 H9", "0", fmt(HM - FRAME_LOW), "pin 2, boss Ø60 x 11 inside"),
             ("B", vadd(P5, (0, dy)), PINS[5]["d"] / 2, "20 H9", "44", fmt(P5[1] - FRAME_LOW), "pin 5 (pin 2 + 44, -44)"),
             ("C", vadd(PB, (0, dy)), PINS[1]["d"] / 2, "33 H9*", "-362.967", fmt(yb - FRAME_LOW), "ram base pin (Lc = 300)"),
             ("D", vadd(ANCHOR, (0, dy)), 5.0, "10*", "200*", "20*", "spring anchor rod"),
             ("E", vadd(FRONT_AXLE, (0, dy)), 8.0, "16*", "330*", "25*", "front stub axle, plug weld")]
    sh.profile(fp, "OUTLINE")
    tag_ang = {"A": 225.0, "B": 45.0, "C": 45.0, "D": 45.0, "E": 150.0}
    for tag, c, r, *_ in holes:
        sh.circle(c, r, "OUTLINE")
        sh.centre_mark(c, r)
        rr = (30.0 if tag == "A" else r) + k(4.0)
        sh.text(tag, vadd(c, polar(rr, tag_ang[tag])), 3.5, "TEXT", "MC")
    c2 = holes[0][1]
    sh.circle(c2, 30.0, "HIDDEN")          # welded boss on inner face
    sh.leader_note(vadd(vadd(FRONT_AXLE, (0, dy)), polar(25.0, 80.0)), 115.0, 8.0, "R25*")
    ytop = 215.0 + dy
    # outline dimensions
    sh.dim((FRAME_REAR, 0.0), (0.0, c2[1]), -k(10), "h", "470*")
    sh.dim((0.0, c2[1]), (FRONT_AXLE[0], holes[4][1][1]), -k(10), "h", "330*")
    xf = FRONT_AXLE[0] + 25.0
    sh.dim((FRAME_REAR, 0.0), (xf, 0.0), -k(20), "h", fmt(xf - FRAME_REAR) + "*")
    sh.dim((-130.0, 140.0 + dy), (-45.0, ytop), ytop + k(10), "h", "85*")
    sh.dim((-45.0, ytop), (60.0, ytop), ytop + k(10), "h", "105*")
    sh.dim((60.0, ytop), (210.0, 60.0 + dy), ytop + k(10), "h", "150*")
    sh.dim((-45.0, ytop), (0.0, c2[1]), ytop + k(20), "h", "45*")
    sh.dim((FRAME_REAR, 0.0), (FRAME_REAR, 140.0 + dy), FRAME_REAR - k(10), "v", "130*")
    sh.dim((xf, 0.0), (60.0, ytop), xf + k(20), "v", "205*")
    sh.dim((xf, 0.0), (210.0, 60.0 + dy), xf + k(10), "v", "50*")
    sh.text("VIEW A - OUTER FACE  (RH plate shown; LH plate mirror image)", (FRAME_REAR, ytop + k(30)), 3.5, "TEXT", "ML")
    # ---- plan (edge) view below: inner face up (first angle)
    sh.o = (k(160.0), k(120.0))
    sh.pline([(FRAME_REAR, 0.0), (xf, 0.0), (xf, T_FRAME), (FRAME_REAR, T_FRAME)], "OUTLINE", closed=True)
    bt = Z_BOSS[1] - Z_BOSS[0]
    sh.pline([(-30.0, T_FRAME), (-30.0, T_FRAME + bt), (30.0, T_FRAME + bt), (30.0, T_FRAME)], "OUTLINE")
    for tag, c, r, *_ in holes:
        x = c[0]
        top = T_FRAME + (bt if tag == "A" else 0.0)
        sh.line((x - r, 0.0), (x - r, top), "HIDDEN")
        sh.line((x + r, 0.0), (x + r, top), "HIDDEN")
        sh.line((x, -k(3)), (x, top + k(3)), "CENTER")
    sh.dim((xf, 0.0), (xf, T_FRAME), xf + k(8), "v", "8")
    sh.dim((30.0, T_FRAME), (30.0, T_FRAME + bt), 30.0 + k(14), "v", "11")
    sh.dim((-30.0, T_FRAME + bt), (30.0, T_FRAME + bt), T_FRAME + bt + k(7), "h", "Ø60")
    sh.leader_note((-30.0, T_FRAME + bt * 0.5), 150.0, 10.0, "fillet weld all round, a5")
    sh.text("VIEW B - plan, inner face up (welded boss at pin 2)", (FRAME_REAR, -k(9)), 3.5, "TEXT", "ML")
    # hole table
    sh.o = (0.0, 0.0)
    rows = [[t, "Ø" + d, x, y, note] for t, _, _, d, x, y, note in holes]
    sh.table(25, 98, [("HOLE", 13, "C"), ("SIZE", 22, "C"), ("X from pin 2", 26, "C"),
                      ("Y from edge", 24, "C"), ("FUNCTION", 58, "L")], rows, rh=6.0, h=2.4)
    notes = [
        "NOTES",
        "1. t = 8 (report 5.4). Boss Ø60 x 11 welded on inner face at pin 2:",
        "   19 mm bearing >= 10 mm required (report 5.6, 2nd trial).",
        "2. Y from plate lower edge; lower edge 10 above floor* -> pin 2 at",
        "   182.711, pin 5 at 138.711, base pin at 69.116 above floor (report).",
        "3. * = outline / assumed feature, not from the calculation report.",
    ]
    sh.border("1:4", notes, "Steel plate 8 mm (S235 or equiv.)", "2 (1 LH + 1 RH)")
    sh.save(path)


# =============================================================================
# 11. DETAIL: LIFT-ARM WELDMENT (item 3)
# =============================================================================
def draw_lift_arm(path):
    sh = Sheet("A3", 2, "LIFT-ARM WELDMENT (ITEM 3)", "JACK-03")
    k = sh.P
    sh.o = (k(75.0), k(190.0))
    arm = Part("arm", arm_plate_profile(), Z_ARM[1], holes=[((0, 0), PINS[2]["d"] / 2), ((L1, 0), PINS[3]["d"] / 2)])
    P1l = polar(L2, -BELL_ANGLE)
    bell = Part("bell", bell_plate_profile(), Z_BELL[1], holes=[((0, 0), PINS[2]["d"] / 2), (P1l, PINS[1]["d"] / 2)])
    hub = Part("hub", circle_prof((0, 0), ARM_HUB_R), Z_HUB[1] - 0.001, occludes=False, centre=False)
    draw_parts(sh, [arm, bell, hub], hidden=True)
    sh.centre_line((0, 0), (L1, 0))
    sh.centre_line((0, 0), P1l)
    # dimensions
    sh.dim((0, 0), (L1, 0), 135.0, "h", fmt(L1) + "  (l1)")
    sh.dim((0, 0), P1l, -38.0, "a", "129.880  (l2)")
    sh.angle_dim((0, 0), 62.0, -BELL_ANGLE, 0.0, "95°")
    sh.dia((0, 0), 18.0, 140.0, "Ø36 H9 (pin 2)", 22.0)
    sh.dia((L1, 0), 12.0, 40.0, "Ø24 H9 (pin 3)", 20.0)
    sh.dia(P1l, 16.5, -35.0, "Ø33 H9 (pin 1)", 22.0)
    sh.dia((0, 0), ARM_HUB_R, 115.0, "R30*", 14.0)
    sh.dia((L1, 0), ARM_END_R, -40.0, "R22*", 10.0)
    sh.dia(P1l, BELL_END_R, 200.0, "R27*", 8.0)
    for q, s in (((45.0, 100.0), "(45, 100)*"), ((150.0, 85.0), "(150, 85)*"), ((230.0, 40.0), "(230, 40)*"),
                 ((58.0, -8.0), "(58, -8)*"), ((110.0, -12.0), "(110, -12)*")):
        up = q[1] > 0
        sh.leader_note(q, 70.0 if up else -70.0, 7.0, s, h=2.5)
    sh.text("VIEW A - side (arm plate 3a in front, bell-crank plate 3b behind)", (-40.0, 166.0), 3.5, "TEXT", "ML")
    sh.text("profile points (u, v) from pin 2, u along l1", (-40.0, 154.0), 2.5, "TEXT", "ML")
    # ---- plan view (looking down on the arm, first angle below) ----
    sh.o = (k(75.0), k(80.0))
    au = [p[0] for p in arm_plate_profile().poly()]
    bu = [p[0] for p in bell_plate_profile().poly()]
    for s in (1, -1):
        for (z0, z1), (u0, u1), lay in ((Z_ARM, (min(au), max(au)), "OUTLINE"),
                                        (Z_BELL, (min(bu), max(bu)), "OUTLINE"),
                                        (Z_HUB, (-ARM_HUB_R, ARM_HUB_R), "OUTLINE")):
            sh.pline([(u0, -s * z0), (u1, -s * z0), (u1, -s * z1), (u0, -s * z1)], lay, closed=True)
    for u in (0.0, L1, P1l[0]):
        sh.line((u, -Z_ARM[1] - k(4)), (u, Z_ARM[1] + k(4)), "CENTER")
    sh.line((min(bu) - k(5), 0.0), (max(au) + k(5), 0.0), "CENTER")
    xr = max(au) + k(8)
    sh.dim((max(au), -Z_ARM[1]), (max(au), Z_ARM[1]), xr + k(18), "v", fmt(2 * Z_ARM[1]))
    sh.dim((max(au), -Z_ARM[0]), (max(au), Z_ARM[0]), xr + k(8), "v", fmt(2 * Z_ARM[0]))
    sh.dim((max(au), Z_ARM[0]), (max(au), Z_ARM[1]), xr, "v", "10", outside=True)
    xl = min(bu) - k(8)
    sh.dim((min(bu), -Z_BELL[1]), (min(bu), Z_BELL[1]), xl - k(10), "v", fmt(2 * Z_BELL[1]))
    sh.dim((min(bu), -Z_BELL[0]), (min(bu), Z_BELL[0]), xl, "v", fmt(2 * Z_BELL[0]))
    sh.dim((-ARM_HUB_R, Z_HUB[0]), (-ARM_HUB_R, Z_HUB[1]), -ARM_HUB_R - k(4) - 20.0, "v", "9", outside=True)
    sh.text("VIEW B - plan", (-40.0, -62.0), 3.5, "TEXT", "ML")
    # parts table
    sh.o = (0.0, 0.0)
    rows = [["3a", "Arm side plate t10, l1 = 289.404", "Steel, Sy 270", "2"],
            ["3b", "Bell-crank plate t10, l2 = 129.880", "Steel, Sy 270", "2"],
            ["3c", "Hub spacer ring Ø60/Ø36 x 9", "Steel", "2"]]
    cols = [("ITEM", 10, "C"), ("DESCRIPTION", 66, "L"), ("MATERIAL", 28, "L"), ("QTY", 9, "C")]
    sh.table(278.0, 246.0, cols, rows, rh=6.0, h=2.4)
    notes = [
        "NOTES",
        "1. l1, l2, 95°, holes, t = 10 from report (3.3, 3.4, Ch.5).",
        "2. Line-bore pin 2 after welding; weld 3c all round a5.",
        "3. 3b plates 36 apart so rod Ø34 clears; 3 mm washers",
        "   each side of the 30 mm rod eye.",
        "4. Lower-edge relief near hub clears pin 5 over the lift.",
        "5. Outline* indicative: arm bending not sized in report.",
    ]
    sh.border("1:2", notes, "Steel plate 10 mm, Sy >= 270 MPa", "1", notes_xy=(278.0, 278.0))
    sh.save(path)


# =============================================================================
# 12. DETAIL: PARALLEL LINK BAR (item 4)
# =============================================================================
def draw_link(path):
    sh = Sheet("A3", 1, "PARALLEL LINK BAR (ITEM 4)", "JACK-04")
    k = sh.P
    sh.o = (k(50.0), k(205.0))
    r = B_LINK / 2
    sh.profile(stadium((0, 0), r, (L1, 0), r), "OUTLINE")
    for c, rr in (((0, 0), PINS[5]["d"] / 2), ((L1, 0), PINS[4]["d"] / 2)):
        sh.circle(c, rr)
        sh.centre_mark(c, rr)
    sh.centre_line((0, 0), (L1, 0), 6.0)
    sh.dim((0, 0), (L1, 0), 40.0, "h", fmt(L1) + "  (= l1)")
    sh.dim((-r, 0), (L1 + r, 0), 55.0, "h", fmt(L1 + B_LINK))
    sh.dim((L1 + r, -r), (L1 + r, r), L1 + r + 14.0, "v", "30")
    sh.dia((0, 0), PINS[5]["d"] / 2, -60.0, "Ø20 H9 (pin 5)", 22.0)
    sh.dia((L1, 0), PINS[4]["d"] / 2, -120.0, "Ø18 H9 (pin 4)", 22.0)
    sh.dia((0, 0), r, 135.0, "R15", 10.0)
    sh.dia((L1, 0), r, 45.0, "R15", 10.0)
    sh.text("VIEW A", (-r, 75.0), 3.5, "TEXT", "ML")
    # edge view
    sh.o = (k(50.0), k(150.0))
    sh.pline([(-r, 0), (L1 + r, 0), (L1 + r, T_LINK), (-r, T_LINK)], "OUTLINE", closed=True)
    for u, rr in ((0.0, PINS[5]["d"] / 2), (L1, PINS[4]["d"] / 2)):
        sh.line((u - rr, 0), (u - rr, T_LINK), "HIDDEN")
        sh.line((u + rr, 0), (u + rr, T_LINK), "HIDDEN")
        sh.line((u, -6), (u, T_LINK + 6), "CENTER")
    sh.dim((L1 + r, 0), (L1 + r, T_LINK), L1 + r + 14.0, "v", "10")
    sh.text("VIEW B (edge)", (-r, -14.0), 3.5, "TEXT", "ML")
    # report check values
    sh.o = (0.0, 0.0)
    rows = [["Material", "AISI 1035 HR, Sy = 270 MPa"], ["Section", "30 x 10 (b x h), length l = 289.404"],
            ["Design force / bar", "11 032 N (compression, report 12)"],
            ["Johnson buckling", "Pcr = 54.10 kN, n = 4.90"], ["Net section at eye", "91.93 MPa, n = 2.94"],
            ["Pin bearing", "61.29 MPa, n = 4.41"], ["Floor clearance", "6 mm at lowest position"]]
    sh.table(50, 120, [("ITEM", 40, "L"), ("VALUE (report Ch.12)", 90, "L")], rows, rh=6.0, h=2.5)
    notes = ["NOTES", "1. Two bars, one each side, between lift-arm plates and frame plates.",
             "2. Hole centres = l1 so the linkage stays a parallelogram (saddle level).",
             "3. Deburr; break all edges 0.5."]
    sh.border("1:1", notes, "AISI 1035 hot rolled, 30 x 10 flat", "2")
    sh.save(path)


# =============================================================================
# 13. DETAIL: PINS 1-5
# =============================================================================
def draw_pin(sh, n, at):
    p = PINS[n]
    d, D, kk, d2, le, C = p["d"], p["D"], p["k"], p["d2"], p["le"], p["C"]
    l = PIN_LEN[n]
    headed = n in (1, 2, 5)
    sh.o = at
    r, R = d / 2, D / 2
    c = min(C, r / 3)
    if headed:
        sh.pline([(-kk, -R), (0, -R), (0, R), (-kk, R)], "OUTLINE", closed=True)
        sh.pline([(0, r), (l - c, r), (l, r - c), (l, -r + c), (l - c, -r), (0, -r)], "OUTLINE")
        sh.line((l - c, r), (l - c, -r), "THIN")
        hx = l - le
        sh.circle((hx, 0), d2 / 2)
        sh.centre_mark((hx, 0), d2 / 2, 1.5)
        sh.line((-kk - 4, 0), (l + 4, 0), "CENTER")
        sh.dim((0, R), (l, r), R + 15.0, "h", fmt(l))
        sh.dim((-kk, R), (0, R), R + 6.0, "h", fmt(kk), outside=True)
        sh.dim((hx, -r), (l, -r), -r - 7.0, "h", fmt(le))
        sh.dim((-kk, -R), (-kk, R), -kk - 8.0, "v", "Ø" + fmt(D))
        sh.dim((l, -r), (l, r), l + 9.0, "v", "Ø" + fmt(d) + " f8")
        sh.dia((hx, 0), d2 / 2, -115.0, "Ø" + fmt(d2) + " split-pin hole", (R + 10.0) / math.sin(math.radians(65.0)))
        sh.leader_note((l - c / 2, -r + c / 2), -60.0, 5.0, f"C{fmt(C)}", h=2.5)
    else:
        sh.pline([(c, r), (l - c, r), (l, r - c), (l, -r + c), (l - c, -r), (c, -r), (0, -r + c), (0, r - c)],
                 "OUTLINE", closed=True)
        sh.line((c, r), (c, -r), "THIN")
        sh.line((l - c, r), (l - c, -r), "THIN")
        sh.line((-4, 0), (l + 4, 0), "CENTER")
        sh.dim((0, r), (l, r), r + 9.0, "h", fmt(l))
        sh.dim((l, -r), (l, r), l + 9.0, "v", "Ø" + fmt(d) + " f8")
        sh.leader_note((l - c / 2, -r + c / 2), -60.0, 5.0, f"C{fmt(c)}", h=2.5)
    title = {1: "PIN 1  ram rod eye / bell crank", 2: "PIN 2  lift-arm pivot",
             3: "PIN 3  lift arm / cup (flush)", 4: "PIN 4  bracket / link bars (flush)",
             5: "PIN 5  link bar / frame (2 off)"}[n]
    sh.text(title, (-(kk if headed else 0), (R + 26.0) if headed else (r + 20.0)), 3.5, "TEXT", "ML")


def draw_pins(path):
    sh = Sheet("A3", 1, "PINS 1 - 5", "JACK-PINS")
    k = sh.P
    draw_pin(sh, 2, (k(60.0), k(222.0)))
    draw_pin(sh, 1, (k(285.0), k(222.0)))
    draw_pin(sh, 3, (k(45.0), k(140.0)))
    draw_pin(sh, 4, (k(170.0), k(140.0)))
    draw_pin(sh, 5, (k(330.0), k(140.0)))
    sh.o = (0.0, 0.0)
    rows = []
    for n in (1, 2, 3, 4, 5):
        p = PINS[n]
        rows.append([str(n), fmt(p["d"]), fmt(p["D"]) if n in (1, 2, 5) else "-", fmt(p["k"]) if n in (1, 2, 5) else "-",
                     fmt(PIN_LEN[n]), f"{p['lr'][0]}-{p['lr'][1]}", fmt(p["d2"]) if n in (1, 2, 5) else "-",
                     p["mat"], fmt(p["Sy"]), fmt(p["F"]), f"{p['nb']:.3f}", f"{p['nc']:.3f}",
                     "2" if n == 5 else "1"])
    cols = [("PIN", 9, "C"), ("d1", 10, "C"), ("D", 9, "C"), ("k", 8, "C"), ("l", 10, "C"), ("l range", 16, "C"),
            ("d2", 9, "C"), ("MATERIAL", 26, "L"), ("Sy MPa", 13, "C"), ("F kN", 14, "C"), ("nb", 13, "C"),
            ("nc", 13, "C"), ("QTY", 10, "C")]
    sh.table(25, 104, cols, rows, rh=6.0, h=2.4)
    notes = ["NOTES",
             "1. d1, D, k, d2, l1 (=hole-to-end), C and materials from report Ch.5 (ISO 2341-B).",
             "2. Lengths l chosen from the plate stack within the report's l range.",
             "3. Pins 3, 4: no head - both ends flush; retain between plates (collar + spring pin).",
             "4. F = max pin force, nb / nc = report factors of safety."]
    sh.border("1:1", notes, "see table", "see table")
    sh.save(path)


# =============================================================================
# 14. CLEARANCE CHECK OVER THE WHOLE LIFT
# =============================================================================
def _poly_dist(A, B):
    for i in range(len(A)):
        for j in range(len(B)):
            if _seg_t(A[i], A[(i + 1) % len(A)], B[j], B[(j + 1) % len(B)]) is not None:
                return 0.0
    if _pip(A[0], B) or _pip(B[0], A):
        return 0.0
    def pd(p, a, b):
        ab = vsub(b, a)
        t = max(0.0, min(1.0, vdot(vsub(p, a), ab) / vdot(ab, ab)))
        return vlen(vsub(p, vadd(a, vmul(ab, t))))
    m = 1e9
    for P_, Q in ((A, B), (B, A)):
        for p in P_:
            for j in range(len(Q)):
                m = min(m, pd(p, Q[j], Q[(j + 1) % len(Q)]))
    return m


def clearance_report(step=1.0, verbose=True):
    """Minimum clearances between parts that share a z-slot (or are crossed by a pin),
    sampled over the full lift beta..gamma."""
    checks = {}
    def upd(key, val):
        checks[key] = min(checks.get(key, 1e9), val)
    th = -BETA
    while th <= GAMMA + 1e-9:
        k = kin(th)
        arm = arm_world(th).poly(4)
        brk = saddle_world(th, bracket_profile()).poly(4)
        link = link_world(th).poly(4)
        bell = bell_world(th).poly(4)
        L_, ang = ram_state(th)
        res = rect(RAM_BASE_EYE - 2.0, -RES_OD / 2, RAM_BASE_EYE - 2.0 + RES_L, RES_OD / 2).transformed(ang, PB).poly()
        upd("arm plate  vs saddle-bracket plate (same slot)", _poly_dist(arm, brk))
        upd("arm plate  vs pin 5 shank d20 (split-pin end)", _poly_dist(arm, circle_prof(P5, 10.0).poly(4)))
        upd("link bar   vs pin 2 boss d60 (same slot)", _poly_dist(link, circle_prof(P2, 30.0).poly(4)))
        upd("link bar   vs reservoir d104", _poly_dist(link, res))
        upd("arm plate  vs reservoir d104", _poly_dist(arm, res))
        upd("bell crank vs reservoir d104", _poly_dist(bell, res))
        upd("pin 4 d18  vs spring anchor rod d10", vlen(vsub(k["P4"], ANCHOR)) - 9 - 5)
        upd("link bar   vs spring anchor rod d10", _poly_dist(link, circle_prof(ANCHOR, 5.0).poly(4)))
        upd("arm plate  vs spring anchor rod d10", _poly_dist(arm, circle_prof(ANCHOR, 5.0).poly(4)))
        upd("bracket    vs spring anchor rod d10", _poly_dist(brk, circle_prof(ANCHOR, 5.0).poly(4)))
        upd("link bar   vs floor", min(p[1] for p in link))
        upd("bracket    vs floor", min(p[1] for p in brk))
        th += step
    if verbose:
        print("Minimum clearances over the lift (mm):")
        for key, v in checks.items():
            print(f"  {key:50s} {v:8.2f}")
    return checks


# =============================================================================
# 15. MAIN
# =============================================================================
def render_png(dxf_path, png_path, dpi=200):
    """Render with ezdxf's matplotlib back end (needs matplotlib)."""
    doc = ezdxf.readfile(dxf_path)
    try:
        from ezdxf.addons.drawing import matplotlib as ezmpl
        ezmpl.qsave(doc.modelspace(), png_path, bg="#FFFFFF", dpi=dpi)
    except (TypeError, AttributeError):          # older / newer ezdxf API
        import matplotlib.pyplot as plt
        from ezdxf.addons.drawing import Frontend, RenderContext
        from ezdxf.addons.drawing.matplotlib import MatplotlibBackend
        fig = plt.figure(figsize=(16.54, 11.69))
        ax = fig.add_axes([0, 0, 1, 1])
        Frontend(RenderContext(doc), MatplotlibBackend(ax)).draw_layout(doc.modelspace(), finalize=True)
        fig.savefig(png_path, dpi=dpi, facecolor="white")
        plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-o", "--out", default="jack_dxf", help="output folder")
    ap.add_argument("--png", action="store_true", help="also render PNGs with ezdxf + matplotlib")
    ap.add_argument("--check", action="store_true", help="print clearance check over the lift")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    jobs = [("JACK-00_assembly.dxf", draw_assembly), ("JACK-13_frame_side_plate.dxf", draw_frame_plate),
            ("JACK-03_lift_arm.dxf", draw_lift_arm), ("JACK-04_parallel_link.dxf", draw_link),
            ("JACK-PINS_pins_1-5.dxf", draw_pins)]
    for name, fn in jobs:
        path = os.path.join(a.out, name)
        fn(path)
        print("wrote", path)
        if a.png:
            render_png(path, path[:-4] + ".png")
            print("wrote", path[:-4] + ".png")
    if a.check:
        clearance_report()


if __name__ == "__main__":
    main()
