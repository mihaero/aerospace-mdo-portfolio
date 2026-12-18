#!/usr/bin/env python3
"""
Hydraulic service jack (20.5 kN, 100-480 mm) - engineering drawings for the
AAiT / CTBE (SMiE) Machine Design Project II submission.

Outputs (folder ./jack_output by default):
    Assembly_JACK-00.dxf                    general assembly, 800 x 600 mm sheet, 1:2
    Assembly_JACK-00_800x600_1to2.pdf       same, vector PDF at exact sheet size
    JACK-01-02_saddle_cup.dxf               item 1 saddle + item 2 cup / saddle bracket (A4, 1:2)
    JACK-03_lift_arm.dxf                    item 3 lift-arm weldment (A4, 1:2.5)
    JACK-04_parallel_link.dxf               item 4 parallel link bar (A4, 1:2)
    JACK-13_frame_side_plate.dxf            item 13 frame side plate (A4, 1:5)
    JACK-PINS_pins_1-5.dxf                  pins 1-5 (A4, 1:2)
    Part_Drawings_A4_PrintReady.pdf         the five A4 sheets, 297 x 210 mm pages (print at 100 %)
    Millimeter_Paper_Drafting_Guide.md      paper coordinates for hand-drafting JACK-00 at 1:2

Every kinematic length, hole diameter, fit, plate thickness, material and safety factor
comes from the calculation report "Hydraulic_Service_Jack_corrected". Values the report
does not give (plate outlines, wheel / castor positions, side-by-side plate spacing,
pump and handle layout) are layout assumptions, listed in ASSUMED and marked * on the
drawings.

Usage:
    pip install "ezdxf>=1.0" matplotlib
    python jack_drawings.py              # DXF + PDF + drafting guide
    python jack_drawings.py --png --qa   # also PNG previews and an automatic text-overlap check
    python jack_drawings.py --check      # clearance check over the full lift

Geometry convention: mm, x forward (towards the saddle), y up from the floor, z sideways
(+z = side nearest the viewer of the side view); x origin = lift-arm pivot (pin 2).
ISO first-angle projection. Model space is drawn 1:1; each sheet frame is drawn at the
sheet scale, and the PDF renderer maps 1 model mm to 1/scale paper mm exactly.
"""
import argparse
import math
import os

try:
    import ezdxf
    from ezdxf.enums import TextEntityAlignment
except ImportError:          # PDFs and the guide can still be produced without ezdxf
    ezdxf = None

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
HANDLE_DRAWN = 220.0             # handle drawn shortened on the assembly (true length 1250)

# =============================================================================
# 2b. SUBMISSION DETAILS (title blocks on every sheet)
# =============================================================================
INSTITUTION = "Addis Ababa University - CTBE (SMiE) | Machine Design Project II"
PROJECT = "MDP II - Hydraulic service jack 20.5 kN, 100-480 mm"
MEMBER1 = "Miheret Zelalem"
MEMBER2 = "Samuel Birhanu"
CHECKED = "Mr. Tollossa D."
DATE = "December 3, 2026"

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


def draw_parts(sh, parts, hidden=False, skip_hidden=None):
    """Draw parts with hidden-line removal (painter-free exact clipping)."""
    for p in parts:
        occ = [(q.poly, q.bbox) for q in parts
               if q is not p and q.occludes and q.poly and q.zf > p.zf + 1e-6]
        prims = (p.outline.prims() if p.outline else []) + p.extra + [("C", c, r) for c, r in p.holes]
        for pr in prims:
            for piece, vis in clip_prim(pr, occ):
                if vis:
                    sh.prim(piece, p.layer)
                elif hidden and not (skip_hidden and skip_hidden(piece)):
                    sh.prim(piece, "HIDDEN")
        if p.centre:
            for c, r in p.holes:
                if not any(_pip(c, q[0]) for q in occ):
                    sh.centre_mark(c, r)


# =============================================================================
# 8. SHEET WRITER: one recorder -> DXF (ezdxf) + vector PDF / PNG (matplotlib)
# =============================================================================
PAPER = {"A4": (297.0, 210.0), "800x600": (800.0, 600.0)}
#            layer       ACI  linetype      lineweight (1/100 mm)
LAYERS = [("OUTLINE", 7, "Continuous", 50), ("THIN", 7, "Continuous", 25),
          ("HIDDEN", 8, "JK_HIDDEN", 25), ("CENTER", 1, "JK_CENTER", 18),
          ("PHANTOM", 5, "JK_PHANTOM", 25), ("FRAME_PH", 8, "JK_PHANTOM", 25),
          ("DIM", 7, "Continuous", 18), ("TEXT", 7, "Continuous", 25),
          ("BALLOON", 7, "Continuous", 25), ("HATCH", 8, "Continuous", 13),
          ("BORDER", 7, "Continuous", 70), ("TITLE", 7, "Continuous", 35)]
LINETYPES = {"JK_HIDDEN": [3.0, -1.5],                       # paper mm, scaled by $LTSCALE
             "JK_CENTER": [12.0, -3.0, 2.0, -3.0],
             "JK_PHANTOM": [12.0, -2.5, 2.0, -2.5, 2.0, -2.5]}
ACI_RGB = {1: "#d40000", 5: "#0047e0", 7: "#000000", 8: "#7a7a7a"}
ALIGN_CODES = ("MC", "ML", "MR", "BL", "BC", "BR", "TL", "TC", "TR")
MIN_TXT = 2.5          # smallest printed text height, mm (submission requirement)
ARROW_L, ARROW_W = 3.0, 1.0


def text_w(s, h):
    """Estimated printed width of a text string (mm), per-character model of a sans font."""
    w = 0.0
    for ch in s:
        w += 0.82 if ch.isupper() else 0.70 if ch.isdigit() else 0.62 if ch.islower() else 0.35 if ch == " " else 0.45
    return w * h


class Sheet:
    def __init__(self, paper, scale_den, scale_txt, title, number, dimtxt=2.5, sheet_label=None):
        self.W, self.H = PAPER[paper]
        self.paper, self.k, self.scale_txt = paper, float(scale_den), scale_txt
        self.sheet_label = sheet_label or paper
        self.title, self.number, self.dimtxt = title, number, dimtxt
        self.o = (0.0, 0.0)                     # current view offset (model mm)
        self.rec = []                           # recorded entities (model mm)
        self.doc = self.msp = None
        if ezdxf is not None:
            doc = ezdxf.new("R2010", setup=True)
            doc.units = 4                       # millimetres
            doc.header["$INSUNITS"] = 4
            doc.header["$MEASUREMENT"] = 1
            doc.header["$LTSCALE"] = self.k
            doc.header["$LWDISPLAY"] = 1
            for name, pat in LINETYPES.items():
                if name not in doc.linetypes:
                    doc.linetypes.add(name, pattern=[sum(abs(v) for v in pat)] + pat, description=name)
            if "JK" not in doc.styles:
                doc.styles.add("JK", font="arial.ttf")
            for name, col, lt, lw in LAYERS:
                doc.layers.add(name, color=col, linetype=lt, lineweight=lw)
            self.doc, self.msp = doc, doc.modelspace()

    # ---- coordinate helpers ----
    def _t(self, p):
        return (p[0] + self.o[0], p[1] + self.o[1])

    def P(self, mm):                            # paper mm -> model mm
        return mm * self.k

    # ---- primitive entities (recorded + written to DXF) ----
    def line(self, a, b, layer="OUTLINE"):
        A, B = self._t(a), self._t(b)
        self.rec.append(("L", A, B, layer))
        if self.msp:
            self.msp.add_line(A, B, dxfattribs={"layer": layer})

    def circle(self, c, r, layer="OUTLINE"):
        C = self._t(c)
        self.rec.append(("C", C, r, layer))
        if self.msp:
            self.msp.add_circle(C, r, dxfattribs={"layer": layer})

    def arc(self, c, r, a0, a1, layer="OUTLINE"):
        C = self._t(c)
        self.rec.append(("A", C, r, a0 % 360.0, a1 % 360.0, layer))
        if self.msp:
            self.msp.add_arc(C, r, a0 % 360.0, a1 % 360.0, dxfattribs={"layer": layer})

    def pline(self, pts, layer="OUTLINE", closed=False):
        Q = [self._t(p) for p in pts]
        self.rec.append(("P", Q, closed, layer))
        if self.msp:
            self.msp.add_lwpolyline(Q, format="xy", close=closed, dxfattribs={"layer": layer})

    def solid(self, pts, layer="DIM"):
        Q = [self._t(p) for p in pts]
        self.rec.append(("S", Q, layer))
        if self.msp:
            self.msp.add_solid(Q, dxfattribs={"layer": layer})

    def text(self, s, p, h=3.5, layer="TEXT", align="MC", rot=0.0):
        h = max(h, MIN_TXT)
        P_ = self._t(p)
        self.rec.append(("T", s, P_, self.P(h), rot, align, layer))
        if self.msp:
            t = self.msp.add_text(s, height=self.P(h), rotation=rot,
                                  dxfattribs={"layer": layer, "style": "JK"})
            t.set_placement(P_, align=getattr(TextEntityAlignment, {
                "MC": "MIDDLE_CENTER", "ML": "MIDDLE_LEFT", "MR": "MIDDLE_RIGHT", "BL": "BOTTOM_LEFT",
                "BC": "BOTTOM_CENTER", "BR": "BOTTOM_RIGHT", "TL": "TOP_LEFT", "TC": "TOP_CENTER",
                "TR": "TOP_RIGHT"}[align]))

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

    # ---- annotation helpers (sizes in paper mm) ----
    def centre_mark(self, c, r, ext=2.0, angle=0.0):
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

    def _dim_text(self, s, mid, u, h, gap=1.2):
        ang = vang(u)
        if ang > 90.001 or ang <= -89.999:
            u = vmul(u, -1)
            ang = vang(u)
        n = vperp(u)
        self.text(s, vadd(mid, vmul(n, self.P(gap + h / 2))), h, "DIM", "MC", ang)

    def dim(self, p1, p2, off, kind="a", text=None, h=None, outside=None, tshift=0.0):
        """Linear dimension. kind 'h': off = y of dim line; 'v': off = x of dim line;
        'a': off = signed distance from the p1-p2 line (left of p1->p2 is +).
        tshift moves the text along the dimension line (paper mm)."""
        h = h or self.dimtxt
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

    def leader_note(self, tip, ang, length, s, h=None, arrow=True, land=None):
        """Leader from tip outwards at angle ang (deg), horizontal landing, text on top."""
        h = h or self.dimtxt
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
        self.leader_note(vadd(c, polar(r, ang)), ang, length, s)

    def angle_dim(self, c, r, a0, a1, s, h=None):
        h = h or self.dimtxt
        self.arc(c, r, a0, a1, "DIM")
        for a, sgn in ((a0, -1), (a1, +1)):
            self.arrow(vadd(c, polar(r, a)), polar(1.0, a + 90.0 * sgn))
        am = (a0 + a1) / 2
        self.text(s, vadd(c, polar(r + self.P(1.5 + h), am)), h, "DIM", "MC")

    def balloon(self, anchor, pos, n, r=5.0, h=4.0):
        R = self.P(r)
        e = vadd(pos, vmul(vunit(vsub(anchor, pos)), R))
        self.line(e, anchor, "BALLOON")
        d = self.P(0.7)
        self.solid([vadd(anchor, (d, 0)), vadd(anchor, (0, d)), vadd(anchor, (0, -d)), vadd(anchor, (-d, 0))], "BALLOON")
        self.circle(pos, R, "BALLOON")
        self.text(str(n), pos, h, "BALLOON", "MC")

    def hatch_floor(self, x0, x1, y=0.0, depth=3.0, pitch=4.0):
        self.line((x0, y), (x1, y), "OUTLINE")
        d, p = self.P(depth), self.P(pitch)
        x = x0
        while x + d <= x1:
            self.line((x + d, y), (x, y - d), "HATCH")
            x += p

    # ---- sheet furniture: paper coordinates, offset ignored ----
    def paper_text(self, s, x, y, h=2.5, align="ML", layer="TEXT"):
        o, self.o = self.o, (0.0, 0.0)
        self.text(s, (self.P(x), self.P(y)), h, layer, align)
        self.o = o

    def table(self, x0, y_top, cols, rows, rh=6.5, h=2.5):
        """cols: [(title, width_mm, 'L'|'C'|'R')]; rows: [[str]]; paper mm. Returns bottom y."""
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
                if text_w(s, h) > w - 2.0:
                    print(f"  ! table cell may overflow ({self.number}): {s!r}")
                if al == "L":
                    self.text(s, (k(x + 1.5), k(y)), h, "TEXT", "ML")
                elif al == "R":
                    self.text(s, (k(x + w - 1.5), k(y)), h, "TEXT", "MR")
                else:
                    self.text(s, (k(x + w / 2), k(y)), h, "TEXT", "MC")
                x += w
        self.o = o
        return y_top - n * rh

    def notes(self, lines, x, y_top, h=2.5, max_w=None):
        dy = 1.6 * h
        for i, s in enumerate(lines):
            if max_w and text_w(s, h) > max_w:
                print(f"  ! note line may be too long ({self.number}): {s!r}")
            self.paper_text(s, x, y_top - i * dy, h)
        return y_top - (len(lines) - 1) * dy

    def border(self, material, qty):
        """ISO frame (20 mm left, 10 mm elsewhere) and the AAiT pair-submission title block."""
        o, self.o = self.o, (0.0, 0.0)
        k = self.P
        W, H = self.W, self.H
        self.pline([(0, 0), (k(W), 0), (k(W), k(H)), (0, k(H))], "THIN", closed=True)
        self.pline([(k(20), k(10)), (k(W - 10), k(10)), (k(W - 10), k(H - 10)), (k(20), k(H - 10))],
                   "BORDER", closed=True)
        x0, x1, x2, x3 = W - 10 - 180, W - 10 - 70, W - 10 - 35, W - 10
        rows = [56.0, 47.0, 41.0, 35.0, 29.0, 23.0, 17.0, 10.0]     # row boundaries, top -> bottom
        self.pline([(k(x0), k(10)), (k(x3), k(10)), (k(x3), k(56)), (k(x0), k(56))], "BORDER", closed=True)
        for y in rows[1:-1]:
            self.line((k(x0), k(y)), (k(x3), k(y)), "TITLE")
        seg = lambda x, y0_, y1_: self.line((k(x), k(y0_)), (k(x), k(y1_)), "TITLE")
        seg(x1, 47, 56); seg(x2, 47, 56)                 # title | dwg | rev
        seg(x1, 17, 35); seg(x2, 23, 35)                 # members | scale/qty | sheet/units
        seg(x1, 10, 17); seg(x2, 10, 17)                 # material | tol | projection
        t = lambda s, x, y, h=2.5: self.text(s, (k(x + 1.5), k(y)), h, "TEXT", "ML")
        th = max(MIN_TXT, min(3.5, (x1 - x0 - 4.0) / text_w(self.title, 1.0)))
        t(self.title, x0, 51.5, th)
        t("DWG: " + self.number, x1, 51.5)
        t("Rev: A", x2, 51.5)
        t(INSTITUTION, x0, 44.0)
        t("Project: " + PROJECT, x0, 38.0)
        t("Member 1: " + MEMBER1, x0, 32.0)
        t("Scale: " + self.scale_txt, x1, 32.0)
        t("Sheet: " + self.sheet_label, x2, 32.0)
        t("Member 2: " + MEMBER2, x0, 26.0)
        t("Qty: " + qty, x1, 26.0)
        t("Units: mm", x2, 26.0)
        t("Checked by: " + CHECKED, x0, 20.0)
        t("Date: " + DATE, x1, 20.0)
        t("Material: " + material, x0, 13.5)
        t("Tol.: ISO 2768-m", x1, 13.5)
        self._first_angle_symbol(x2 + 17.5, 13.5)
        for s, w in ((self.title, x1 - x0), ("DWG: " + self.number, 35), (INSTITUTION, 180), ("Project: " + PROJECT, 180),
                     ("Member 1: " + MEMBER1, 110), ("Material: " + material, 110), ("Qty: " + qty, 35),
                     ("Date: " + DATE, 70), ("Scale: " + self.scale_txt, 35)):
            hh = th if s == self.title else 2.5
            if text_w(s, hh) > w - 2.5:
                print(f"  ! title block text may overflow ({self.number}): {s!r}")
        self.o = o

    def _first_angle_symbol(self, x, y):
        k = self.P
        self.pline([(k(x - 9), k(y - 1.6)), (k(x - 9), k(y + 1.6)), (k(x - 2), k(y + 2.8)), (k(x - 2), k(y - 2.8))],
                   "TITLE", closed=True)
        self.circle((k(x + 5), k(y)), k(2.8), "TITLE")
        self.circle((k(x + 5), k(y)), k(1.6), "TITLE")
        self.line((k(x - 11), k(y)), (k(x + 9.5), k(y)), "CENTER")

    def save_dxf(self, path):
        if self.doc is None:
            print("  (ezdxf not installed - DXF skipped:", path, ")")
            return False
        self.doc.saveas(path)
        return True


# =============================================================================
# 9. VECTOR RENDERER (matplotlib): exact paper size, 1 model mm = 1/scale paper mm
# =============================================================================
def _arc_pts(c, r, a0, a1):
    if a1 <= a0:
        a1 += 360.0
    n = max(12, int((a1 - a0) / 2.0))
    return [vadd(c, polar(r, a0 + (a1 - a0) * i / n)) for i in range(n + 1)]


def _dash(pts, pat):
    """Split a polyline into dashes following pattern pat (model mm, + dash / - gap)."""
    out, cur = [], []
    idx, rem, on = 0, abs(pat[0]), pat[0] >= 0
    for a, b in zip(pts, pts[1:]):
        L = vlen(vsub(b, a))
        t = 0.0
        while L - t > 1e-9:
            step = min(rem, L - t)
            p0 = vadd(a, vmul(vsub(b, a), t / L))
            t += step
            p1 = vadd(a, vmul(vsub(b, a), t / L))
            if on:
                if not cur:
                    cur = [p0]
                cur.append(p1)
            rem -= step
            if rem <= 1e-9:
                if on and cur:
                    out.append(cur)
                    cur = []
                idx = (idx + 1) % len(pat)
                on, rem = pat[idx] >= 0, abs(pat[idx])
    if cur:
        out.append(cur)
    return out


def render_figure(sh):
    """Build a matplotlib Figure of the sheet at its exact paper size (vector)."""
    import matplotlib
    from matplotlib.figure import Figure
    from matplotlib.collections import LineCollection
    from matplotlib.patches import Polygon
    matplotlib.rcParams["pdf.fonttype"] = 42
    matplotlib.rcParams["font.family"] = "DejaVu Sans"
    k = sh.k
    fig = Figure(figsize=(sh.W / 25.4, sh.H / 25.4))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, sh.W * k)
    ax.set_ylim(0, sh.H * k)
    ax.axis("off")
    props = {n: (ACI_RGB[c], lt, lw) for n, c, lt, lw in LAYERS}
    pt = 72.0 / 25.4
    groups = {}
    for e in sh.rec:
        col, lt, lw = props[e[-1]]
        if e[0] == "L":
            pts = [e[1], e[2]]
        elif e[0] == "C":
            pts = _arc_pts(e[1], e[2], 0.0, 360.0)
        elif e[0] == "A":
            pts = _arc_pts(e[1], e[2], e[3], e[4])
        elif e[0] == "P":
            pts = e[1] + ([e[1][0]] if e[2] else [])
        elif e[0] == "S":
            q = e[1] if len(e[1]) == 3 else [e[1][0], e[1][1], e[1][3], e[1][2]]   # DXF SOLID order
            ax.add_patch(Polygon(q, closed=True, fc=col, ec=col, lw=0.1))
            continue
        else:   # text
            s, p, hm, rot, al = e[1:6]
            ha = {"L": "left", "C": "center", "R": "right"}[al[1]]
            va = {"B": "baseline", "M": "center_baseline", "T": "top"}[al[0]]
            ax.text(p[0], p[1], s, fontsize=(hm / k) / 0.72 * pt, ha=ha, va=va, rotation=rot,
                    rotation_mode="anchor", color=col)
            continue
        pat = [v * k for v in LINETYPES.get(lt, [])]
        groups.setdefault((col, lw), []).extend(_dash(pts, pat) if pat else [pts])
    for (col, lw), segs in groups.items():
        ax.add_collection(LineCollection(segs, colors=col, linewidths=max(0.25, lw / 100.0 * pt), capstyle="round"))
    return fig


def qa_sheet(sh, fig):
    """Automatic check: overlapping texts, texts outside the inner frame / inside the title
    block area they do not belong to. Returns a list of warnings."""
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    canvas = FigureCanvasAgg(fig)
    canvas.draw()
    rend = canvas.get_renderer()
    ax = fig.axes[0]
    px_per_mm = fig.dpi / 25.4
    boxes = []
    for t in ax.texts:
        bb = t.get_window_extent(rend)
        sx, sy = 0.08 * bb.width, 0.22 * bb.height      # trim font side bearings / line gap
        x0, y0, x1, y1 = (bb.x0 + sx) / px_per_mm, (bb.y0 + sy) / px_per_mm, (bb.x1 - sx) / px_per_mm, (bb.y1 - sy) / px_per_mm
        boxes.append((t.get_text(), x0, y0, x1, y1))
    warn = []
    for i in range(len(boxes)):
        s, x0, y0, x1, y1 = boxes[i]
        if x0 < 20.0 or x1 > sh.W - 10.0 or y0 < 10.0 or y1 > sh.H - 10.0:
            warn.append(f"outside frame: {s!r}")
        for j in range(i + 1, len(boxes)):
            t, a0, b0, a1, b1 = boxes[j]
            if x0 < a1 and a0 < x1 and y0 < b1 and b0 < y1:
                warn.append(f"overlap: {s!r} <-> {t!r}")
    return warn


# =============================================================================
# 10. PART BUILDERS FOR THE ASSEMBLY VIEWS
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
    h1 = vadd(O, vmul(ud, HANDLE_DRAWN))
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
    xh = O[0] - HANDLE_DRAWN * math.cos(math.radians(HANDLE_ANG))
    xs0 = O[0] - 110.0 * math.cos(math.radians(HANDLE_ANG))
    box("socket", xs0, O[0] - 10.0, 0.0, 15.0, LEVER_Y + 70.0)
    box("handle", xh, xs0, 0.0, 12.5, LEVER_Y + 200.0)
    return parts, xh



# =============================================================================
# 11. GENERAL ASSEMBLY  JACK-00  (800 x 600 mm graph paper, 1:2)
# =============================================================================
ASM_SCALE = 2.0
SIDE_O = (355.0, 300.0)     # paper mm of the side-view origin (x = pin 2 axis, y = floor)
PLAN_O = (355.0, 150.0)     # paper mm of the plan-view origin (x = pin 2 axis, y = jack centre plane)

SIDE_BALLOONS = None        # filled by draw_assembly (used by the drafting guide)
PLAN_BALLOONS = None


def side_balloons(info):
    P1, P3, P4, ud = info["P1"], info["P3"], info["P4"], info["ud"]
    return [   # (item, anchor on a visible edge / face, balloon centre)  - model mm
        (1, (P3[0] + 22.0, H_MIN - 2.0), (290.0, 160.0)),
        (2, (P3[0] + CUP_LEN / 2 - 2.0, 85.0), (330.0, 160.0)),
        (11, vadd(FRONT_AXLE, polar(FRONT_WHEEL_D / 2 - 3, 50)), (370.0, 160.0)),
        (15, vadd(P3, (0.0, 10.5)), (190.0, 250.0)),
        (3, (130.0, 190.0), (150.0, 300.0)),
        (4, (150.0, 89.0), (110.0, 40.0)),
        (14, spring_points(P4, ANCHOR)[9], (230.0, -35.0)),
        (5, vadd(P2, polar(PINS[2]["D"] / 2 - 3, 135)), (-110.0, 290.0)),
        (6, vadd(P1, polar(PINS[1]["D"] / 2 - 3, -30)), (10.0, 28.0)),
        (8, (-82.0, P1[1] + 26.0), (-95.0, 152.0)),
        (7, (-220.0, PB[1] + RES_OD / 2 - 6), (-250.0, 200.0)),
        (13, (-300.0, 140.0), (-330.0, 185.0)),
        (9, (PUMP_X + 6, 160.0), (-375.0, 250.0)),
        (10, vadd(info["O"], vmul(ud, 180.0)), (-545.0, 250.0)),
        (12, (CASTOR_X - 10, 18.0), (-520.0, 40.0)),
        (18, vadd(PB, polar(PINS[1]["D"] / 2 - 3, 240)), (-395.0, 15.0)),
    ]


def plan_balloons():
    P4 = K_MIN["P4"]
    return [(17, (P5[0], -(Z_FRAME[1] + 4.0)), (20.0, -125.0)),     # pin 5 head, near side
            (16, (P4[0], -30.0), (300.0, -125.0))]                 # pin 4 between bracket plates


def draw_assembly():
    global SIDE_BALLOONS, PLAN_BALLOONS
    sh = Sheet("800x600", ASM_SCALE, "1:2", "HYDRAULIC JACK - GENERAL ASSEMBLY", "JACK-00",
               dimtxt=3.5, sheet_label="800x600")
    k = sh.P
    # ---------------- side view ----------------
    sh.o = (k(SIDE_O[0]), k(SIDE_O[1]))
    parts, info = side_parts(-BETA)
    draw_parts(sh, parts)
    P1, P3, P4 = info["P1"], info["P3"], info["P4"]
    occ = [(q.poly, q.bbox) for q in parts if q.occludes and q.zf > 3.0]
    sp = spring_points(P4, ANCHOR)
    for a, b in zip(sp, sp[1:]):
        for piece, vis in clip_prim(("L", a, b), occ):
            if vis:
                sh.prim(piece, "THIN")
    sh.profile(frame_profile(), "FRAME_PH")
    for prof in (arm_world(GAMMA), link_world(GAMMA), saddle_world(GAMMA, cup_wall_profile()),
                 saddle_world(GAMMA, bracket_profile()),
                 rect(-PAD_D / 2, H_CUP - PAD_T, PAD_D / 2, H_CUP).transformed(0, K_MAX["P3"])):
        sh.profile(prof, "PHANTOM")
    h1, ud = info["h1"], info["ud"]
    n = vperp(ud)
    sh.pline([vadd(h1, vmul(n, 16)), vadd(vadd(h1, vmul(n, 5)), vmul(ud, 4)),
              vadd(vadd(h1, vmul(n, -5)), vmul(ud, -4)), vadd(h1, vmul(n, -16))], "THIN")
    sh.text("handle l = 1250 (shortened)", vadd(vadd(info["O"], vmul(ud, 150.0)), vmul(n, -42.0)), 3.0,
            "TEXT", "MC", vang(vmul(ud, -1)))
    sh.hatch_floor(-650.0, 450.0)
    sh.centre_line(P2, (P2[0] + 245.0, P2[1]))
    sh.centre_line(PB, P1)
    sh.dim((380.0, 0.0), (P3[0] + PAD_D / 2, H_MIN), 400.0, "v", "100  (h min)")
    sh.dim((380.0, 0.0), (K_MAX["P3"][0] + PAD_D / 2, H_MAX), 440.0, "v", "480  (h max)")
    sh.dim((K_MAX["P3"][0], H_MAX), (P3[0], H_MIN), 525.0, "h", fmt(C1) + "  (C1)")
    sh.dim(PB, P1, -32.0, "h", "300  (ram closed, Lc)")
    sh.dim((FRAME_REAR, FRAME_LOW), (FRONT_AXLE[0] + FRONT_WHEEL_D / 2, FRONT_AXLE[1]), -68.0, "h")
    sh.angle_dim(P2, 110.0, -BETA, 0.0, "24° (β)")
    sh.angle_dim(P2, 230.0, 0.0, GAMMA, "65°  (γ)")
    sh.text("SIDE VIEW  (lowest position h = 100; blue phantom = maximum lift h = 480)", (-560.0, 555.0), 5.0,
            "TEXT", "ML")
    SIDE_BALLOONS = side_balloons(info)
    for n_, a, p in SIDE_BALLOONS:
        sh.balloon(a, p, n_)
    # ---------------- plan view ----------------
    sh.o = (k(PLAN_O[0]), k(PLAN_O[1]))
    pparts, xh = plan_parts()
    draw_parts(sh, pparts)
    sh.centre_line((xh - 10.0, 0.0), (FRONT_AXLE[0] + 50.0, 0.0))
    sh.line((xh, 16.0), (xh, -16.0), "THIN")
    zw = Z_WHEEL[1]
    sh.dim((FRONT_AXLE[0] + 36.0, -zw), (FRONT_AXLE[0] + 36.0, zw), 410.0, "v", fmt(2 * zw))
    sh.dim((FRAME_REAR, -Z_FRAME[1]), (FRAME_REAR, Z_FRAME[1]), FRAME_REAR - 32.0, "v", fmt(2 * Z_FRAME[1]),
           tshift=10.0)
    sh.dim((-300.0, -Z_FRAME[0]), (-300.0, Z_FRAME[0]), -300.0, "v", fmt(2 * Z_FRAME[0]), tshift=7.0)
    sh.text("PLAN VIEW  (lowest position)", (-560.0, -150.0), 5.0, "TEXT", "ML")
    PLAN_BALLOONS = plan_balloons()
    for n_, a, p in PLAN_BALLOONS:
        sh.balloon(a, p, n_)
    # ---------------- tables, notes, title block (paper mm) ----------------
    sh.o = (0.0, 0.0)
    data = [["Capacity W / service factor K", "20.5 kN / 1.2 (overload valve 1.5 W)"],
            ["Saddle height min / max", "100 / 480 mm  (lift 380 mm)"],
            ["Lift-arm angles beta / gamma", "24° / 65°;  bell crank 95°"],
            ["l1 / l2 / pin 2 height hm", "289.404 / 129.880 / 182.711 mm"],
            ["Ram closed length / stroke", "300 / 177.929 mm"],
            ["Max ram force F (F/W)", "47.712 kN at lowest (2.3274)"],
            ["Pump / ram bore", "Ø20 / Ø63 mm"],
            ["Working / relief pressure", "18.37 / 23 MPa"],
            ["Handle effort / length", "151.8 N / 1250 mm"],
            ["Strokes for full lift", "38.48 = 39"],
            ["Max pin forces 1/2/3 (kN)", "47.712 / 70.314 / 32.633"],
            ["Max pin forces 4/5 (kN)", "18.386 / 18.386"]]
    sh.paper_text("DESIGN DATA (calculation report)", 600.0, 584.0, 3.5)
    sh.table(600.0, 579.0, [("PARAMETER", 84.0, "L"), ("VALUE", 104.0, "L")], data, rh=7.0, h=3.0)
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
        ["2", "Cup + saddle bracket (JACK-01-02)", "Ductile iron 65-45-12", "1"],
        ["1", "Saddle, stem Ø40 (JACK-01-02)", "AISI 1020 HR", "1"],
    ]
    sh.paper_text("PARTS LIST", 600.0, 213.0, 3.5)
    sh.table(600.0, 208.0, [("ITEM", 12.0, "C"), ("DESCRIPTION", 102.0, "L"), ("MATERIAL", 62.0, "L"),
                            ("QTY", 12.0, "C")], bom, rh=7.5, h=3.0)
    notes = [
        "NOTES",
        "1. All lengths, hole diameters and plate thicknesses from the calculation report; * = layout assumption.",
        "2. Near-side frame plate (13) drawn as a grey phantom outline; hidden lines omitted for clarity.",
        "3. Blue phantom = lift arm, link, cup and saddle at the maximum position (h = 480).",
        "4. Stack from centre: rod eye 30 | bell-crank plate 10 | arm plate 10 | link bar 10 | frame plate 8.",
        "5. Pins 3 and 4 end flush (link bar / frame plate pass 1 mm away); thrust washers g = 1 mm (report 5.1).",
        "6. Pump, lever, handle socket and castors schematic; handle shown shortened. Fits: pins f8 in H9 holes.",
    ]
    sh.notes(notes, 30.0, 66.0, h=3.5, max_w=560.0)
    sh.border("see parts list", "1")
    return sh


# =============================================================================
# 12. A4 PART SHEETS
# =============================================================================
A4_NOTES_X, A4_NOTES_Y, A4_NOTES_W = 22.0, 52.0, 84.0       # bottom-left block beside the title block


def draw_saddle_cup():
    """JACK-01-02: item 1 saddle and item 2 cup / saddle bracket (A4, 1:2)."""
    sh = Sheet("A4", 2, "1:2", "SADDLE & CUP / BRACKET (ITEMS 1, 2)", "JACK-01-02")
    k = sh.P
    yt = H_CUP - PAD_T                       # 29: cup / bracket top (pin 3 origin)
    # ---------- VIEW A: item 2 elevation (from the side, origin = pin 3) ----------
    sh.o = (k(75.0), k(135.0))
    spacer = Profile((26.0, yt)).line((CUP_LEN / 2, yt)).line((CUP_LEN / 2, 5.0)).line((26.0, -4.5)).close()
    parts = [Part("bracket", bracket_profile(), Z_BRK[1], holes=[(LINK_OFF, PINS[4]["d"] / 2)]),
             Part("spacer", spacer, Z_BRK[0], centre=False),
             Part("wall", cup_wall_profile(), Z_CUP[1], holes=[((0.0, 0.0), PINS[3]["d"] / 2)]),
             Part("base", rect(-CUP_LEN / 2, yt - CUP_BASE_T, CUP_LEN / 2, yt), Z_CUP[0], centre=False),
             Part("socket", rect(-STEM_D / 2, yt - 10.0, STEM_D / 2, yt), Z_CUP[0] - 1, occludes=False, centre=False)]
    draw_parts(sh, parts, hidden=True)
    sh.line((0.0, yt - 10.0 - k(3)), (0.0, yt + k(3)), "CENTER")
    sh.dim((-CUP_LEN / 2, yt), (CUP_LEN / 2, yt), yt + k(7), "h", "70  (H)")
    sh.dim((0.0, 0.0), (26.0, yt), yt + k(13), "h", "26*")
    sh.dim((0.0, 0.0), (50.0, yt), yt + k(19), "h", "50*")
    sh.dim((0.0, 0.0), LINK_OFF, -59.0 - k(12), "h", "44")
    sh.dim(LINK_OFF, (0.0, 0.0), 59.0 + k(7), "v", "44")
    sh.dia((0.0, 0.0), PINS[3]["d"] / 2, 160.0, "Ø24 H9 (pin 3)", 12.0)
    sh.dia(LINK_OFF, PINS[4]["d"] / 2, -30.0, "Ø18 H9 (pin 4)", 8.0)
    sh.dia((0.0, 0.0), ARM_END_R, 230.0, "R22", 8.0)
    sh.dia(LINK_OFF, B_LINK / 2, -120.0, "R15", 6.0)
    sh.paper_text("VIEW A - item 2, side", 40.0, 180.0, 3.5)
    # ---------- VIEW B: item 2 seen from the rear (z across) ----------
    sh.o = (k(160.0), k(135.0))
    for s in (1, -1):
        for (z0, z1), (y0, y1) in (((0.0, CUP_SPAN / 2), (yt - CUP_BASE_T, yt)), (Z_CUP, (-ARM_END_R, yt)),
                                   ((Z_CUP[1], Z_BRK[0]), (-4.5, yt)), (Z_BRK, (LINK_OFF[1] - B_LINK / 2, yt))):
            sh.pline([(s * z0, y0), (s * z1, y0), (s * z1, y1), (s * z0, y1)], "OUTLINE", closed=True)
        for (z0, z1), yc, r in ((Z_CUP, 0.0, PINS[3]["d"] / 2), (Z_BRK, LINK_OFF[1], PINS[4]["d"] / 2)):
            for yy in (yc - r, yc + r):
                sh.line((s * z0, yy), (s * z1, yy), "HIDDEN")
    sh.pline([(-STEM_D / 2, yt), (-STEM_D / 2, yt - 10.0), (STEM_D / 2, yt - 10.0), (STEM_D / 2, yt)], "HIDDEN")
    sh.line((0.0, LINK_OFF[1] - 20.0), (0.0, yt + k(3)), "CENTER")
    sh.line((-Z_BRK[1] - k(3), 0.0), (Z_BRK[1] + k(3), 0.0), "CENTER")
    sh.line((-Z_BRK[1] - k(3), LINK_OFF[1]), (Z_BRK[1] + k(3), LINK_OFF[1]), "CENTER")
    for i, (z, s) in enumerate(((CUP_SPAN / 2, "60"), (Z_CUP[1], "72"), (Z_BRK[0], "82"),
                                (Z_BRK[1], "94"))):
        sh.dim((-z, yt), (z, yt), yt + k(7 + 6 * i), "h", s)
    sh.dim((-STEM_D / 2, yt - 10.0), (STEM_D / 2, yt - 10.0), 4.0, "h", "Ø40 H9")
    sh.dim((-Z_BRK[1], yt - 10.0), (-Z_BRK[1], yt), -Z_BRK[1] - k(7), "v", "10", outside=True)
    xr = Z_BRK[1]
    sh.dim((-Z_BRK[1], yt - CUP_BASE_T), (-Z_BRK[1], yt), -Z_BRK[1] - k(14), "v", "16", outside=True)
    sh.dim((xr, 0.0), (xr, yt), xr + k(7), "v", "29")
    sh.paper_text("VIEW B - item 2, rear", 132.0, 186.0, 3.5)
    # ---------- VIEW C: item 1 saddle (origin = pad underside, on the axis) ----------
    sh.o = (k(240.0), k(150.0))
    r = STEM_D / 2
    sh.pline([(-PAD_D / 2, 0.0), (PAD_D / 2, 0.0), (PAD_D / 2, PAD_T), (-PAD_D / 2, PAD_T)], "OUTLINE", closed=True)
    sh.pline([(-r, 0.0), (-r, -9.0), (-r + 1, -10.0), (r - 1, -10.0), (r, -9.0), (r, 0.0)], "OUTLINE")
    sh.line((-r + 1, -9.0), (r - 1, -9.0), "THIN")
    sh.line((0.0, -10.0 - k(3)), (0.0, PAD_T + k(3)), "CENTER")
    sh.dim((-PAD_D / 2, PAD_T), (PAD_D / 2, PAD_T), PAD_T + k(7), "h", "Ø70*")
    sh.dim((-r, -10.0), (r, -10.0), -10.0 - k(7), "h", "Ø40 f8")
    sh.dim((PAD_D / 2, 0.0), (PAD_D / 2, PAD_T), PAD_D / 2 + k(7), "v", "6*", outside=True)
    sh.dim((-r, -10.0), (-r, 0.0), -PAD_D / 2 - k(7), "v", "10*", outside=True)
    sh.paper_text("VIEW C - item 1 saddle", 222.0, 170.0, 3.5)
    # ---------- table + notes ----------
    sh.o = (0.0, 0.0)
    sh.table(112.0, 88.0, [("ITEM", 11.0, "C"), ("DESCRIPTION", 70.0, "L"), ("MATERIAL", 42.0, "L"),
                           ("QTY", 11.0, "C"), ("REPORT CHECK", 38.0, "L")],
             [["1", "Saddle: pad Ø70x6*, stem Ø40 x 10*", "AISI 1020 HR", "1", "secant n = 2.145"],
              ["2", "Cup + saddle bracket (casting)", "Ductile iron 65-45-12", "1", "base t16, n = 3.76"]])
    sh.notes(["NOTES",
              "1. Pin 3 Ø24 H9, pin 4 Ø18 H9 (report Ch.5).",
              "2. Cup base t16, span 60, length 70 (rep. 10).",
              "3. Socket Ø40 H9 x 10 for stem Ø40 f8.",
              "4. Pin 3 to saddle top = h cup = 35 (3.3).",
              "5. * = assumed. Cast fillets R3 unless noted.",
              "6. Hidden lines: views A and B only."], A4_NOTES_X, A4_NOTES_Y, max_w=A4_NOTES_W)
    sh.border("see table", "1 + 1")
    return sh


def draw_lift_arm():
    """JACK-03: lift-arm weldment (A4, 1:2.5). View A side + view B end view (first angle)."""
    sh = Sheet("A4", 2.5, "1:2.5", "LIFT-ARM WELDMENT (ITEM 3)", "JACK-03")
    k = sh.P
    OY = 134.0
    sh.o = (k(58.0), k(OY))
    P1l = polar(L2, -BELL_ANGLE)
    arm = Part("arm", arm_plate_profile(), Z_ARM[1], holes=[((0, 0), PINS[2]["d"] / 2), ((L1, 0), PINS[3]["d"] / 2)])
    bell = Part("bell", bell_plate_profile(), Z_BELL[1], holes=[((0, 0), PINS[2]["d"] / 2), (P1l, PINS[1]["d"] / 2)])
    hub_arc = lambda pc: pc[0] in ("A", "C") and vlen(pc[1]) < 1e-6      # bell hub = arm hub: no dashes
    draw_parts(sh, [arm, bell], hidden=True, skip_hidden=hub_arc)
    sh.centre_line((0, 0), (L1, 0))
    sh.centre_line((0, 0), P1l)
    sh.dim((0, 0), (L1, 0), 130.0, "h", fmt(L1) + "  (l1)")
    sh.dim((0, 0), P1l, -38.0, "a", "129.880  (l2)")
    sh.angle_dim((0, 0), 62.0, -BELL_ANGLE, 0.0, "95°")
    # pin 2 callout lands on the empty plate face (no outline crossed); R30 points outward
    sh.dia((0, 0), PINS[2]["d"] / 2, 35.0, "Ø36 H9 (pin 2)", 10.0)
    sh.dia((0, 0), ARM_HUB_R, 150.0, "R30*", 9.0)
    sh.dia((L1, 0), PINS[3]["d"] / 2, -110.0, "Ø24 H9 (pin 3)", 12.0)
    sh.dia(P1l, PINS[1]["d"] / 2, -20.0, "Ø33 H9 (pin 1)", 12.0)
    sh.dia((L1, 0), ARM_END_R, -60.0, "R22*", 7.0)
    sh.dia(P1l, BELL_END_R, -60.0, "R27*", 10.0)
    for q, s, a in (((45.0, 100.0), "(45, 100)*", 70.0), ((150.0, 85.0), "(150, 85)*", 70.0),
                    ((230.0, 40.0), "(230, 40)*", 70.0), ((58.0, -8.0), "(58, -8)*", -60.0),
                    ((110.0, -12.0), "(110, -12)*", -40.0)):
        sh.leader_note(q, a, 5.0 if a > 0 else (6.0 if a < -50 else 8.0), s)
    sh.paper_text("VIEW A - side (3a in front, 3b behind)", 30.0, 195.0, 3.5)
    # ---------- VIEW B: end view from the pin-2 end (placed right, first angle) ----------
    sh.o = (k(232.0), k(OY))
    av = [p[1] for p in arm_plate_profile().poly()]
    bv = [p[1] for p in bell_plate_profile().poly()]
    for s in (1, -1):
        for (z0, z1), (v0, v1) in ((Z_ARM, (min(av), max(av))), (Z_BELL, (min(bv), max(bv))),
                                   (Z_HUB, (-ARM_HUB_R, ARM_HUB_R))):
            sh.pline([(s * z0, v0), (s * z1, v0), (s * z1, v1), (s * z0, v1)], "OUTLINE", closed=True)
        for yy in (-PINS[2]["d"] / 2, PINS[2]["d"] / 2):
            sh.line((s * Z_BELL[0], yy), (s * Z_ARM[1], yy), "HIDDEN")
        for yy in (P1l[1] - PINS[1]["d"] / 2, P1l[1] + PINS[1]["d"] / 2):
            sh.line((s * Z_BELL[0], yy), (s * Z_BELL[1], yy), "HIDDEN")
    sh.line((0.0, min(bv) - k(3)), (0.0, max(av) + k(3)), "CENTER")
    for vv in (0.0, P1l[1]):
        sh.line((-Z_ARM[1] - k(3), vv), (Z_ARM[1] + k(3), vv), "CENTER")
    top, bot = max(av), min(bv)
    sh.dim((-Z_ARM[0], top), (Z_ARM[0], top), top + k(7), "h", fmt(2 * Z_ARM[0]))
    sh.dim((-Z_ARM[1], top), (Z_ARM[1], top), top + k(13), "h", fmt(2 * Z_ARM[1]))
    sh.dim((-Z_BELL[0], bot), (Z_BELL[0], bot), bot - k(6), "h", fmt(2 * Z_BELL[0]))
    sh.dim((-Z_BELL[1], bot), (Z_BELL[1], bot), bot - k(12), "h", fmt(2 * Z_BELL[1]))
    sh.dim((Z_ARM[0], -ARM_HUB_R), (Z_ARM[1], -ARM_HUB_R), -ARM_HUB_R - k(18), "h", "10", outside=True)
    sh.dim((Z_HUB[0], -ARM_HUB_R), (Z_HUB[1], -ARM_HUB_R), -ARM_HUB_R - k(10), "h", "9", outside=True)
    sh.paper_text("VIEW B - end view", 212.0, 195.0, 3.5)
    # ---------- table + notes ----------
    sh.o = (0.0, 0.0)
    sh.table(100.0, 108.0, [("ITEM", 11.0, "C"), ("DESCRIPTION", 59.0, "L"), ("MATERIAL", 26.0, "L"),
                            ("QTY", 9.0, "C")],
             [["3a", "Arm side plate t10", "Steel Sy270", "2"],
              ["3b", "Bell-crank plate t10", "Steel Sy270", "2"],
              ["3c", "Hub spacer Ø60/Ø36 x 9", "Steel", "2"]])
    sh.notes(["NOTES",
              "1. l1, l2, 95°, holes, t = 10 from report.",
              "2. (u, v)* = profile point from pin 2.",
              "3. Line-bore pin 2 after welding 3c (a5).",
              "4. 3b plates 36 apart: rod Ø34 clears.",
              "5. Outline* indicative - arm bending",
              "   not sized in the report."], A4_NOTES_X, A4_NOTES_Y, max_w=A4_NOTES_W)
    sh.border("Steel plate 10 mm, Sy >= 270 MPa", "1")
    return sh


def draw_link():
    """JACK-04: parallel link bar (A4, 1:2)."""
    sh = Sheet("A4", 2, "1:2", "PARALLEL LINK BAR (ITEM 4)", "JACK-04")
    k = sh.P
    r = B_LINK / 2
    sh.o = (k(52.0), k(150.0))
    sh.profile(stadium((0, 0), r, (L1, 0), r), "OUTLINE")
    for c, rr in (((0, 0), PINS[5]["d"] / 2), ((L1, 0), PINS[4]["d"] / 2)):
        sh.circle(c, rr)
        sh.centre_mark(c, rr)
    sh.centre_line((0, 0), (L1, 0), 4.0)
    sh.dim((0, 0), (L1, 0), r + k(9), "h", fmt(L1) + "  (= l1)")
    sh.dim((-r, 0), (L1 + r, 0), r + k(17), "h", fmt(L1 + B_LINK))
    sh.dim((L1 + r, -r), (L1 + r, r), L1 + r + k(8), "v", "30")
    sh.dia((0, 0), PINS[5]["d"] / 2, -60.0, "Ø20 H9 (pin 5)", 12.0)
    sh.dia((L1, 0), PINS[4]["d"] / 2, -120.0, "Ø18 H9 (pin 4)", 12.0)
    sh.dia((0, 0), r, 135.0, "R15", 7.0)
    sh.dia((L1, 0), r, 45.0, "R15", 7.0)
    sh.paper_text("VIEW A", 37.0, 184.0, 3.5)
    sh.o = (k(52.0), k(118.0))
    sh.pline([(-r, 0), (L1 + r, 0), (L1 + r, T_LINK), (-r, T_LINK)], "OUTLINE", closed=True)
    for u, rr in ((0.0, PINS[5]["d"] / 2), (L1, PINS[4]["d"] / 2)):
        sh.line((u - rr, 0), (u - rr, T_LINK), "HIDDEN")
        sh.line((u + rr, 0), (u + rr, T_LINK), "HIDDEN")
        sh.line((u, -k(3)), (u, T_LINK + k(3)), "CENTER")
    sh.dim((L1 + r, 0), (L1 + r, T_LINK), L1 + r + k(8), "v", "10", outside=True)
    sh.paper_text("VIEW B (edge)", 37.0, 109.0, 3.5)
    sh.o = (0.0, 0.0)
    rows = [["Material", "AISI 1035 HR, Sy = 270 MPa"],
            ["Force per bar", "11 032 N, compression"], ["Johnson buckling", "Pcr = 54.10 kN, n = 4.90"],
            ["Net section at eye", "91.93 MPa, n = 2.94"], ["Pin bearing", "61.29 MPa, n = 4.41"],
            ["Floor clearance", "6 mm at lowest position"]]
    sh.table(147.0, 106.0, [("CHECK", 37.0, "L"), ("VALUE (report Ch.12)", 100.0, "L")], rows)
    sh.notes(["NOTES",
              "1. Two bars, one each side, running between",
              "   the lift-arm plates and the frame plates.",
              "2. Hole centres = l1: the parallelogram",
              "   keeps the saddle level.",
              "3. Deburr; break all edges 0.5."], A4_NOTES_X, A4_NOTES_Y, max_w=A4_NOTES_W)
    sh.border("AISI 1035 HR flat 30 x 10", "2")
    return sh


def draw_frame_plate():
    """JACK-13: frame side plate (A4, 1:5)."""
    sh = Sheet("A4", 5, "1:5", "FRAME SIDE PLATE (ITEM 13)", "JACK-13")
    k = sh.P
    sh.o = (k(132.0), k(128.0))
    dy = -FRAME_LOW
    fp = frame_profile().transformed(0.0, (0.0, dy))
    yb = HM - 113.595                      # ram axis height (report 8): 69.116
    holes = [("A", vadd(P2, (0, dy)), PINS[2]["d"] / 2, "36 H9", "0", fmt(HM - FRAME_LOW), "pin 2"),
             ("B", vadd(P5, (0, dy)), PINS[5]["d"] / 2, "20 H9", "44", fmt(P5[1] - FRAME_LOW), "pin 5"),
             ("C", vadd(PB, (0, dy)), PINS[1]["d"] / 2, "33 H9*", "-362.967", fmt(yb - FRAME_LOW), "base pin"),
             ("D", vadd(ANCHOR, (0, dy)), 5.0, "10*", "200*", "20*", "anchor"),
             ("E", vadd(FRONT_AXLE, (0, dy)), 8.0, "16*", "330*", "25*", "axle")]
    sh.profile(fp, "OUTLINE")
    tag_ang = {"A": 225.0, "B": 45.0, "C": 45.0, "D": 45.0, "E": 150.0}
    for tag, c, r, *_ in holes:
        sh.circle(c, r, "OUTLINE")
        sh.centre_mark(c, r)
        sh.text(tag, vadd(c, polar((30.0 if tag == "A" else r) + k(4.0), tag_ang[tag])), 3.5, "TEXT", "MC")
    c2 = holes[0][1]
    sh.circle(c2, 30.0, "HIDDEN")
    ytop = 215.0 + dy
    xf = FRONT_AXLE[0] + 25.0
    sh.leader_note(vadd(holes[4][1], polar(25.0, 80.0)), 115.0, 8.0, "R25*")
    sh.dim((FRAME_REAR, 0.0), (0.0, c2[1]), -k(8), "h", "470*")
    sh.dim((0.0, c2[1]), (FRONT_AXLE[0], holes[4][1][1]), -k(8), "h", "330*")
    sh.dim((FRAME_REAR, 0.0), (xf, 0.0), -k(15), "h", fmt(xf - FRAME_REAR) + "*")
    sh.dim((-130.0, 140.0 + dy), (-45.0, ytop), ytop + k(8), "h", "85*")
    sh.dim((-45.0, ytop), (60.0, ytop), ytop + k(8), "h", "105*")
    sh.dim((60.0, ytop), (210.0, 60.0 + dy), ytop + k(8), "h", "150*")
    sh.dim((-45.0, ytop), (0.0, c2[1]), ytop + k(15), "h", "45*")
    sh.dim((FRAME_REAR, 0.0), (FRAME_REAR, 140.0 + dy), FRAME_REAR - k(8), "v", "130*")
    sh.dim((xf, 0.0), (60.0, ytop), xf + k(16), "v", "205*")
    sh.dim((xf, 0.0), (210.0, 60.0 + dy), xf + k(8), "v", "50*")
    sh.paper_text("VIEW A - outer face (RH plate; LH plate mirror image)", 38.0, 194.0, 3.5)
    # plan (edge) view, inner face up
    sh.o = (k(132.0), k(95.0))
    sh.pline([(FRAME_REAR, 0.0), (xf, 0.0), (xf, T_FRAME), (FRAME_REAR, T_FRAME)], "OUTLINE", closed=True)
    bt = Z_BOSS[1] - Z_BOSS[0]
    sh.pline([(-30.0, T_FRAME), (-30.0, T_FRAME + bt), (30.0, T_FRAME + bt), (30.0, T_FRAME)], "OUTLINE")
    for tag, c, r, *_ in holes:
        top = T_FRAME + (bt if tag == "A" else 0.0)
        sh.line((c[0] - r, 0.0), (c[0] - r, top), "HIDDEN")
        sh.line((c[0] + r, 0.0), (c[0] + r, top), "HIDDEN")
        sh.line((c[0], -k(3)), (c[0], top + k(3)), "CENTER")
    sh.dim((xf, 0.0), (xf, T_FRAME), xf + k(8), "v", "8", outside=True)
    sh.dim((30.0, T_FRAME), (30.0, T_FRAME + bt), 30.0 + k(10), "v", "11", outside=True)
    sh.dim((-30.0, T_FRAME + bt), (30.0, T_FRAME + bt), T_FRAME + bt + k(6), "h", "Ø60")
    sh.leader_note((-30.0, T_FRAME + bt * 0.5), 165.0, 12.0, "fillet weld all round a5")
    sh.paper_text("VIEW B - plan, inner face up", 38.0, 87.0, 3.5)
    sh.o = (0.0, 0.0)
    sh.table(22.0, 52.0, [("HOLE", 11.0, "C"), ("SIZE", 17.0, "C"), ("X", 19.0, "C"), ("Y", 18.0, "C"),
                          ("USE", 20.0, "L")],
             [[t, "Ø" + d, x, y, use] for t, _, _, d, x, y, use in holes])
    sh.notes(["NOTES",
              "1. t = 8 (report 5.4); boss Ø60 x 11 welded inside at pin 2 gives 19 mm bearing (>= 10, rep. 5.6).",
              "2. Hole table: X from pin 2 axis, Y from plate lower edge (lower edge 10* above floor):",
              "   pin 2 at 182.711, pin 5 at 138.711, base pin at 69.116 above floor (report).",
              "3. * = outline / assumed feature, not from the calculation report."], 110.0, 80.0, max_w=175.0)
    sh.border("Steel plate 8 mm (S235 or equiv.)", "2 (LH+RH)")
    return sh


def draw_pin(sh, n, at):
    """One pin in side view at paper position `at` (= under-head face / left end, axis)."""
    k = sh.P
    p = PINS[n]
    d, D, kk, d2, le, C = p["d"], p["D"], p["k"], p["d2"], p["le"], p["C"]
    l = PIN_LEN[n]
    headed = n in (1, 2, 5)
    sh.o = (k(at[0]), k(at[1]))
    r, R = d / 2, D / 2
    c = C                                  # report chamfer (C <= r/2 for every pin)
    if headed:
        sh.pline([(-kk, -R), (0, -R), (0, R), (-kk, R)], "OUTLINE", closed=True)
        sh.pline([(0, r), (l - c, r), (l, r - c), (l, -r + c), (l - c, -r), (0, -r)], "OUTLINE")
        sh.line((l - c, r), (l - c, -r), "THIN")
        hx = l - le
        sh.circle((hx, 0), d2 / 2)
        sh.centre_mark((hx, 0), d2 / 2, 1.5)
        sh.line((-kk - k(3), 0), (l + k(3), 0), "CENTER")
        sh.dim((0, R), (l, r), R + k(10), "h", fmt(l))
        sh.dim((-kk, R), (0, R), R + k(4.5), "h", fmt(kk), outside=True)
        sh.dim((l, r), (hx, r), r + k(3.5), "h", fmt(le))
        sh.dim((-kk, -R), (-kk, R), -kk - k(6), "v", "Ø" + fmt(D))
        sh.dim((l, -r), (l, r), l + k(7), "v", "Ø" + fmt(d) + " f8")
        sh.dia((hx, 0), d2 / 2, -65.0, "Ø" + fmt(d2) + " split-pin hole", (R / sh.k + 6.0) / math.sin(math.radians(65)))
        top = R
    else:
        sh.pline([(c, r), (l - c, r), (l, r - c), (l, -r + c), (l - c, -r), (c, -r), (0, -r + c), (0, r - c)],
                 "OUTLINE", closed=True)
        sh.line((c, r), (c, -r), "THIN")
        sh.line((l - c, r), (l - c, -r), "THIN")
        sh.line((-k(3), 0), (l + k(3), 0), "CENTER")
        sh.dim((0, r), (l, r), r + k(9), "h", fmt(l))
        sh.dim((l, -r), (l, r), l + k(7), "v", "Ø" + fmt(d) + " f8")
        top = r
    sh.leader_note((l - c / 2, -r + c / 2), -60.0, 5.0, f"C{fmt(c)}")
    title = {1: "PIN 1 - rod eye", 2: "PIN 2 - arm pivot", 3: "PIN 3 - flush ends",
             4: "PIN 4 - flush ends", 5: "PIN 5 (2 off)"}[n]
    sh.paper_text(title, at[0] - (kk if headed else 0) / sh.k, at[1] + top / sh.k + (20.0 if headed else 19.0), 3.5)


def draw_pins():
    sh = Sheet("A4", 2, "1:2", "PINS 1 - 5", "JACK-PINS")
    draw_pin(sh, 2, (40.0, 163.0))
    draw_pin(sh, 1, (155.0, 163.0))
    draw_pin(sh, 3, (35.0, 110.0))
    draw_pin(sh, 4, (105.0, 110.0))
    draw_pin(sh, 5, (225.0, 110.0))
    sh.o = (0.0, 0.0)
    rows = []
    for n in (1, 2, 3, 4, 5):
        p = PINS[n]
        hd = n in (1, 2, 5)
        rows.append([str(n), fmt(p["d"]), fmt(p["D"]) if hd else "-", fmt(p["k"]) if hd else "-",
                     fmt(PIN_LEN[n]), f"{p['lr'][0]}-{p['lr'][1]}", fmt(p["d2"]) if hd else "-",
                     p["mat"], fmt(p["Sy"]), fmt(p["F"]), f"{p['nb']:.3f}", f"{p['nc']:.3f}",
                     "2" if n == 5 else "1"])
    cols = [("PIN", 10, "C"), ("d1", 10, "C"), ("D", 9, "C"), ("k", 8, "C"), ("l", 11, "C"),
            ("l range", 18, "C"), ("d2", 10, "C"), ("MATERIAL", 30, "L"), ("Sy", 11, "C"),
            ("F kN", 17, "C"), ("nb", 14, "C"), ("nc", 14, "C"), ("QTY", 11, "C")]
    sh.table(25.0, 96.0, cols, rows)
    sh.notes(["NOTES",
              "1. d1, D, k, d2, l1 (= hole to end), C and",
              "   materials from report Ch.5 (ISO 2341-B).",
              "2. l chosen from the plate stack, in range.",
              "3. Pins 3, 4: no head, both ends flush.",
              "4. F, nb, nc = report values; Sy in MPa."], A4_NOTES_X, 52.0 - 6.5 * 0, max_w=A4_NOTES_W)
    sh.border("see table", "see table")
    return sh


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
# 13. MILLIMETRE-PAPER DRAFTING GUIDE (assembly JACK-00, 800 x 600 mm, 1:2)
# =============================================================================
BORDER_IN = (20.0, 10.0)        # inner border corner on the 800 x 600 sheet = guide origin


def g_side(p):
    """Side-view model point -> paper mm from the inner border corner."""
    return (SIDE_O[0] + p[0] / ASM_SCALE - BORDER_IN[0], SIDE_O[1] + p[1] / ASM_SCALE - BORDER_IN[1])


def g_plan(p):
    """Plan-view sheet point (x, -z) -> paper mm from the inner border corner."""
    return (PLAN_O[0] + p[0] / ASM_SCALE - BORDER_IN[0], PLAN_O[1] + p[1] / ASM_SCALE - BORDER_IN[1])


def _xy(p):
    return f"({p[0]:.1f}, {p[1]:.1f})"


def _prof_rows(prof, G):
    rows = []
    for i, s in enumerate(prof.segs, 1):
        if s[0] == "L":
            rows.append(f"| {i} | line | {_xy(G(s[1]))} | {_xy(G(s[2]))} | | |")
        else:
            _, c, r, a0, sw = s
            p0, p1 = vadd(c, polar(r, a0)), vadd(c, polar(r, a0 + sw))
            turn = "anticlockwise" if sw > 0 else "clockwise"
            rows.append(f"| {i} | arc ({turn}) | {_xy(G(p0))} | {_xy(G(p1))} | {_xy(G(c))} | R {r / ASM_SCALE:.1f} |")
    return rows


def _prof_block(title, prof, G, note=""):
    out = [f"**{title}**" + (f" - {note}" if note else ""), "",
           "| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |",
           "|---|---|---|---|---|---|"]
    out += _prof_rows(prof, G)
    return out + [""]


def write_drafting_guide(path):
    if SIDE_BALLOONS is None:
        draw_assembly()
    km, kx = K_MIN, K_MAX
    L = []
    a = L.append
    a("# Millimetre-paper drafting guide - JACK-00 general assembly")
    a("")
    a(f"Machine Design Project II - {PROJECT}  ")
    a(f"{INSTITUTION}  ")
    a(f"Prepared by {MEMBER1} and {MEMBER2}; checked by {CHECKED}; {DATE}.")
    a("")
    a("## How to use this guide")
    a("")
    a("* Sheet: 800 x 600 mm graph paper, landscape. Scale **1:2** (every paper mm = 2 mm on the jack).")
    a("* Draw the frame first: 20 mm margin on the left, 10 mm on the top, right and bottom. "
      "The inner border is then 770 x 580 mm.")
    a("* **Origin for every coordinate below = bottom-left corner of the inner border.** "
      "X is measured to the right, Y upwards, both in paper millimetres, rounded to 0.1 mm "
      "(plot to the nearest 0.5 mm square).")
    a("* Radii are paper radii (already halved) - set the compass to that value.")
    a("* Line types: thick (0.5 mm) for visible outlines, thin for dimensions, dashed blue for the "
      "maximum-lift phantom, chain (long-short) red/thin for centre lines, grey chain for the frame plate.")
    a("")
    X0, Y0 = g_side((0.0, 0.0))
    PX0, PY0 = g_plan((0.0, 0.0))
    a("## Step 1 - Frame, title block and view datums")
    a("")
    a("| Item | X | Y | Instruction |")
    a("|---|---|---|---|")
    a("| Inner border | 0.0 to 770.0 | 0.0 to 580.0 | rectangle, thick line |")
    a("| Title block | 590.0 to 770.0 | 0.0 to 46.0 | 180 x 46 block, rows at Y = 7, 13, 19, 25, 31, 37 (see printed PDF) |")
    a("| Parts list (18 items) | 580.0 to 768.0 | 55.5 to 198.0 | 19 rows x 7.5 mm; columns 12 / 102 / 62 / 12 |")
    a("| Design data table | 580.0 to 768.0 | 478.0 to 569.0 | 13 rows x 7.0 mm; columns 84 / 104 |")
    a(f"| Side view: floor line | {g_side((-650, 0))[0]:.1f} to {g_side((450, 0))[0]:.1f} | {Y0:.1f} | thick line, short 45° hatch below every 4 mm |")
    a(f"| Side view: pin 2 vertical datum | {X0:.1f} | {Y0:.1f} up | thin construction line; all side-view X values are relative to the sheet, not to this line |")
    a(f"| Plan view: jack centre line | {g_plan((-650, 0))[0]:.1f} to {g_plan((380, 0))[0]:.1f} | {PY0:.1f} | chain line |")
    a("")
    a("## Step 2 - Pivot pins and wheel centres (lowest position, h = 100)")
    a("")
    a("Mark every centre with a small cross first; everything else is drawn from these points.")
    a("")
    a("| Point | Jack coordinates (x, y) mm | Paper X | Paper Y | Hole radius | Head / wheel radius |")
    a("|---|---|---|---|---|---|")
    rows = [("Pin 2 - lift-arm pivot (fixed)", P2, PINS[2]["d"] / 2, PINS[2]["D"] / 2),
            ("Pin 5 - link pivot on frame (fixed)", P5, PINS[5]["d"] / 2, PINS[5]["D"] / 2),
            ("Pin 1 - ram / bell crank", km["P1"], PINS[1]["d"] / 2, PINS[1]["D"] / 2),
            ("Pin 3 - lift arm / cup", km["P3"], PINS[3]["d"] / 2, None),
            ("Pin 4 - bracket / link (hidden behind wheel)", km["P4"], PINS[4]["d"] / 2, None),
            ("Ram base pin (fixed)", PB, PINS[1]["d"] / 2, PINS[1]["D"] / 2),
            ("Front wheel centre (Ø70)", FRONT_AXLE, 8.0, FRONT_WHEEL_D / 2),
            ("Rear castor wheel centre (Ø50)", (CASTOR_X, CASTOR_D / 2), 4.0, CASTOR_D / 2),
            ("Spring anchor rod", ANCHOR, 5.0, None),
            ("Pump lever pivot O", (PUMP_X - PUMP_LEVER, LEVER_Y), 4.0, 9.0)]
    for name, p, rh, Rh in rows:
        X, Y = g_side(p)
        a(f"| {name} | ({p[0]:.3f}, {p[1]:.3f}) | {X:.1f} | {Y:.1f} | R {rh / ASM_SCALE:.1f} | "
          + (f"R {Rh / ASM_SCALE:.1f}" if Rh else "-") + " |")
    a("")
    a("Check: pin 3 to pin 2 must measure l1 / 2 = 144.7 mm on paper, pin 1 to pin 2 l2 / 2 = 64.9 mm, "
      "pin 1 to ram base pin Lc / 2 = 150.0 mm (horizontal).")
    a("")
    a("## Step 3 - Frame side plate (grey chain line, drawn see-through)")
    a("")
    L.extend(_prof_block("Frame plate outline", frame_profile(), g_side))
    a("## Step 4 - Ram, reservoir and pump (lowest position, ram horizontal)")
    a("")
    parts, info = side_parts(-BETA)
    byname = {p.name: p for p in parts}
    for nm, title in (("reservoir", "Reservoir Ø104 x 240 (outer tube, hides the cylinder)"),
                      ("base_lug", "Ram base eye (R 25 around the base pin)"),
                      ("rod_eye", "Piston rod Ø34 and rod eye R 30 around pin 1"),
                      ("pump_base", "Pump base block"), ("pump_cyl", "Pump cylinder Ø27"),
                      ("plunger", "Plunger Ø12"), ("post", "Lever post"), ("lever", "Pump lever (l2 = 40)"),
                      ("socket", "Handle socket"), ("handle", "Handle (drawn shortened, break line at the end)"),
                      ("cross_plate", "Rear cross plate"), ("castor_fork", "Castor fork")):
        L.extend(_prof_block(title, byname[nm].outline, g_side))
    a("## Step 5 - Lift arm, bell crank and parallel link (lowest position)")
    a("")
    a("Draw the near-side link bar completely, then only the visible parts of the arm plate "
      "(the link bar hides the arm's lower edge), then the visible parts of the bell crank.")
    a("")
    L.extend(_prof_block("Lift-arm side plate (item 3a)", arm_world(-BETA), g_side))
    L.extend(_prof_block("Bell-crank plate (item 3b)", bell_world(-BETA), g_side))
    L.extend(_prof_block("Parallel link bar (item 4)", link_world(-BETA), g_side))
    a("## Step 6 - Cup, saddle bracket and saddle (lowest position)")
    a("")
    L.extend(_prof_block("Saddle-bracket outer plate (item 2)", saddle_world(-BETA, bracket_profile()), g_side))
    L.extend(_prof_block("Cup side wall (item 2)", saddle_world(-BETA, cup_wall_profile()), g_side))
    L.extend(_prof_block("Saddle pad (item 1), top = h min = 100",
                         rect(-PAD_D / 2, H_CUP - PAD_T, PAD_D / 2, H_CUP).transformed(0, km["P3"]), g_side))
    a("| Item | From | To | Note |")
    a("|---|---|---|---|")
    a("| Return spring (item 14) | pin 4 " + _xy(g_side(km["P4"])) + " | anchor " + _xy(g_side(ANCHOR))
      + " | zig-zag, 9 coils, amplitude 2.5 mm |")
    a("")
    a("## Step 7 - Maximum-lift position h = 480 (blue dashed phantom)")
    a("")
    a("| Point | Paper X | Paper Y |")
    a("|---|---|---|")
    for name, p in (("Pin 3 at max", kx["P3"]), ("Pin 4 at max", kx["P4"]), ("Pin 1 at max", kx["P1"]),
                    ("Saddle top centre at max (h = 480)", (kx["P3"][0], H_MAX))):
        X, Y = g_side(p)
        a(f"| {name} | {X:.1f} | {Y:.1f} |")
    a("")
    L.extend(_prof_block("Lift-arm plate at max", arm_world(GAMMA), g_side))
    L.extend(_prof_block("Link bar at max", link_world(GAMMA), g_side))
    L.extend(_prof_block("Cup wall at max", saddle_world(GAMMA, cup_wall_profile()), g_side))
    L.extend(_prof_block("Saddle pad at max",
                         rect(-PAD_D / 2, H_CUP - PAD_T, PAD_D / 2, H_CUP).transformed(0, kx["P3"]), g_side))
    a("## Step 8 - Plan view (lowest position, near side at the bottom - first-angle projection)")
    a("")
    a("All plan items are rectangles except the saddle pad and pump (circles).")
    a("")
    a("| Part | X left | X right | Y bottom | Y top |")
    a("|---|---|---|---|---|")
    pparts, _ = plan_parts()
    for p in pparts:
        if p.name in ("pad", "pump_cyl"):
            continue
        pts = [g_plan(q) for q in p.poly]
        xs, ys = [q[0] for q in pts], [q[1] for q in pts]
        a(f"| {p.name} | {min(xs):.1f} | {max(xs):.1f} | {min(ys):.1f} | {max(ys):.1f} |")
    for nm, c, r in (("saddle pad Ø70", (km["P3"][0], 0.0), PAD_D / 2), ("pump Ø27", (PUMP_X, 0.0), PUMP_OD / 2)):
        X, Y = g_plan(c)
        a(f"| {nm} (circle) | centre X {X:.1f} | | centre Y {Y:.1f} | R {r / ASM_SCALE:.1f} |")
    a("")
    a("## Step 9 - Dimensions")
    a("")
    a("| Dimension | Dimension line | Text |")
    a("|---|---|---|")
    a(f"| h min 100 | vertical at X {g_side((400, 0))[0]:.1f}, Y {Y0:.1f} to {g_side((0, H_MIN))[1]:.1f} | 100 (h min) |")
    a(f"| h max 480 | vertical at X {g_side((440, 0))[0]:.1f}, Y {Y0:.1f} to {g_side((0, H_MAX))[1]:.1f} | 480 (h max) |")
    a(f"| C1 142.076 | horizontal at Y {g_side((0, 525))[1]:.1f}, X {g_side((kx['P3'][0], 0))[0]:.1f} to "
      f"{g_side((km['P3'][0], 0))[0]:.1f} | 142.076 (C1) |")
    a(f"| Ram closed Lc 300 | horizontal at Y {g_side((0, -32))[1]:.1f}, X {g_side(PB)[0]:.1f} to {g_side(km['P1'])[0]:.1f} | 300 |")
    a(f"| Overall length 835 | horizontal at Y {g_side((0, -68))[1]:.1f}, X {g_side((FRAME_REAR, 0))[0]:.1f} to "
      f"{g_side((FRONT_AXLE[0] + FRONT_WHEEL_D / 2, 0))[0]:.1f} | 835 |")
    a(f"| beta 24° | arc R {110 / ASM_SCALE:.1f} about pin 2, from -24° to 0° | 24° |")
    a(f"| gamma 65° | arc R {230 / ASM_SCALE:.1f} about pin 2, from 0° to 65° | 65° |")
    a(f"| Plan widths | 186 (wheels), 134 (frame outer), 118 (frame inner) | see PDF |")
    a("")
    a("## Step 10 - Balloons (circle R 5, number 4 mm high) - all 18 parts-list items")
    a("")
    a("| Item | View | Leader start (dot) X, Y | Balloon centre X, Y |")
    a("|---|---|---|---|")
    for n_, an, p in sorted(SIDE_BALLOONS + PLAN_BALLOONS, key=lambda t: t[0]):
        G = g_plan if any(n_ == q[0] for q in PLAN_BALLOONS) else g_side
        a(f"| {n_} | {'plan' if G is g_plan else 'side'} | {_xy(G(an))} | {_xy(G(p))} |")
    a("")
    a("Finish with the notes (bottom left, 3.5 mm lettering), parts list, design-data table and title block "
      "exactly as on the printed PDF `Assembly_JACK-00_800x600_1to2.pdf`.")
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(L) + "\n")


# =============================================================================
# 15. MAIN
# =============================================================================
OUTPUTS = [("Assembly_JACK-00.dxf", "draw_assembly"), ("JACK-01-02_saddle_cup.dxf", "draw_saddle_cup"),
           ("JACK-03_lift_arm.dxf", "draw_lift_arm"), ("JACK-04_parallel_link.dxf", "draw_link"),
           ("JACK-13_frame_side_plate.dxf", "draw_frame_plate"), ("JACK-PINS_pins_1-5.dxf", "draw_pins")]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-o", "--out", default="jack_output", help="output folder")
    ap.add_argument("--no-pdf", action="store_true", help="skip the PDF export (needs matplotlib)")
    ap.add_argument("--png", action="store_true", help="also write a PNG preview of every sheet")
    ap.add_argument("--qa", action="store_true", help="report overlapping / clipped text on every sheet")
    ap.add_argument("--check", action="store_true", help="print clearance check over the lift")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    sheets = []
    for name, fn in OUTPUTS:
        sh = globals()[fn]()
        if sh.save_dxf(os.path.join(a.out, name)):
            print("wrote", os.path.join(a.out, name))
        sheets.append((name, sh))
    if not a.no_pdf:
        from matplotlib.backends.backend_pdf import PdfPages
        meta = {"Title": "Hydraulic service jack - Machine Design Project II",
                "Author": f"{MEMBER1}; {MEMBER2}", "Subject": INSTITUTION}
        p = os.path.join(a.out, "Assembly_JACK-00_800x600_1to2.pdf")
        with PdfPages(p, metadata=meta) as pdf:
            pdf.savefig(render_figure(sheets[0][1]))
        print("wrote", p)
        p = os.path.join(a.out, "Part_Drawings_A4_PrintReady.pdf")
        with PdfPages(p, metadata=meta) as pdf:
            for _, sh in sheets[1:]:
                pdf.savefig(render_figure(sh))
        print("wrote", p)
    if a.png:
        for name, sh in sheets:
            fig = render_figure(sh)
            fig.savefig(os.path.join(a.out, name[:-4] + ".png"), dpi=150, facecolor="white")
    if a.qa:
        for name, sh in sheets:
            w = qa_sheet(sh, render_figure(sh))
            print(f"QA {name}: {'OK' if not w else str(len(w)) + ' issue(s)'}")
            for s in w:
                print("   ", s)
    gp = os.path.join(a.out, "Millimeter_Paper_Drafting_Guide.md")
    write_drafting_guide(gp)
    print("wrote", gp)
    if a.check:
        clearance_report()


if __name__ == "__main__":
    main()
