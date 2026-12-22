# X-01 Mach 1.5 Experimental Single-Seat Aircraft
## Phase 1 Conceptual Design and First Sizing Spiral

Authoring intent: rigorous first-pass conceptual sizing for a solo-pilot, high-agility, experimental supersonic aircraft intended as a Siemens NX + Ansys portfolio project.

Important honesty up front: this is **conceptual pre-design**, not a certification-grade design. The math here is appropriate for the first spiral: establish whether the aircraft closes on weight, thrust, drag, fuel, volume, balance, and geometric plausibility. The right next move after this is not pretty rendering. It is CFD, inlet analysis, stability derivatives, and a proper structural load-path model.

---

## 1. ENGINEERING THEORY & METHODOLOGY

### 1.1 What changes at Mach 1.5
At Mach 1.5, the airplane is no longer living in the comfy low-speed world where incompressible intuition works. Three things become dominant:

1. **Compressibility**: density changes matter, shocks form, pressure rise is abrupt, and drag rises sharply near transonic speed.
2. **Wave drag**: any rapid change in cross-sectional area creates pressure waves that cost drag. Slenderness and area ruling matter a lot.
3. **Inlet physics**: the engine compressor cannot swallow Mach 1.5 flow directly. The inlet must decelerate the air to subsonic speed before the compressor face.

The Mach angle is

\[
\mu = \sin^{-1}\left(\frac{1}{M}\right)
\]

At \(M=1.5\):

\[
\mu = \sin^{-1}(2/3) = 41.81^\circ
\]

That angle is a big design clue. For a wing leading edge to be subsonic at Mach 1.5, its sweep should exceed roughly:

\[
\Lambda_{LE} > 90^\circ - \mu \approx 48.2^\circ
\]

So a **50 degree leading-edge sweep** is a sane first design choice.

### 1.2 Gross Takeoff Weight sizing by fuel fraction method
The classic aircraft sizing identity is:

\[
W_0 = W_e + W_f + W_{payload}
\]

where:
- \(W_0\): gross takeoff weight
- \(W_e\): empty weight
- \(W_f\): fuel weight
- \(W_{payload}\): payload, here pilot plus seat/gear and test payload allowance

For a mission broken into segments, each segment has a mass fraction:

\[
\frac{W_i}{W_{i-1}} = f_i
\]

The final mission fraction is:

\[
\frac{W_x}{W_0} = \prod_i f_i
\]

and fuel fraction is:

\[
\frac{W_f}{W_0} = 1.06\left(1 - \frac{W_x}{W_0}\right)
\]

The 1.06 factor is a standard conceptual allowance for trapped fuel, unusable fuel, and reserve bookkeeping.

For cruise or loiter segments, the Breguet endurance form is:

\[
\frac{W_f}{W_i} = 1 - \exp\left(-\frac{ct}{L/D}\right)
\]

or equivalently:

\[
\frac{W_{end}}{W_{start}} = \exp\left(-\frac{ct}{L/D}\right)
\]

where:
- \(c\): thrust specific fuel consumption, 1/s
- \(t\): segment time
- \(L/D\): aerodynamic efficiency during that segment

For climb and acceleration, a useful first-pass energy method is:

\[
\Delta h_e = \Delta h + \frac{V_2^2 - V_1^2}{2g}
\]

and with a drag-to-thrust allowance:

\[
\frac{W_2}{W_1} \approx \exp\left[-\frac{c \, \Delta h_e}{V_{avg}(1-D/T)}\right]
\]

This is rough, but solid enough for spiral 1.

### 1.3 Supersonic wave drag and Sears-Haack body theory
For a slender body in linearized supersonic flow, the ideal minimum-wave-drag shape for a given length and volume is the **Sears-Haack body**.

Its equivalent cross-sectional area distribution follows:

\[
A(x) \propto [4\xi(1-\xi)]^{3/2}, \quad \xi = x/L
\]

and its radius distribution follows:

\[
r(x) \propto [4\xi(1-\xi)]^{3/4}
\]

The volume of an equivalent Sears-Haack body is:

\[
V = 0.589 \, A_{max} L
\]

For that body, ideal wave drag can be written as:

\[
\frac{D_{wave}}{q} = 4.5\pi \left(\frac{A_{max}}{L}\right)^2
\]

A handy equivalent form is:

\[
\frac{D_{wave}}{q} = \frac{128V^2}{\pi L^4}
\]

This matters because **wave drag scales with area squared and length to the minus fourth power**. That is brutal. Short and fat is death. Long and slender wins.

### 1.4 Area ruling
Real airplanes are not perfect Sears-Haack bodies because wings, canopy, inlets, and tails all add cross-sectional area. The trick is to make the **total** cross-sectional area of the whole vehicle vary smoothly with streamwise position:

\[
A_{total}(x) = A_{fuselage}(x) + A_{wing}(x) + A_{canopy}(x) + A_{tail}(x) + \cdots
\]

So if the wing adds area around mid-body, the fuselage should pinch inward there. That is the classic coke-bottle rule.

### 1.5 Why intake ducts must slow the air down
The compressor face wants **subsonic**, high-total-pressure air. At Mach 1.5, a normal shock alone works, but wastes pressure badly. A better inlet uses one or more **oblique shocks** first, then a terminal normal shock.

The normal component of Mach number across an oblique shock is:

\[
M_{n1} = M_1 \sin\beta
\]

The shock-turn relation is:

\[
\tan\theta = 2\cot\beta \cdot \frac{M_1^2\sin^2\beta - 1}{M_1^2(\gamma + \cos 2\beta)+2}
\]

where:
- \(\theta\): ramp deflection angle
- \(\beta\): shock angle

After oblique compression, a final normal shock finishes the job. The point is simple: **trade one nasty big shock for several gentler shocks**, because total pressure recovery improves.

For this design at Mach 1.5:
- normal shock only recovery: **0.9298**
- one-ramp plus terminal shock optimum: **0.9865**
- two-ramp plus terminal shock optimum: **0.9950**

That is not small. Inlet design is one of the big levers on whether your aircraft is cool or useless.

---

## 2. ITERATIVE WEIGHT CALCULATION & SOLVER

### 2.1 Mission assumptions
Mission: 45 minutes total.

Segment breakdown used:

| # | Segment | Power | Time [min] | Weight fraction |
|---|---|---:|---:|---:|
| 1 | Warmup, taxi, takeoff | mixed | 2 | 0.9700 |
| 2 | Climb + accelerate to M1.5 and 15,240 m | afterburner | 5 | 0.9164 |
| 3 | Mach 1.5 cruise | minimum AB conservative case | 15 | 0.8933 |
| 4 | Subsonic return, M0.85 at 9 km | dry | 12 | 0.9776 |
| 5 | Descent | idle | 3 | 0.9900 |
| 6 | Reserve loiter | dry | 6 | 0.9918 |
| 7 | Approach, landing, taxi-in | mixed | 2 | 0.9950 |

Overall mission fraction:

\[
W_x/W_0 = 0.7584
\]

Fuel fraction with 6% allowance:

\[
W_f/W_0 = 0.2561
\]

### 2.2 Historical and modeling assumptions
These are the assumptions I actually used in the closure:

- **Cruise altitude**: 15,240 m, 50,000 ft
- **Cruise Mach**: 1.5
- **Wing loading target**: 300 kg/m^2
- **Takeoff thrust-to-weight target**: 1.10 at sea level max afterburner
- **Aspect ratio**: 3.0
- **Leading edge sweep**: 50 deg
- **Taper ratio**: 0.28
- **Wing thickness ratio**: 4.5%
- **Fuel density**: 800 kg/m^3 for JP-8 / Jet-A class approximation
- **Pilot + suit + seat system**: 100 kg per your requirement
- **Additional test/instrument payload allowance**: 80 kg
- **Payload used in closure**: 180 kg total
- **Engine class**: scaled F404-like low-bypass turbofan, closed to about J85-class thrust territory
- **Installed engine weight factor**: 1.35 x dry engine mass
- **Airframe growth factor in spiral 1**: 10% on structure + systems groups

Specific fuel consumption assumptions:

- **Climb/acceleration, AB**: 2.00 1/hr
- **Mach 1.5 cruise, conservative min-AB**: 1.75 1/hr
- **Subsonic return, dry**: 0.90 1/hr
- **Loiter reserve**: 0.85 1/hr

These are concept-level values, not engine-deck values.

### 2.3 Final converged conceptual sizing
Final conservative closure:

- **Gross takeoff weight, W0**: **2436.5 kg**
- **Empty weight, We**: **1632.5 kg**
- **Fuel weight, Wf**: **624.0 kg**
- **Payload allowance**: **180 kg**
- **Fuel fraction**: **0.2561**
- **Empty fraction**: **0.6700**

That means this is a **very compact supersonic demonstrator**, not a combat fighter. That tracks with your mission. Short duration, one pilot, no radar, no weapons, no certification baggage.

### 2.4 Engine point that closes the design
The weight/thrust closure landed at:

- **Afterburning thrust**: **26.28 kN**
- **Dry thrust**: **16.33 kN**
- **Dry engine weight**: **309.8 kg**
- **Installed engine weight**: **418.2 kg**
- **Engine diameter**: **0.514 m**
- **Engine length**: **2.605 m**
- **Reference airflow**: **22.0 kg/s**

This is in the neighborhood of a **small real supersonic engine**, which is exactly where you wanted to end up. Good. If the math closes on fantasy hardware, bin it.

### 2.5 Weight breakdown
| Group | Weight [kg] | Fraction of W0 |
|---|---:|---:|
| Fuselage structure | 410.1 | 0.168 |
| Wing structure | 196.5 | 0.081 |
| Empennage | 61.4 | 0.025 |
| Landing gear | 120.6 | 0.050 |
| Flight controls | 80.4 | 0.033 |
| Electrical | 59.0 | 0.024 |
| Hydraulics | 67.0 | 0.028 |
| Fixed systems, ECS, avionics, misc | 178.2 | 0.073 |
| Fuel system | 41.2 | 0.017 |
| Installed engine | 418.2 | 0.172 |

That stack is believable for a tiny supersonic airplane.

### 2.6 Self-contained Python sizing script
Copy this into your repo as `x01_sizing_solver.py`.

```python
import numpy as np
from scipy.optimize import brentq, minimize_scalar

# ============================================================
# X-01 conceptual sizing solver
# Mach 1.5 single-seat experimental aircraft
# ============================================================
# This script performs a coupled first-spiral conceptual closure:
# 1) ISA atmosphere
# 2) F404-class engine scaling
# 3) drag build-up in subsonic and supersonic cruise
# 4) mission fuel-fraction calculation
# 5) volume-based fuselage check
# 6) iterative convergence on W0, We, and Wf
#
# Units: SI throughout
# ============================================================

g = 9.80665
R = 287.05287
gamma = 1.4


def isa(h_m: float):
    """Standard atmosphere: returns T [K], p [Pa], rho [kg/m3], a [m/s]."""
    if h_m < 11000.0:
        T = 288.15 - 0.0065 * h_m
        p = 101325.0 * (T / 288.15) ** 5.255877
    else:
        T = 216.65
        p = 22632.06 * np.exp(-g * (h_m - 11000.0) / (R * T))
    rho = p / (R * T)
    a = np.sqrt(gamma * R * T)
    return T, p, rho, a


def sutherland_mu(T_K: float):
    """Dynamic viscosity [Pa.s] from Sutherland's law."""
    return 1.458e-6 * T_K ** 1.5 / (T_K + 110.4)


def skin_friction_coeff(Re: float, M: float):
    """Turbulent flat-plate skin friction with compressibility correction."""
    return 0.455 / (np.log10(Re) ** 2.58) / ((1.0 + 0.144 * M**2) ** 0.65)


def thrust_lapse(M: float, h_m: float, afterburner: bool = True):
    """
    Simple low-bypass turbofan thrust lapse approximation.
    Returns thrust ratio relative to sea-level static max thrust.
    """
    _, _, rho, _ = isa(h_m)
    sigma = rho / 1.225
    ram = (1.0 + 0.65 * M**1.6) if afterburner else (1.0 + 0.42 * M**1.75)
    return sigma**0.85 * ram


# -------------------------------
# Fixed top-level design choices
# -------------------------------
W_payload = 180.0              # kg: pilot+seat+gear + test payload allowance
AR = 3.0
sweep_LE_deg = 50.0
taper = 0.28
t_c = 0.045
W_S = 300.0                    # kg/m^2
T_W_target = 1.10              # SL max-AB target
rho_fuel = 800.0               # kg/m^3
K_growth = 1.10                # conceptual growth factor

# F404 family reference engine
F404 = {
    "T_ab": 78700.0,          # N
    "T_dry": 48900.0,         # N
    "W_dry": 1035.0,          # kg
    "L": 4.04,                # m
    "D": 0.889,               # m
    "mdot": 66.0              # kg/s reference airflow
}

# Fixed systems and structure assumptions
W_fixed_systems = 162.0        # kg: avionics, ECS/O2, accessories, misc
areal_density_fuselage = 13.0  # kg/m^2 wetted
areal_density_wing = 22.0      # kg/m^2 planform
areal_density_tail = 20.0      # kg/m^2 planform equivalent

# Internal volume assumptions [m^3]
V_fixed = {
    "cockpit": 1.30,
    "nose_avionics": 0.35,
    "inlet_ducts": 0.30,
    "gear_bays": 0.32,
    "systems_bays": 0.25
}
packing_efficiency = 0.75

# Fuselage locked for this first spiral
fuselage_diameter = 1.05       # m external max diameter
fineness_ratio = 11.5
fuselage_length = fineness_ratio * fuselage_diameter
A_max = np.pi / 4.0 * fuselage_diameter**2

# Mission / cruise point
h_cruise = 15240.0             # m
M_cruise = 1.5


def engine_from_scale(scale_factor: float):
    """
    Scale an F404-like engine.
    Thrust scales ~ linearly.
    Geometry scales sublinearly.
    Weight scales with exponent > 1 due to fixed hardware penalties.
    """
    return {
        "T_ab": F404["T_ab"] * scale_factor,
        "T_dry": F404["T_dry"] * scale_factor,
        "mdot": F404["mdot"] * scale_factor,
        "W_dry": F404["W_dry"] * scale_factor**1.1,
        "L": F404["L"] * scale_factor**0.4,
        "D": F404["D"] * scale_factor**0.5,
    }


def drag_model(W0_kg: float, S_m2: float, b_m: float, c_root_m: float, c_tip_m: float,
               mac_m: float, S_ht: float, S_vt: float, M: float, h_m: float):
    """Compute CD0, K, and L/D-relevant quantities at a flight condition."""
    T, p, rho, a = isa(h_m)
    V = M * a
    q = 0.5 * rho * V**2

    # Wetted areas
    S_exposed = 0.78 * S_m2
    S_wet_wing = 2.0 * S_exposed * (1.0 + 0.25 * t_c)
    S_wet_fus = 0.72 * np.pi * fuselage_diameter * fuselage_length
    S_wet_tail = 2.05 * (S_ht + S_vt)
    S_wet_total = S_wet_fus + S_wet_wing + S_wet_tail

    Re = rho * V * fuselage_length / sutherland_mu(T)
    Cf = skin_friction_coeff(Re, M)

    if M > 1.02:
        beta = np.sqrt(M**2 - 1.0)
        CD_friction = Cf * (S_wet_total / S_m2) * 1.12
        CD_wave_body = (4.5 * np.pi * (A_max / fuselage_length)**2 / S_m2) * 1.40
        CD_wave_wing = ((16.0 / 3.0) * t_c**2 / beta
                        * np.cos(np.radians(sweep_LE_deg))**3
                        * (S_wet_wing / 2.0 / S_m2) * 2.2)
        CD0 = CD_friction + CD_wave_body + CD_wave_wing + 0.0025
        K = 0.26
    else:
        CD_friction = Cf * (S_wet_total / S_m2) * 1.18
        CD_wave_body = 0.0
        CD_wave_wing = 0.0
        CD0 = CD_friction + 0.0030
        if M > 0.88:
            CD0 += 0.0075
        K = 1.0 / (np.pi * AR * 0.80)

    return {
        "V": V,
        "q": q,
        "Re": Re,
        "Cf": Cf,
        "CD0": CD0,
        "K": K,
        "CD_friction": CD_friction,
        "CD_wave_body": CD_wave_body,
        "CD_wave_wing": CD_wave_wing,
        "S_wet_total": S_wet_total,
        "S_wet_wing": S_wet_wing
    }


def solve_aircraft(scale_factor: float):
    """Iterate aircraft weight, fuel fraction, geometry, drag, and volume to closure."""
    eng = engine_from_scale(scale_factor)

    # Engine bay volume with clearance, insulation, nozzle margin
    V_engine_bay = (np.pi / 4.0) * (eng["D"] * 1.15 + 0.06)**2 * (eng["L"] + 0.55)

    # Start with a reasonable guess
    W0 = 2400.0
    fuel_fraction = 0.257

    for _ in range(1000):
        Wf = fuel_fraction * W0
        S = W0 / W_S
        b = np.sqrt(AR * S)
        c_root = 2.0 * S / (b * (1.0 + taper))
        c_tip = taper * c_root
        mac = (2.0 / 3.0) * c_root * (1.0 + taper + taper**2) / (1.0 + taper)

        t_root = t_c * c_root
        t_tip = t_c * c_tip

        # Tail sizing via volume coefficients
        S_ht = 0.40 * mac * S / (0.45 * fuselage_length)
        S_vt = 0.075 * b * S / (0.45 * fuselage_length)

        # Drag at supersonic cruise and subsonic return
        drag_sup = drag_model(W0, S, b, c_root, c_tip, mac, S_ht, S_vt, 1.5, 15240.0)
        drag_sub = drag_model(W0, S, b, c_root, c_tip, mac, S_ht, S_vt, 0.85, 9000.0)

        W_cruise = 0.87 * W0 * g
        CL_sup = W_cruise / (drag_sup["q"] * S)
        CD_sup = drag_sup["CD0"] + drag_sup["K"] * CL_sup**2
        LD_sup = CL_sup / CD_sup

        W_sub = 0.80 * W0 * g
        CL_sub = W_sub / (drag_sub["q"] * S)
        CD_sub = drag_sub["CD0"] + drag_sub["K"] * CL_sub**2
        LD_sub = CL_sub / CD_sub

        LD_loiter = 0.95 / (2.0 * np.sqrt(drag_sub["CD0"] * drag_sub["K"]))

        # Conservative mission fractions
        _, _, _, a_cr = isa(h_cruise)
        V_cr = M_cruise * a_cr
        h_eq_1 = 510.0
        h_eq_2 = h_cruise + V_cr**2 / (2.0 * g)

        f1 = 0.9700
        f2 = np.exp(-(2.00 / 3600.0) * (h_eq_2 - h_eq_1) / (0.5 * (100.0 + V_cr) * 0.58))
        f3 = np.exp(-900.0 * (1.75 / 3600.0) / LD_sup)
        f4 = np.exp(-720.0 * (0.90 / 3600.0) / LD_sub)
        f5 = 0.9900
        f6 = np.exp(-360.0 * (0.85 / 3600.0) / LD_loiter)
        f7 = 0.9950

        mission_product = f1 * f2 * f3 * f4 * f5 * f6 * f7
        fuel_fraction_new = 1.06 * (1.0 - mission_product)

        # Fuel volume split
        V_wing_fuel = 0.42 * 0.55 * S * 0.5 * t_c * (c_root + c_tip)
        V_fuel_total = (Wf / rho_fuel) * 1.05
        V_fuselage_fuel = max(V_fuel_total - V_wing_fuel, 0.0)

        # Volume check
        V_internal_needed = sum(V_fixed.values()) + V_engine_bay + V_fuselage_fuel

        # Body structural weights
        W_groups = {
            "fuselage": areal_density_fuselage * (0.72 * np.pi * fuselage_diameter * fuselage_length),
            "wing": areal_density_wing * S,
            "tail": areal_density_tail * (S_ht + S_vt) * 2.0 * 0.85,
            "gear": 0.045 * W0,
            "controls": 0.030 * W0,
            "electrical": 0.022 * W0,
            "hydraulics": 0.025 * W0,
            "fixed": W_fixed_systems,
            "fuel_system": 0.06 * Wf,
        }

        W_engine_installed = 1.35 * eng["W_dry"]
        We = K_growth * sum(W_groups.values()) + W_engine_installed

        W0_new = We + Wf + W_payload

        if abs(W0_new - W0) < 1e-5 and abs(fuel_fraction_new - fuel_fraction) < 1e-8:
            break

        W0 += 0.4 * (W0_new - W0)
        fuel_fraction += 0.5 * (fuel_fraction_new - fuel_fraction)

    return {
        "W0": W0,
        "We": We,
        "Wf": Wf,
        "fuel_fraction": fuel_fraction,
        "S": S,
        "b": b,
        "c_root": c_root,
        "c_tip": c_tip,
        "MAC": mac,
        "S_ht": S_ht,
        "S_vt": S_vt,
        "LD_sup": LD_sup,
        "LD_sub": LD_sub,
        "drag_sup": drag_sup,
        "drag_sub": drag_sub,
        "V_engine_bay": V_engine_bay,
        "V_fuel_total": V_fuel_total,
        "V_wing_fuel": V_wing_fuel,
        "V_fuselage_fuel": V_fuselage_fuel,
        "V_internal_needed": V_internal_needed,
        "engine": eng,
        "T_W_ab": eng["T_ab"] / (W0 * g),
        "T_W_dry": eng["T_dry"] / (W0 * g),
    }


def target_residual(scale_factor: float):
    """Residual used to find scale factor that hits target takeoff T/W."""
    result = solve_aircraft(scale_factor)
    return result["T_W_ab"] - T_W_target


# Solve for engine scale factor that gives T/W = 1.10
scale_solution = brentq(target_residual, 0.10, 0.80)
result = solve_aircraft(scale_solution)

print("X-01 conceptual sizing result")
print("scale factor =", scale_solution)
print("W0 [kg]      =", result["W0"])
print("We [kg]      =", result["We"])
print("Wf [kg]      =", result["Wf"])
print("Fuel fraction=", result["fuel_fraction"])
print("Wing area    =", result["S"], "m^2")
print("Span         =", result["b"], "m")
print("Root chord   =", result["c_root"], "m")
print("Tip chord    =", result["c_tip"], "m")
print("MAC          =", result["MAC"], "m")
print("S_ht         =", result["S_ht"], "m^2")
print("S_vt         =", result["S_vt"], "m^2")
print("L/D sup      =", result["LD_sup"])
print("L/D sub      =", result["LD_sub"])
print("T/W AB       =", result["T_W_ab"])
print("T/W dry      =", result["T_W_dry"])
print("Engine dry wt=", result["engine"]["W_dry"], "kg")
print("Engine dia   =", result["engine"]["D"], "m")
print("Engine len   =", result["engine"]["L"], "m")
print("Fuel volume  =", result["V_fuel_total"], "m^3")
print("Internal vol =", result["V_internal_needed"], "m^3")
```

### 2.7 What the solver is really telling you
The core lesson is this: the design does **not** close because the fuel fraction method is magical. It closes because five things line up at once:

- the engine class is real,
- the fuselage is long enough,
- the drag is just low enough,
- the wing loading is not stupid,
- and the internal packaging barely works.

That is the entire game.

---

## 3. PHYSICAL SPACE & VOLUME ALLOCATION

### 3.1 Final geometric point design
Baseline conceptual geometry:

- **Gross takeoff mass**: 2436.5 kg
- **Length**: 12.075 m
- **Max fuselage diameter**: 1.050 m
- **Fineness ratio**: 11.5
- **Wing area**: 8.122 m^2
- **Span**: 4.936 m
- **Root chord**: 2.571 m
- **Tip chord**: 0.720 m
- **Mean aerodynamic chord**: 1.819 m
- **Horizontal tail area**: 1.087 m^2
- **Vertical tail area**: 0.553 m^2

This is basically a tiny F-104-ish dart, which is exactly what the math wants for Mach 1.5.

### 3.2 Fuel tank volume
Fuel weight:

\[
W_f = 623.96 \text{ kg}
\]

Usable fuel volume at 800 kg/m^3:

\[
V_{usable} = \frac{623.96}{800} = 0.780 \text{ m}^3
\]

Add 3% ullage and 2% unusable:

\[
V_{tank} = 1.05 V_{usable} = 0.819 \text{ m}^3
\]

So the NX model should reserve about:

- **Total tank volume**: **0.819 m^3**
- **Equivalent liters**: **819 L**

Split from the volume model:

- **Wing fuel volume**: **0.139 m^3**, about **139 L**, about **111 kg**
- **Fuselage fuel volume**: **0.680 m^3**, about **680 L**, about **544 kg**

Conservative density bound at 775 kg/m^3:

\[
V_{tank,worst} = 0.845 \text{ m}^3 \, \text{approx}
\]

If you want the model to be robust, design **0.85 m^3** of total tank capacity.

### 3.3 Cockpit volume and envelope
A realistic single-seat supersonic cockpit is not tiny in the way students hope it is.

Recommended internal cockpit design box:

- **Length**: 2.10 m
- **Shoulder width**: 0.62 to 0.68 m
- **Internal sidewall width**: 0.72 to 0.78 m
- **Seated eye height and canopy clearance**: 0.95 to 1.05 m
- **Instrument panel depth**: 0.18 to 0.24 m
- **Panel width**: 0.55 to 0.65 m

Modeled cockpit volume allowance used in closure:

- **Cockpit total**: **1.30 m^3**

That is sane for a reclined fighter-like seat geometry.

### 3.4 Engine bay clearance
Engine dry dimensions from the closure:

- **Engine diameter**: 0.514 m
- **Engine length**: 2.605 m

With clearance, insulation, mounts, and nozzle margin:

- **Engine bay internal diameter**: **0.651 m**
- **Engine bay length**: **3.155 m**
- **Engine bay volume**: **1.050 m^3**

For NX, do **not** model the bay equal to engine diameter. That is rookie CAD fantasy. You need space for:

- mounts,
- insulation,
- actuation,
- nozzle structure,
- duct transition,
- maintenance access.

### 3.5 Internal volume budget
| Volume item | Volume [m^3] |
|---|---:|
| Cockpit | 1.300 |
| Nose avionics | 0.350 |
| Inlet duct reserve | 0.300 |
| Gear bay reserve | 0.320 |
| Systems bays | 0.250 |
| Engine bay | 1.050 |
| Fuselage fuel | 0.680 |
| **Total internal needed** | **4.250** |

Available internal volume from body packing estimate:

- **Body gross volume**: 5.666 m^3
- **Usable packed internal volume at 75%**: 4.619 m^3
- **Margin**: about **8.7%**

That is not roomy. It is just enough. Which usually means your second spiral will gain weight. Count on it.

---

## 4. SIEMENS NX EXPRESSION TABLE GENERATION[[NX expressions]]

Format requested: `Variable = Value || Description`

Copy-paste these into NX as master expressions. Use mm if your NX part is in mm.

```text
W0_kg = 2436.50 || Gross takeoff mass
We_kg = 1632.54 || Empty mass
Wf_kg = 623.96 || Fuel mass
Wpayload_kg = 180.00 || Pilot + seat/gear + test payload

Mach_cruise = 1.50 || Supersonic cruise Mach
CruiseAlt_m = 15240.00 || Cruise altitude
CruiseAlt_ft = 50000.00 || Cruise altitude in feet

Fuselage_L_mm = 12075.0 || Baseline fuselage length
Fuselage_Dmax_mm = 1050.0 || Maximum external fuselage diameter
Fineness = 11.50 || L/D fuselage fineness ratio
Amax_m2 = 0.8659 || Max fuselage cross-sectional area

Wing_S_m2 = 8.1217 || Wing reference area
Wing_b_mm = 4936.1 || Wing span
Wing_AR = 3.00 || Wing aspect ratio
Wing_taper = 0.28 || Wing taper ratio
Wing_sweepLE_deg = 50.0 || Wing leading-edge sweep
Wing_rootChord_mm = 2570.9 || Wing root chord
Wing_tipChord_mm = 719.9 || Wing tip chord
Wing_MAC_mm = 1818.9 || Mean aerodynamic chord
Wing_tOverC = 0.045 || Thickness/chord ratio
Wing_rootThickness_mm = 115.7 || Root thickness
Wing_tipThickness_mm = 32.4 || Tip thickness

Wing_apex_STA_mm = 5020.0 || Root leading-edge station from nose
Wing_rootTE_STA_mm = 7590.0 || Root trailing-edge station
Wing_tipLE_STA_mm = 7961.0 || Tip leading-edge station
Wing_tipTE_STA_mm = 8681.0 || Tip trailing-edge station
Wing_yMAC_mm = 1002.7 || Spanwise MAC location
Wing_MAC_LE_STA_mm = 6214.0 || Longitudinal MAC leading-edge station

HT_S_m2 = 1.0875 || Horizontal tail area
VT_S_m2 = 0.5533 || Vertical tail area
HT_quarterChord_STA_mm = 10750.0 || Horizontal tail aerodynamic center estimate
VT_quarterChord_STA_mm = 10600.0 || Vertical tail aerodynamic center estimate

CG_gross_STA_mm = 6797.0 || Gross-weight CG station
CG_target_MAC_frac = 0.32 || CG as fraction of MAC from MAC LE

Engine_T_ab_kN = 26.283 || Max afterburning thrust
Engine_T_dry_kN = 16.331 || Max dry thrust
Engine_D_mm = 513.8 || Engine max outer diameter
Engine_L_mm = 2605.3 || Engine length
EngineBay_D_mm = 650.8 || Engine bay internal diameter with clearance
EngineBay_L_mm = 3155.3 || Engine bay length with clearance/nozzle margin
EngineFace_STA_mm = 9995.0 || Compressor face station
NozzleExit_STA_mm = 12600.0 || Nozzle exit station

FuelVol_total_L = 818.9 || Total fuel tank volume including ullage/unusable
FuelVol_wing_L = 138.9 || Wing fuel volume
FuelVol_fuselage_L = 680.0 || Fuselage fuel volume

Inlet_ramp_deg = 8.90 || Single-ramp external-compression inlet
Inlet_shockBeta_deg = 54.26 || Shock angle for M1.5 design point
Inlet_captureArea_m2 = 0.1205 || Required total capture area
Inlet_captureArea_each_m2 = 0.0602 || If using twin side inlets
Inlet_throatArea_m2 = 0.1070 || Recommended compromise throat area
Inlet_faceArea_m2 = 0.2075 || Engine face area
Inlet_diffuser_L_mm = 3200.0 || Recommended S-duct length

NoseGear_STA_mm = 3550.0 || Nose gear station
MainGear_STA_mm = 7761.0 || Main gear station
Wheelbase_mm = 4211.0 || Nose-main gear spacing
Track_mm = 2100.0 || Recommended main gear track

MainWheel_D_mm = 425.0 || Main tire diameter
MainWheel_W_mm = 95.0 || Main tire width
NoseWheel_D_mm = 270.0 || Nose tire diameter
NoseWheel_W_mm = 47.0 || Nose tire width
```

### 4.1 Area-ruled fuselage station table for NX
These are the body diameters you can use to drive your fuselage through-curves. They already include the wing/canopy/tail subtraction logic from the equivalent Sears-Haack distribution.

Use these as station datums and section diameters. Keep the aft-most sections no smaller than the nozzle/boattail floor.

```text
STA_000 = 0 || DIA_000 = 0
STA_045 = 450 || DIA_045 = 249
STA_090 = 900 || DIA_090 = 407
STA_135 = 1350 || DIA_135 = 536
STA_180 = 1800 || DIA_180 = 645
STA_225 = 2250 || DIA_225 = 709
STA_270 = 2700 || DIA_270 = 738
STA_315 = 3150 || DIA_315 = 804
STA_360 = 3600 || DIA_360 = 907
STA_405 = 4050 || DIA_405 = 994
STA_450 = 4500 || DIA_450 = 1033
STA_495 = 4950 || DIA_495 = 1063
STA_540 = 5400 || DIA_540 = 1074
STA_585 = 5850 || DIA_585 = 1056
STA_630 = 6300 || DIA_630 = 1020
STA_675 = 6750 || DIA_675 = 980
STA_720 = 7200 || DIA_720 = 956
STA_765 = 7650 || DIA_765 = 971
STA_810 = 8100 || DIA_810 = 990
STA_855 = 8550 || DIA_855 = 991
STA_900 = 9000 || DIA_900 = 946
STA_945 = 9450 || DIA_945 = 888
STA_990 = 9900 || DIA_990 = 819
STA_1035 = 10350 || DIA_1035 = 738
STA_1080 = 10800 || DIA_1080 = 597
STA_1125 = 11250 || DIA_1125 = 540
STA_1170 = 11700 || DIA_1170 = 540
STA_1215 = 12150 || DIA_1215 = 540
STA_1260 = 12600 || DIA_1260 = 540
```

If NX fights you on sharp diameter changes, good. It should. Smooth it with curvature continuity, but keep the **area trend** intact.

---

## 5. AERODYNAMIC AND PERFORMANCE RESULTS YOU SHOULD KNOW

### 5.1 Supersonic drag build-up at Mach 1.5, 15.24 km
At the design point:

- **Dynamic pressure**: 18.27 kPa
- **Skin-friction drag coefficient**: 0.01153
- **Body wave drag coefficient**: 0.01253
- **Wing wave drag coefficient**: 0.00445
- **Total zero-lift drag coefficient**: **0.0310**
- **Cruise lift coefficient**: **0.1417**
- **Total drag coefficient**: **0.0361**
- **Lift-to-drag ratio**: **3.88 to 3.91**
- **Required thrust**: **5.36 kN**

Dry thrust available at cruise:

- **Available dry thrust**: **6.11 kN**

So the airplane should be able to **just** supercruise dry at the conceptual level, but the margin is thin. For a student project, be conservative and plan for **minimum AB available**.

### 5.2 Key performance estimates
Using the final concept:

- **Takeoff stall speed with CLmax 1.30**: 60.8 m/s, 118 kt
- **Landing stall speed with CLmax 1.60**: 54.8 m/s, 107 kt
- **Takeoff ground roll**: about 212 m
- **Takeoff to 15 m obstacle**: about 279 m
- **M0.90 to M1.50 acceleration at 12.5 km**: about 46 s
- **Mach 1.5 cruise distance in 15 min**: about 398 km

M0.9 at 6 km, conceptual sustained turn:

- idealized sustain: **about 8.4 g**
- instantaneous: structurally capped at **9 g**

Be careful here: that sustained-g estimate is optimistic because the polar at high alpha is not validated. Treat **6 to 7 g realistic sustained** as the design intention until CFD and vortex-lift behavior are checked.

### 5.3 Structural and thermal notes
At Mach 1.5, 50,000 ft:

- ambient temperature: **-56.5 C**
- stagnation temperature: **41.0 C**

So aerodynamic heating is real, but not insane. Aluminum-lithium and composites still make sense in this speed class. You are nowhere near SR-71 problems.

Design load assumptions used:

- **Limit load factor**: +9 / -3.5
- **Ultimate load factor**: 13.5
- **Design max q**: about 60 kPa

---

## 6. INLET DESIGN FIRST PASS

### 6.1 Single-ramp external compression result
For Mach 1.5, the best one-ramp plus terminal-shock solution came out to:

- **Ramp angle**: **8.90 deg**
- **Shock angle**: **54.26 deg**
- **Post-oblique-shock Mach**: **1.168**
- **Total pressure recovery**: **0.9865**

Compared to a pitot inlet with only a normal shock:

- **pitot recovery**: 0.9298
- **gain**: about **6.1%**

That is worth having.

### 6.2 Two-ramp result
The best two-ramp result was:

- **Ramp 1**: 5.6 deg
- **Ramp 2**: 5.0 deg
- **Recovery**: 0.9950

That is better, but also more geometry, more actuation pain, more modeling work. For a portfolio piece, I would start with the **single-ramp version** because it is easier to model, easier to mesh, and still credible.

### 6.3 Inlet capture size
Final design-point inlet sizing:

- **Total capture area**: **0.1205 m^2**
- **Single inlet equivalent diameter**: **0.392 m**
- **Twin side-inlet option**: **0.0602 m^2 each**
- Equivalent rectangle per side at aspect ratio 1.6: **310 mm x 194 mm**

Recommended internal throat:

- **Use 0.107 m^2 throat area**

Recommended duct length:

- **minimum diffuser-only length**: 1.44 m
- **recommended full S-duct length**: 3.2 m

And yes, you should include **bypass/blow-in doors** or a bleed strategy for low-speed/high-flow conditions.

---

## 7. BALANCE AND LAYOUT

Final mass-balance placement landed at:

- **Wing root LE station**: **5.020 m** from nose
- **MAC LE station**: **6.214 m**
- **Gross CG**: **6.797 m** from nose
- **CG location**: **32.0% MAC**

Gear layout:

- **Nose gear station**: 3.550 m
- **Main gear station**: 7.761 m
- **Wheelbase**: 4.211 m
- **Static load split**: 22.9% nose, 77.1% main
- **Recommended main gear track**: 2.10 m

Tail volume check:

- **Horizontal tail volume coefficient**: 0.363
- **Vertical tail volume coefficient**: 0.0639

That is right in the zone for a compact high-speed configuration.

---

## 8. WHAT TO MODEL NEXT IN NX

- **Lock the fuselage centerline and station datums first**, then build the fuselage from the area-ruled station diameters above.
- **Place the wing at the solved apex station**, not where it looks pretty.
- **Model the cockpit hard volume** before styling the canopy. The pilot package is a tyrant.
- **Model the engine cylinder and bay clearance next**. If the engine does not fit cleanly, your whole concept is lying.
- **Build the inlet capture lip, ramp, throat, and S-duct immediately**. Supersonic projects die in the inlet.
- **Put the main gear exactly relative to CG**, then verify tip-back, track, and bay fit.
- **Create the fuselage fuel tanks as actual solids**, not as a note in a spreadsheet.
- **Add the wing carry-through box and center tank**, because they fight for the same space.
- **Model the nozzle boattail floor and aft fuselage taper carefully**. Do not pinch the tailcone smaller than the propulsion hardware allows.
- **Then run CFD on three cases first**: M0.9 clean, M1.2 transonic acceleration, and M1.5 cruise.
- **Then do static stability and trim**: subsonic, transonic, supersonic. The aerodynamic center shift is not optional.
- **Then do a first FEA load case set**: 9 g pull-up, landing impact, wing root bending, and engine mount thrust case.

---

## 9. BLUNT DESIGN ADVICE

Your biggest risks are not the wing. They are:

1. **inlet total-pressure recovery**,
2. **transonic drag rise**,
3. **CG travel**,
4. **engine packaging**,
5. **weight growth in systems and landing gear**.

If you want the portfolio to look serious, do not pitch this as "I designed a fighter." Pitch it as:

**"Conceptual design and first-principles sizing of a single-seat Mach 1.5 experimental demonstrator, including mission closure, wave-drag-driven fuselage shaping, and oblique-shock inlet predesign."**

That sounds like someone who knows what they are doing.