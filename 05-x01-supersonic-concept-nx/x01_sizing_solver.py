import numpy as np
from scipy.optimize import brentq

g = 9.80665
R = 287.05287
gamma = 1.4


def isa(h_m):
    if h_m < 11000.0:
        T = 288.15 - 0.0065 * h_m
        p = 101325.0 * (T / 288.15) ** 5.255877
    else:
        T = 216.65
        p = 22632.06 * np.exp(-g * (h_m - 11000.0) / (R * T))
    rho = p / (R * T)
    a = np.sqrt(gamma * R * T)
    return T, p, rho, a


def mu_sutherland(T_K):
    return 1.458e-6 * T_K ** 1.5 / (T_K + 110.4)


def cf_turbulent(Re, M):
    return 0.455 / (np.log10(Re) ** 2.58) / ((1 + 0.144 * M**2) ** 0.65)


def thrust_lapse(M, h_m, afterburner=True):
    _, _, rho, _ = isa(h_m)
    sigma = rho / 1.225
    ram = (1.0 + 0.65 * M**1.6) if afterburner else (1.0 + 0.42 * M**1.75)
    return sigma**0.85 * ram


# ----------------------------
# Top-level conceptual inputs
# ----------------------------
W_payload = 180.0
AR = 3.0
sweep_LE_deg = 50.0
taper = 0.28
t_c = 0.045
W_S = 300.0
T_W_target = 1.10
rho_fuel = 800.0
K_growth = 1.10

F404 = {
    "T_ab": 78700.0,
    "T_dry": 48900.0,
    "W_dry": 1035.0,
    "L": 4.04,
    "D": 0.889,
    "mdot": 66.0,
}

W_fixed_systems = 162.0
areal_density_fuselage = 13.0
areal_density_wing = 22.0
areal_density_tail = 20.0

V_fixed = {
    "cockpit": 1.30,
    "nose_avionics": 0.35,
    "inlet_ducts": 0.30,
    "gear_bays": 0.32,
    "systems_bays": 0.25,
}

fuselage_diameter = 1.05
fineness_ratio = 11.5
fuselage_length = fineness_ratio * fuselage_diameter
A_max = np.pi / 4.0 * fuselage_diameter**2
h_cruise = 15240.0
M_cruise = 1.5


def engine_from_scale(scale_factor):
    return {
        "T_ab": F404["T_ab"] * scale_factor,
        "T_dry": F404["T_dry"] * scale_factor,
        "mdot": F404["mdot"] * scale_factor,
        "W_dry": F404["W_dry"] * scale_factor**1.1,
        "L": F404["L"] * scale_factor**0.4,
        "D": F404["D"] * scale_factor**0.5,
    }


def drag_model(W0_kg, S_m2, b_m, c_root_m, c_tip_m, mac_m, S_ht, S_vt, M, h_m):
    T, p, rho, a = isa(h_m)
    V = M * a
    q = 0.5 * rho * V**2
    S_exposed = 0.78 * S_m2
    S_wet_wing = 2.0 * S_exposed * (1.0 + 0.25 * t_c)
    S_wet_fus = 0.72 * np.pi * fuselage_diameter * fuselage_length
    S_wet_tail = 2.05 * (S_ht + S_vt)
    S_wet_total = S_wet_fus + S_wet_wing + S_wet_tail
    Re = rho * V * fuselage_length / mu_sutherland(T)
    Cf = cf_turbulent(Re, M)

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
        "CD0": CD0,
        "K": K,
        "CD_friction": CD_friction,
        "CD_wave_body": CD_wave_body,
        "CD_wave_wing": CD_wave_wing,
        "S_wet_total": S_wet_total,
    }


def solve_aircraft(scale_factor):
    eng = engine_from_scale(scale_factor)
    V_engine_bay = (np.pi / 4.0) * (eng["D"] * 1.15 + 0.06)**2 * (eng["L"] + 0.55)
    W0 = 2400.0
    fuel_fraction = 0.257

    for _ in range(1000):
        Wf = fuel_fraction * W0
        S = W0 / W_S
        b = np.sqrt(AR * S)
        c_root = 2.0 * S / (b * (1.0 + taper))
        c_tip = taper * c_root
        mac = (2.0 / 3.0) * c_root * (1.0 + taper + taper**2) / (1.0 + taper)
        S_ht = 0.40 * mac * S / (0.45 * fuselage_length)
        S_vt = 0.075 * b * S / (0.45 * fuselage_length)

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

        V_wing_fuel = 0.42 * 0.55 * S * 0.5 * t_c * (c_root + c_tip)
        V_fuel_total = (Wf / rho_fuel) * 1.05
        V_fuselage_fuel = max(V_fuel_total - V_wing_fuel, 0.0)
        V_internal_needed = sum(V_fixed.values()) + V_engine_bay + V_fuselage_fuel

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
        "V_internal_needed": V_internal_needed,
        "engine": eng,
        "T_W_ab": eng["T_ab"] / (W0 * g),
        "T_W_dry": eng["T_dry"] / (W0 * g),
    }


def residual(scale_factor):
    return solve_aircraft(scale_factor)["T_W_ab"] - T_W_target


if __name__ == "__main__":
    sf = brentq(residual, 0.10, 0.80)
    result = solve_aircraft(sf)
    print("scale factor:", sf)
    for k, v in result.items():
        print(k, ":", v)
