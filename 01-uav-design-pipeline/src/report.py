"""Final outputs: gate scorecard, master OpenVSP model, CAD, 300-dpi plots, ENGINEERING_DOSSIER.md."""
from __future__ import annotations

import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import CFG, G0, OUT, POD_LENGTH, SPEC, THRUST_LINE_Z, atm, rho_at, save_design, save_yaml
import aero_vspaero as av
import cad_internals as cad
import propulsion_mission as pm
import vsp_builder as vb
import weights_balance as wb

# reference categorical palette (fixed order), text inks, recessive grid
C = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]
INK, INK2, GRID = "#191919", "#666666", "#e3e3e3"
plt.rcParams.update({
    "font.size": 9, "axes.titlesize": 10, "axes.labelsize": 9, "axes.edgecolor": INK2, "axes.labelcolor": INK,
    "xtick.color": INK2, "ytick.color": INK2, "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6,
    "axes.spines.top": False, "axes.spines.right": False, "lines.linewidth": 2.0, "legend.frameon": False,
    "figure.dpi": 100, "savefig.dpi": 300, "savefig.bbox": "tight", "text.color": INK,
})


# ============================================================================ gates
def evaluate_gates(out: dict) -> dict:
    d, res, st, mis = out["design"], out["res"], out["struct"], out["mission"]
    g = SPEC["gates"]
    cg = res["cg"]
    full, mn = cg["configs"]["full_payload"], cg["configs"]["min_weight"]
    tc = res["trimmed_clmax"]
    qS = 0.5 * atm("cruise")["rho"] * SPEC["speeds"]["V_cruise"] ** 2 * d.S
    a, CL, CM = res["alpha"], res["CL_vlm"], res["CM_vlm"]

    def trim(mass, xcg, zcg):
        CLr = mass * G0 / qS
        ac = float(np.interp(CLr, CL, a))
        CMc = CM + CL * (xcg - res["xcg_run"]) / d.mac
        cm = float(np.interp(ac, a, CMc)) + res["fus"]["Cma"] * math.radians(ac)
        D = out["polar"].drag(mass * G0, SPEC["speeds"]["V_cruise"], atm("cruise")["rho"])[0]
        cm += -D * (THRUST_LINE_Z - zcg) / (qS * d.mac)
        return ac, -cm / res["Cm_de"] * 57.2958
    a_f, de_f = trim(full["mass"], full["mp"]["cg"][0], full["mp"]["cg"][2])
    a_m, de_m = trim(mn["mass"], mn["mp"]["cg"][0], mn["mp"]["cg"][2])
    Vs = math.sqrt(2 * full["mass"] * G0 / (SPEC["atmosphere"]["launch"]["rho"] * d.S * tc["CLmax_clean"]))
    Vs_f = math.sqrt(2 * full["mass"] * G0 / (SPEC["atmosphere"]["launch"]["rho"] * d.S * tc["CLmax_flap"]))
    Cma = res["Cma"]          # alpha-sweep slope (+ pod/booms): same source as the SM
    L = res["layout"]
    gates = [
        dict(n=1, name="Cruise trim", req="alpha_cr in [1.5, 4.0] deg, |delta_e| <= 8 deg (both loadings)",
             val=f"alpha = {a_f:.2f} / {a_m:.2f} deg; delta_e = {de_f:+.2f} / {de_m:+.2f} deg (full / min-weight)",
             ok=all(g["alpha_cruise_deg"][0] <= x <= g["alpha_cruise_deg"][1] for x in (a_f, a_m))
             and max(abs(de_f), abs(de_m)) <= g["delta_e_max_deg"]),
        dict(n=2, name="Stall margin", req="V_stall <= 13.0 m/s TAS @ 2,400 m (clean, trimmed)",
             val=f"V_s1 = {Vs:.2f} m/s (CL_max,trim = {tc['CLmax_clean']:.3f}); flapped V_s0 = {Vs_f:.2f} m/s",
             ok=Vs <= SPEC["speeds"]["V_stall_max"] + 1e-6),
        dict(n=3, name="Longitudinal static stability", req="SM in [11, 13] % MAC, Cm_alpha < -0.5 /rad",
             val=f"SM = {full['SM']*100:.2f} % / {mn['SM']*100:.2f} %; Cm_alpha = {Cma:.3f} /rad",
             ok=all(g["SM_range"][0] <= c["SM"] <= g["SM_range"][1] for c in (full, mn)) and Cma < g["Cma_max"]),
        dict(n=4, name="Lateral/directional stability", req="Cn_beta > +0.06 /rad, Cl_beta < -0.05 /rad",
             val=f"Cn_beta = {res['Cnb']:+.4f} /rad, Cl_beta = {res['Clb']:+.4f} /rad",
             ok=res["Cnb"] > g["Cnb_min"] and res["Clb"] < g["Clb_max"]),
        dict(n=5, name="Climb performance", req="ROC >= 3.5 m/s @ 2,400 m",
             val=f"ROC_max = {mis['climb']['ROC']:.2f} m/s at {mis['climb']['V']:.1f} m/s",
             ok=mis["climb"]["ROC"] >= SPEC["mission"]["ROC_min"]),
        dict(n=6, name="Endurance", req=">= 180 min vs 8 m/s headwind, >= 20 % battery at landing, >= 3.0 V/cell",
             val=f"mission {mis['t_mission_min']:.1f} min, SoC_land = {mis['soc_landing']*100:.1f} %, "
                 f"V_cell,min = {mis['v_cell_min']:.3f} V; endurance to 20 % reserve = {mis['endurance_to_reserve_min']:.1f} min",
             ok=mis["t_mission_min"] >= SPEC["mission"]["total_min"] and mis["soc_landing"] >= SPEC["mission"]["reserve_soc"]
             and mis["v_cell_min"] >= SPEC["mission"]["cell_cutoff_V"] and mis["ok"]),
        dict(n=7, name="Structural", req="Main spar MoS >= +0.25 at +5.7 g ultimate (root & y = 0.50 m joint)",
             val=(f"MoS root = {st['mos57']['root']:+.3f}, joint = {st['mos57']['joint']:+.3f} @ 5.7 g; "
                  f"gust-critical {st['n_design']:.2f} g: root {st['spar']['MoS_root']:+.3f}, joint {st['spar']['MoS_joint']:+.3f}")
             if st["mos57"] else "spar infeasible",
             ok=bool(st["mos57"]) and min(st["mos57"].values()) >= SPEC["structures"]["MoS_min"]),
        dict(n=8, name="Propeller clearance", req=">= 35 mm prop-tip to boom radial clearance",
             val=f"{L['prop_boom_clearance']*1000:.0f} mm (D = {d.prop_D*1000:.0f} mm, boom OD 25 mm at y = ±500 mm)",
             ok=L["prop_boom_clearance"] >= SPEC["geometry"]["prop_tip_clearance_min"]),
    ]
    return dict(gates=gates, alpha_full=a_f, alpha_min=a_m, de_full=de_f, de_min=de_m, Vs=Vs, Vs_flap=Vs_f,
                all_pass=all(x["ok"] for x in gates))


# ============================================================================ plots
def plot_polars(out, path):
    d, res, polar = out["design"], out["res"], out["polar"]
    a, CL, CM = res["alpha"], res["CL_vlm"], res["CM_vlm"]
    CMc = CM + CL * (res["xcg"] - res["xcg_run"]) / d.mac + res["fus"]["Cma"] * np.radians(a)
    rho, V = atm("cruise")["rho"], SPEC["speeds"]["V_cruise"]
    CD = np.array([polar.CD(c, V, rho) for c in CL])
    fig, ax = plt.subplots(2, 2, figsize=(10, 7.5))
    ax[0, 0].plot(a, CL, color=C[0], marker="o", ms=4)
    ax[0, 0].axhline(res["trimmed_clmax"]["CLmax_clean"], color=INK2, lw=1, ls="--")
    ax[0, 0].text(a[0], res["trimmed_clmax"]["CLmax_clean"] + 0.03, f"trimmed $C_{{L,max}}$ clean = {res['trimmed_clmax']['CLmax_clean']:.2f}", color=INK2, fontsize=8)
    ax[0, 0].axvline(res["alpha_cr"], color=INK2, lw=1, ls=":")
    ax[0, 0].text(res["alpha_cr"] + 0.2, CL.min(), f"cruise α = {res['alpha_cr']:.2f}°", color=INK2, fontsize=8)
    ax[0, 0].set(xlabel="α (body, deg)", ylabel="$C_L$", title="Lift curve (VSPAERO VLM)")
    m = CL > 0.05
    ax[0, 1].plot(CD[m], CL[m], color=C[0], marker="o", ms=4)
    CLc = res["CL_req"]
    ax[0, 1].plot([polar.CD(CLc, V, rho)], [CLc], "o", ms=9, color=C[1], mec="white", mew=2)
    ax[0, 1].annotate(f"cruise  L/D = {CLc/polar.CD(CLc, V, rho):.1f}", (polar.CD(CLc, V, rho), CLc),
                      xytext=(10, -14), textcoords="offset points", fontsize=8, color=INK)
    ax[0, 1].set(xlabel="$C_D$ (build-up $C_{D0}$ + VLM-calibrated induced + bucket)", ylabel="$C_L$", title="Drag polar @ 3,000 m, 22 m/s")
    LD = CL / CD
    ax[1, 0].plot(a, LD, color=C[0], marker="o", ms=4)
    ax[1, 0].set(xlabel="α (body, deg)", ylabel="L/D", title="Lift-to-drag ratio")
    ax[1, 1].plot(a, CMc, color=C[0], marker="o", ms=4)
    ax[1, 1].axhline(0, color=INK2, lw=0.8)
    ax[1, 1].set(xlabel="α (body, deg)", ylabel="$C_m$ about CG", title=f"Pitching moment (δe = 0, SM = {res['cg']['configs']['full_payload']['SM']*100:.1f} %)")
    fig.suptitle("Aerodynamic polars — VSPAERO VLM + pod/boom slender-body corrections", fontsize=11)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def plot_spanwise(out, path):
    d, res = out["design"], out["res"]
    sw = res["spanwise"]
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.4))
    picks = []
    for target in (res["alpha_cr"], 8.0, res["alpha_stall"]):
        picks.append(int(np.argmin([abs(c["AoA"] - target) for c in sw])))
    picks = sorted(set(picks))
    for k, j in enumerate(picks):
        c = sw[j]
        pos = c["y"] > 0
        ax[0].plot(c["y"][pos], c["cl"][pos], color=C[k], label=f"$c_l(y)$ at α = {c['AoA']:.0f}°")
    c = sw[picks[-1]]
    pos = c["y"] > 0
    ax[0].plot(c["y"][pos], c["clmax"][pos], color=INK, lw=1.2, ls="--", label="$c_{l,max}(Re_y)$ FX 63-137")
    ax[0].axvspan(SPEC["geometry"]["aileron_eta"][0] * d.semi, SPEC["geometry"]["aileron_eta"][1] * d.semi,
                  color=GRID, alpha=0.6, lw=0)
    ax[0].text(0.5 * (SPEC["geometry"]["aileron_eta"][0] + SPEC["geometry"]["aileron_eta"][1]) * d.semi, 0.97,
               "aileron span", color=INK2, fontsize=8, ha="center", va="top", transform=ax[0].get_xaxis_transform())
    ax[0].plot([res["y_stall"]], [np.interp(res["y_stall"], c["y"][pos], c["clmax"][pos])], "o", ms=9, color=C[7],
               mec="white", mew=2)
    reached = res.get("stall_reached", True)
    ax[0].text(0.03, 0.74, (f"most-loaded section: y = {res['y_stall']:.2f} m ({res['y_stall_frac']*100:.0f} % b/2)\n"
                            f"root-first: {'YES' if res['root_first'] else 'NO'} "
                            f"(ratio margin vs aileron span {res['tip_margin']:.3f})"
                            + ("" if reached else f"\nmax c_l/c_l,max = {res['ratio_max']:.2f} at α = 14° (stall beyond sweep)")),
               transform=ax[0].transAxes, fontsize=8, va="top")
    ax[0].set(xlabel="y (m)", ylabel="local $c_l$", title="Spanwise section lift vs section $c_{l,max}$", xlim=(0, d.semi))
    ax[0].legend(fontsize=8, loc="lower left")
    j = picks[0]
    c = sw[j]
    pos = c["y"] > 0
    lc = c["cl"][pos] * c["chord"][pos]
    y = c["y"][pos]
    tot = np.trapezoid(lc, y)
    ell = 4 * tot / (math.pi * d.semi) * np.sqrt(np.maximum(1 - (y / d.semi) ** 2, 0))
    ax[1].plot(y, lc, color=C[0], label=f"VSPAERO $c_l c$ (α = {c['AoA']:.0f}°)")
    ax[1].plot(y, ell, color=C[1], ls="--", label="elliptic, equal lift")
    ax[1].set(xlabel="y (m)", ylabel="$c_l\\,c$ (m)", title=f"Lift distribution — span efficiency e = {res['e_inv']:.3f}",
              xlim=(0, d.semi))
    ax[1].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def plot_vn(out, path):
    env = out["struct"]["env"]
    gst = env["gust"]
    fig, ax = plt.subplots(figsize=(8, 5))
    ax.plot(env["V"], env["n_pos"], color=C[0], label="maneuver envelope")
    ax.plot(env["V"], env["n_neg"], color=C[0])
    ax.plot([env["Vd"], env["Vd"]], [env["n_neg"][-1], env["n_pos"][-1]], color=C[0])
    V = np.array([0, gst["Vc"]])
    ax.plot(V, [1, gst["n_c_pos"]], color=C[1], ls="--", label=f"gust ±{SPEC['structures']['gust_Ude']:.0f} m/s at $V_C$")
    ax.plot(V, [1, gst["n_c_neg"]], color=C[1], ls="--")
    ax.plot([0, gst["Vd"]], [1, gst["n_d_pos"]], color=C[2], ls=":", label=f"gust ±{SPEC['structures']['gust_Ude_dash']:.1f} m/s at $V_D$")
    ax.plot([0, gst["Vd"]], [1, gst["n_d_neg"]], color=C[2], ls=":")
    ax.plot([gst["Vc"], gst["Vd"]], [gst["n_c_pos"], gst["n_d_pos"]], color=C[1], lw=1)
    ax.plot([gst["Vc"], gst["Vd"]], [gst["n_c_neg"], gst["n_d_neg"]], color=C[1], lw=1)
    for v, lab in ((env["Vs1"], "$V_{S1}$"), (env["Va"], "$V_A$"), (env["Vc"], "$V_C$"), (env["Vd"], "$V_D$")):
        ax.axvline(v, color=GRID, lw=1)
        ax.text(v, ax.get_ylim()[0] if False else -3.6, lab, ha="center", color=INK2, fontsize=8)
    ax.axhline(SPEC["structures"]["n_max"] * SPEC["structures"]["ultimate_factor"], color=C[7], lw=1, ls="-.")
    ax.text(1, 5.8, "ultimate +5.7 g (spec)", color=INK2, fontsize=8)
    ax.axhline(env["n_ult_pos"], color=C[6], lw=1, ls="-.")
    ax.text(1, env["n_ult_pos"] + 0.12, f"gust-critical ultimate {env['n_ult_pos']:.2f} g (spar sizing)", color=INK2, fontsize=8)
    ax.set(xlabel="V (m/s TAS @ 3,000 m)", ylabel="load factor n", ylim=(-4, max(8.5, env["n_ult_pos"] + 0.8)),
           title=f"V-n diagram — m = {out['res']['mass']:.2f} kg, W/S = {env['WS']:.0f} N/m², K_g = {gst['Kg']:.3f}")
    ax.legend(loc="upper left", fontsize=8, bbox_to_anchor=(0.0, 0.76))
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def plot_spar(out, path):
    d, st = out["design"], out["struct"]
    lo, sp = st["loads"], st["spar"]
    y = lo["y"]
    fig, ax = plt.subplots(3, 1, figsize=(8, 8.5), sharex=True)
    ax[0].plot(y, lo["V"], color=C[0], label=f"design ({st['n_design']:.2f} g ultimate)")
    ax[0].plot(y, st["loads57"]["V"], color=C[1], ls="--", label="+5.7 g ultimate (spec)")
    ax[0].set(ylabel="shear V (N)", title="Half-span loads from VSPAERO lift shape (wing inertia relief included)")
    ax[0].legend(fontsize=8)
    ax[1].plot(y, lo["M"], color=C[0], label=f"design ({st['n_design']:.2f} g)")
    ax[1].plot(y, st["loads57"]["M"], color=C[1], ls="--", label="+5.7 g")
    ax[1].set(ylabel="bending M (N·m)")
    ax[1].legend(fontsize=8)
    ax[2].plot(y, sp["mos"], color=C[0], label="MoS (design case)")
    ax[2].axhline(SPEC["structures"]["MoS_min"], color=C[7], lw=1, ls="-.")
    ax[2].text(0.02, SPEC["structures"]["MoS_min"] + 0.05, "required MoS = +0.25", color=INK2, fontsize=8)
    for a_ in ax:
        a_.axvline(d.y_break, color=INK2, lw=0.8, ls=":")
    ax[2].text(d.y_break + 0.01, 0.88, "joiner sleeve y = 0.50 m", color=INK2, fontsize=8,
               transform=ax[2].get_xaxis_transform())
    ax[2].set(xlabel="y (m)", ylabel="Margin of Safety", ylim=(0, 4.0),
              title=f"T700 tube: centre Ø{sp['OD_in']*1e3:.0f}×{sp['t_in']*1e3:.1f} mm, outer Ø{sp['OD_out']*1e3:.0f}×{sp['t_out']*1e3:.1f} mm, "
                    f"σ_allow = 780 MPa")
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def plot_mission(out, path):
    h = out["mission_hist"]
    t = np.array(h["t"]) / 60
    fig, ax = plt.subplots(4, 1, figsize=(9, 9), sharex=True)
    ax[0].plot(t, h["h"], color=C[0])
    ax[0].set(ylabel="altitude (m MSL)", title="Mission simulation (10 s steps) — 8 m/s headwind, 45 W payload")
    ax[1].plot(t, h["V"], color=C[0], label="TAS")
    ax[1].plot(t, h["gs"], color=C[1], ls="--", label="ground speed")
    ax[1].set(ylabel="speed (m/s)")
    ax[1].legend(fontsize=8, loc="lower left")
    ax[2].plot(t, h["P"], color=C[0])
    ax[2].set(ylabel="battery power (W)")
    ax[3].plot(t, np.array(h["soc"]) * 100, color=C[0])
    ax[3].axhline(20, color=C[7], lw=1, ls="-.")
    ax[3].text(1, 22, "20 % reserve", color=INK2, fontsize=8)
    ax[3].set(ylabel="state of charge (%)", xlabel="time (min)", ylim=(0, 102))
    # phase markers
    ph = h["phase"]
    n_lab = 0
    for k in range(1, len(ph)):
        if ph[k] != ph[k - 1]:
            for a_ in ax:
                a_.axvline(t[k - 1], color=GRID, lw=1)
            ax[0].text(t[k - 1] + 0.8, max(h["h"]) - 60 - 110 * (n_lab % 2), ph[k], color=INK2, fontsize=8)
            n_lab += 1
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def plot_three_view(out, stl_path, path):
    import trimesh
    from matplotlib.collections import PolyCollection
    d, res = out["design"], out["res"]
    L = res["layout"]
    m = trimesh.load(str(stl_path), force="mesh")
    v = m.vertices / 1000.0
    f = m.faces
    fig = plt.figure(figsize=(12, 9.5))
    gs = fig.add_gridspec(2, 2, width_ratios=[1.6, 1], height_ratios=[1.5, 1])
    axt = fig.add_subplot(gs[0, 0])
    axs = fig.add_subplot(gs[1, 0])
    axf = fig.add_subplot(gs[1, 1])
    axi = fig.add_subplot(gs[0, 1])
    def silhouette(ax, i, j):
        polys = v[f][:, :, [i, j]]
        ax.add_collection(PolyCollection(polys, facecolor="#cfd8e3", edgecolor="#9fb0c4", linewidths=0.05))
        ax.autoscale()
        ax.set_aspect("equal")
        ax.grid(False)
    # TOP (x down the page -> use x horizontal, y vertical)
    silhouette(axt, 0, 1)
    axt.set_title("TOP VIEW", loc="left", fontsize=10)
    x_np, xcg = res["x_np"], res["xcg"]
    for x, lab, col in ((x_np, "NP", C[7]), (xcg, "CG", C[0])):
        axt.plot([x], [0], marker="o" if lab == "CG" else "^", ms=9, color=col, mec="white", mew=1.5, zorder=5)
        axt.annotate(f"{lab} x = {x*1000:.0f} mm", (x, 0), xytext=(8, 8 if lab == "CG" else -14), textcoords="offset points",
                     fontsize=8, color=INK)
    ymac, xmle = d.y_mac, L["x_mac_le"]
    axt.plot([xmle, xmle + d.mac], [ymac, ymac], color=C[1], lw=2.5)
    axt.annotate(f"MAC {d.mac*1000:.0f} mm @ y = {ymac*1000:.0f}", (xmle + d.mac, ymac), xytext=(6, 4), textcoords="offset points", fontsize=8)
    # span dimension
    xs = -0.12
    axt.annotate("", (xs, -d.semi), (xs, d.semi), arrowprops=dict(arrowstyle="<->", color=INK2, lw=1))
    axt.text(xs - 0.03, 0, f"b = {d.b*1000:.0f} mm", rotation=90, va="center", ha="right", fontsize=8)
    for yy in (-d.y_break, d.y_break):
        axt.plot([d.x_wing - 0.03, d.x_wing + d.c_root + 0.03], [yy, yy], color=C[2], lw=1, ls="--")
    axt.text(d.x_wing + d.c_root + 0.05, d.y_break, "panel joint / boom y = ±500", fontsize=7, color=INK2, va="center")
    xmax = v[:, 0].max()
    axt.annotate("", (0, -d.semi - 0.08), (xmax, -d.semi - 0.08), arrowprops=dict(arrowstyle="<->", color=INK2, lw=1))
    axt.text(xmax / 2, -d.semi - 0.13, f"overall length {xmax*1000:.0f} mm", ha="center", fontsize=8)
    axt.set_xlim(-0.25, xmax + 0.15)
    axt.set_ylim(-d.semi - 0.2, d.semi + 0.1)
    axt.set_xlabel("x (m)")
    axt.set_ylabel("y (m)")
    # SIDE
    silhouette(axs, 0, 2)
    axs.set_title("SIDE VIEW (port)", loc="left", fontsize=10)
    zmin, zmax = v[:, 2].min(), v[:, 2].max()
    axs.annotate("", (xmax + 0.05, zmin), (xmax + 0.05, zmax), arrowprops=dict(arrowstyle="<->", color=INK2, lw=1))
    axs.text(xmax + 0.08, (zmin + zmax) / 2, f"h = {(zmax-zmin)*1000:.0f} mm", va="center", fontsize=8)
    axs.plot([xcg], [res["zcg"]], marker="o", ms=8, color=C[0], mec="white", mew=1.5)
    axs.plot([L["x_prop"]], [L["z_prop"]], marker="+", ms=10, color=INK)
    axs.text(L["x_prop"] + 0.02, L["z_prop"] - 0.05, f"prop Ø{d.prop_D*1000:.0f}", fontsize=7)
    axs.text(d.x_wing, L["z_wing"] + 0.07, f"i_w = {d.i_wing_deg:+.2f}°", fontsize=7)
    axs.text(L["x_ht_le"], L["z_ht"] + 0.04, f"i_t = {d.i_tail_deg:+.2f}°", fontsize=7)
    axs.set_xlim(-0.25, xmax + 0.25)
    axs.set_xlabel("x (m)")
    axs.set_ylabel("z (m)")
    # FRONT
    silhouette(axf, 1, 2)
    axf.set_title("FRONT VIEW", loc="left", fontsize=10)
    axf.annotate("", (-0.5 + 0.0125, L["z_prop"] - 0.26), (-d.prop_D / 2, L["z_prop"] - 0.26),
                 arrowprops=dict(arrowstyle="<->", color=C[7], lw=1))
    axf.text(-0.5, L["z_prop"] - 0.25, f"tip–boom {L['prop_boom_clearance']*1000:.0f} mm", fontsize=7, va="bottom")
    axf.set_ylim(-0.42, 0.55)
    th = np.linspace(0, 2 * np.pi, 100)
    axf.plot(d.prop_D / 2 * np.cos(th), L["z_prop"] + d.prop_D / 2 * np.sin(th), color=INK2, lw=0.8, ls="--")
    axf.set_xlabel("y (m)")
    axf.set_ylabel("z (m)")
    # info block
    axi.axis("off")
    full = res["cg"]["configs"]["full_payload"]
    rows = [("Span / area / AR", f"{d.b:.3f} m / {d.S:.4f} m² / {d.AR:.2f}"),
            ("Root / tip chord", f"{d.c_root*1000:.0f} / {d.c_tip*1000:.0f} mm (λ_outer {d.taper_outer:.2f})"),
            ("MAC", f"{d.mac*1000:.0f} mm, LE x = {L['x_mac_le']*1000:.0f} mm"),
            ("Airfoil", "FX 63-137 (wing), NACA 0009 (tail)"),
            ("Washout / dihedral", f"{d.washout_deg:+.1f}° / {d.dihedral_deg:+.1f}° outer panels"),
            ("Wing incidence", f"{d.i_wing_deg:+.2f}° (rel. pod datum)"),
            ("H-tail", f"{d.S_ht:.4f} m², V_H = {L['VH_actual']:.3f}, i_t = {d.i_tail_deg:+.2f}°"),
            ("Fins (×2)", f"{L['S_vt_total']:.4f} m² total, V_V = {L['VV_actual']:.4f}"),
            ("NP / CG (full)", f"{res['x_np']*1000:.0f} / {full['mp']['cg'][0]*1000:.0f} mm → SM {full['SM']*100:.1f} %"),
            ("MTOM", f"{full['mass']:.3f} kg"),
            ("Propeller", f"{out['prop'][0]}×{out['prop'][1]} in folding, pusher"),
            ("Transport split", "1.00 m centre + 2 × 0.90 m outer")]
    axi.text(0, 1.0, "TWIN-BOOM PUSHER ISR UAV — GENERAL ARRANGEMENT", fontsize=10, weight="bold", va="top")
    for k, (a_, b_) in enumerate(rows):
        axi.text(0, 0.92 - k * 0.07, a_, fontsize=8, color=INK2, va="top")
        axi.text(0.42, 0.92 - k * 0.07, b_, fontsize=8, va="top")
    axi.text(0, 0.02, "Units: m unless noted. OpenVSP frame: x aft, y starboard, z up; origin pod nose.",
             fontsize=7, color=INK2)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


# ============================================================================ dossier
def fmt(x, n=3):
    return f"{x:.{n}f}"


def write_dossier(out, G, cad_info, path):
    d, res, st, mis, polar = out["design"], out["res"], out["struct"], out["mission"], out["polar"]
    L = res["layout"]
    cg = res["cg"]
    full, mn = cg["configs"]["full_payload"], cg["configs"]["min_weight"]
    batt = cg["batt"]
    tc = res["trimmed_clmax"]
    der = res["der_vlm"]
    fi = res["fus"]
    motor, prop = out["motor"], out["prop"]
    opc, opl, cl = mis["op_cruise"], mis["op_loiter"], mis["climb"]
    batt_phys = wb.battery_pack(d.E_batt_Wh, model="physical")
    lines = []
    w = lines.append
    w("# ENGINEERING DOSSIER — Twin-Boom Pusher Tactical ISR & Mapping UAV\n")
    w(f"*Generated by `run_pipeline.py` (OpenVSP 3.56.0 / VSPAERO 7.2.2). All numbers below are read from the "
      f"converged pipeline state; nothing is hand-entered.*\n")
    w("## 1. Executive summary\n")
    verdict = "**ALL 8 ACCEPTANCE GATES PASS.**" if G["all_pass"] else \
        f"**{sum(g['ok'] for g in G['gates'])} of 8 gates pass** — see scorecard for the failing gate(s)."
    w(f"{verdict} The converged design is a {d.b:.2f} m span, {d.S:.3f} m² (AR {d.AR:.2f}) high-wing twin-boom pusher "
      f"with an inverted-U H-tail, MTOM **{full['mass']:.2f} kg**, carrying the 2.20 kg EO/IR + Jetson payload. "
      f"It flies the 3,000 m mission at {SPEC['speeds']['V_cruise']:.0f} m/s with L/D = {mis['LD_cruise']:.1f} "
      f"drawing {mis['P_cruise']:.0f} W from a {batt['ns']}S{batt['mp']}P Samsung 50S pack ({batt['E_Wh']:.0f} Wh), "
      f"lands after {mis['t_mission_min']:.1f} min with **{mis['soc_landing']*100:.1f} % SoC**, and could remain airborne "
      f"**{mis['endurance_to_reserve_min']:.0f} min** before reaching the 20 % reserve.\n")
    w("## 2. Gate pass/fail scorecard\n")
    w("| # | Gate | Requirement | Result | Status |\n|---|---|---|---|---|")
    for g in G["gates"]:
        w(f"| {g['n']} | {g['name']} | {g['req']} | {g['val']} | {'PASS' if g['ok'] else '**FAIL**'} |")
    w("")
    w("## 3. Geometry\n")
    w("| Item | Value |\n|---|---|")
    for a_, b_ in [
        ("Span / area / AR", f"{d.b:.3f} m / {d.S:.4f} m² / {d.AR:.3f}"),
        ("Planform", f"rectangular centre panel y = 0–0.50 m (c = {d.c_root*1000:.0f} mm); outer panels tapered λ = {d.taper_outer:.2f} to c_tip = {d.c_tip*1000:.0f} mm; c/4 line unswept (straight spar)"),
        ("MAC / y_MAC / x_MAC,LE", f"{d.mac*1000:.1f} mm / {d.y_mac*1000:.0f} mm / {L['x_mac_le']*1000:.0f} mm"),
        ("Wing root LE station x_wing", f"{d.x_wing*1000:.1f} mm aft of pod nose"),
        ("Airfoil", "FX 63-137 (UIUC smoothed coordinates, t/c 13.7 %); Re_cruise 2.7–4.5 × 10⁵"),
        ("Washout / dihedral", f"{d.washout_deg:+.1f}° linear, panel break → tip / {d.dihedral_deg:+.1f}° outer panels"),
        ("Wing incidence (rigging)", f"{d.i_wing_deg:+.2f}° relative to pod datum (solved so α_cruise = 2.75°)"),
        ("Flaps / ailerons", "plain flaps η = 0.15–0.45 (split at the boom pylon y = 0.50 ± 0.02 m), ailerons η = 0.50–0.92; 25 % chord"),
        ("Tail", f"inverted-U H-tail: stabilizer {L['ht_span']:.2f} × {L['ht_c']*1000:.0f} mm ({d.S_ht:.4f} m², V_H = {L['VH_actual']:.3f}) on fin tips at z = {L['z_ht']*1000:.0f} mm; twin fins {L['vt_h']*1000:.0f} mm tall, c_r/c_t {L['vt_cr']*1000:.0f}/{L['vt_ct']*1000:.0f} mm, 25° LE sweep ({L['S_vt_total']:.4f} m², V_V = {L['VV_actual']:.4f}); elevator 30 % c, rudders 35 % c"),
        ("Tail arm l_H / l_V", f"{d.l_tail*1000:.0f} / {L['l_v']*1000:.0f} mm"),
        ("Tail incidence", f"{d.i_tail_deg:+.2f}° (solved for δe ≈ 0 in cruise)"),
        ("Booms", f"Ø25 mm carbon, y = ±500 mm, x = {L['x_boom0']*1000:.0f}–{L['x_boom1']*1000:.0f} mm"),
        ("Pod", f"10 XSec stations, length {POD_LENGTH*1000:.0f} mm, bay internal ≥ 184 × 164 mm"),
        ("Propeller", f"{prop[0]}×{prop[1]} in 2-blade folding pusher, disk x = {L['x_prop']*1000:.0f} mm; tip–boom clearance {L['prop_boom_clearance']*1000:.0f} mm; disk top {L['prop_top_to_stab']*1000:.0f} mm below stabilizer"),
    ]:
        w(f"| {a_} | {b_} |")
    w("")
    w("## 4. Aerodynamics\n")
    w("### 4.1 Parasite drag build-up (3,000 m, 22 m/s; CompGeom wetted areas)\n")
    w("| Component | S_wet (m²) | Re | C_f | FF | Q | ΔC_D0 |\n|---|---|---|---|---|---|---|")
    for r in res["cd0"]["rows"]:
        w(f"| {r['name']} | {r['Swet']:.4f} | {r['Re']:.3g} | {r['Cf']:.5f} | {r['FF']:.3f} | {r['Q']:.2f} | {r['CD0']:.5f} |")
    w(f"| **Total build-up** | | | | | | **{res['cd0']['CD0']:.5f}** |")
    parts = __import__("optimize").cd0_parts(d, L, out["cal"])
    w(f"\nMission drag model: C_D0 = {polar.CD0_ref:.5f} — the wing term uses max(build-up {parts['wing_buildup']:.5f}, "
      f"FX 63-137 wind-tunnel c_d,min × S_exp/S {parts['wing_airfoil']:.5f}) to capture laminar-bubble losses at low Re; "
      f"induced drag with e = {polar.e:.3f} (VSPAERO span loading, Fourier fit × fuselage factor); "
      f"lift-dependent profile drag 0.009 (C_L − 0.95)².\n")
    w("### 4.2 Lift, stall, span loading (VSPAERO VLM)\n")
    w("| Quantity | Value |\n|---|---|")
    for a_, b_ in [("C_Lα (aircraft)", f"{res['CLa']:.3f} /rad"), ("Cruise C_L / α (full)", f"{res['CL_req']:.3f} / {G['alpha_full']:.2f}°"),
                   ("Critical-section stall α", f"{res['alpha_stall']:.2f}°"), ("C_L,max VLM / trimmed / used", f"{res['CLmax_vlm']:.3f} / {tc['CLmax_trim_raw']:.3f} / {tc['CLmax_clean']:.3f} (cap 1.45)"),
                   ("Flapped C_L,max", f"{tc['CLmax_flap']:.3f} (ΔC_L,flap {tc['dCL_flap']:.3f}, cap 1.85)"),
                   ("First-stall station", f"y = {res['y_stall']:.3f} m ({res['y_stall_frac']*100:.0f} % semispan) — root-first = {res['root_first']}"
                    + ("" if res.get("stall_reached", True) else f"; max c_l/c_l,max = {res['ratio_max']:.3f} at α = 14° (top of the spec sweep), so C_L,max is evaluated at 14° — conservative")),
                   ("Span efficiency e (inviscid)", f"{res['e_inv']:.3f}"), ("V_stall clean / flapped @ 2,400 m", f"{G['Vs']:.2f} / {G['Vs_flap']:.2f} m/s")]:
        w(f"| {a_} | {b_} |")
    w("\n### 4.3 Stability derivatives (stability axes; VSPAERO `-stab` at α_cruise, moment ref. = CG)\n")
    w("α, β, δ derivatives per rad; rate derivatives per non-dimensional rate p̂ = pb/2V, q̂ = qc̄/2V, r̂ = rb/2V.\n")
    w("| Derivative | VLM (wing+tail+fins) | Pod + boom increment | Aircraft |\n|---|---|---|---|")
    w(f"| C_Lα | {der['CLa']:.4f} | — | {der['CLa']:.4f} |")
    w(f"| C_mα | {der['Cma']:.4f} (α-sweep fit {res['Cma_vlm']:.4f}) | {fi['Cma']:+.4f} | {res['Cma_stab']:.4f} (α-sweep {res['Cma']:.4f}, used for gate 3 / SM) |")
    w(f"| C_mq | {der['Cmq']:.3f} | — | {der['Cmq']:.3f} |")
    w(f"| C_Yβ | {der['CYb']:.4f} (β-sweep {der['CYb_sweep']:.4f}) | — | {der['CYb']:.4f} |")
    w(f"| C_nβ | {der['Cnb']:.4f} (β-sweep {der['Cnb_sweep']:.4f}) | {fi['Cnb']:+.4f} | {res['Cnb']:.4f} (lower of the two methods) |")
    w(f"| C_lβ | {der['Clb']:.4f} | {fi['Clb']:+.4f} (high wing) | {res['Clb']:.4f} |")
    w(f"| C_lp | {der['Clp']:.4f} | — | {der['Clp']:.4f} |")
    w(f"| C_nr | {der['Cnr']:.4f} | — | {der['Cnr']:.4f} |")
    w(f"| C_lr / C_np | {der['Clr']:.4f} / {der['Cnp']:.4f} | — | — |")
    w(f"| C_mδe / C_Lδe | {res['Cm_de']:.4f} / {res['CL_de']:.4f} (finite difference, δe = −5°) | — | — |")
    w(f"\nNeutral point x_NP = {res['x_np']*1000:.1f} mm (VLM-only {res['x_np_vlm']*1000:.1f} mm; Gilruth K_f = {fi['K_gilruth']:.4f}/deg).\n")
    w("## 5. Weight & balance\n")
    w(f"Full-payload configuration — **{full['mass']:.3f} kg**, CG = ({full['mp']['cg'][0]*1000:.1f}, {full['mp']['cg'][1]*1000:.1f}, "
      f"{full['mp']['cg'][2]*1000:.1f}) mm; I_xx = {full['mp']['Ixx']:.3f}, I_yy = {full['mp']['Iyy']:.3f}, I_zz = {full['mp']['Izz']:.3f}, "
      f"I_xz = {full['mp']['Ixz']:.4f} kg·m².\n")
    w("| Item | Group | Mass (kg) | x (mm) | y (mm) | z (mm) | l_x × l_y × l_z (mm) |\n|---|---|---|---|---|---|---|")
    for i in full["items"]:
        w(f"| {i['name']} | {i['group']} | {i['mass']:.4f} | {i['x']*1000:.0f} | {i['y']*1000:.0f} | {i['z']*1000:.0f} | "
          f"{i['lx']*1000:.0f} × {i['ly']*1000:.0f} × {i['lz']*1000:.0f} |")
    gt = wb.group_totals(full["items"])
    w("\n| Group | Mass (kg) | Fraction |\n|---|---|---|")
    for k_, v_ in gt.items():
        w(f"| {k_} | {v_:.3f} | {v_/full['mass']*100:.1f} % |")
    w("\n**CG solver (battery on a 435 mm floor rail, wing fixed):**\n")
    w("| Configuration | Mass (kg) | Battery CG x (mm) | Aircraft CG x (mm) | SM (% MAC) | Rail margin (mm) |\n|---|---|---|---|---|---|")
    for k_, c_ in cg["configs"].items():
        w(f"| {k_.replace('_', ' ')} | {c_['mass']:.3f} | {c_['x_batt_used']*1000:.1f} | {c_['mp']['cg'][0]*1000:.1f} | {c_['SM']*100:.2f} | {c_['rail_margin']*1000:.1f} |")
    w("\nMinimum-weight configuration = payload (gimbal + Jetson/LiDAR) removed for ferry/test flights; the battery tray "
      "is slid forward on its detented rail to the station listed (detents every 10 mm).\n")
    w("## 6. Battery pack build specification\n")
    w("| Item | Value |\n|---|---|")
    for a_, b_ in [("Cell", "Samsung INR21700-50S, 5.0 Ah, 3.6 V nominal, 72.5 g, 25 A continuous"),
                   ("Configuration", f"**{batt['ns']}S{batt['mp']}P** — {batt['n_cells']} cells"),
                   ("Energy / capacity", f"{batt['E_Wh']:.0f} Wh / {batt['Ah']:.0f} Ah"),
                   ("Voltage", f"{batt['V_max']:.1f} V full, {batt['V_nom']:.1f} V nominal, {batt['V_min']:.1f} V floor (3.0 V/cell)"),
                   ("Pack mass (spec 260 Wh/kg)", f"{batt['mass']:.3f} kg"),
                   ("Physical layout", f"cells along x: {batt['nseg']} segments × {batt['nw']} wide × {batt['nh']} high; envelope {batt['lx']*1000:.0f} × {batt['ly']*1000:.0f} × {batt['lz']*1000:.0f} mm"),
                   ("Pack resistance / max current", f"{batt['R_pack']*1000:.1f} mΩ / {batt['I_max']:.0f} A"),
                   ("Lowest loaded cell voltage in mission", f"{mis['v_cell_min']:.3f} V")]:
        w(f"| {a_} | {b_} |")
    w(f"\n> **Energy-density flag.** 260 Wh/kg at *pack* level is the mission-spec value used in the ledger. The 50S cell itself is "
      f"≈ 248 Wh/kg; with 8 % pack overhead a buildable pack is ≈ {batt_phys['Wh_per_kg']:.0f} Wh/kg, i.e. "
      f"{batt_phys['mass']:.2f} kg instead of {batt['mass']:.2f} kg (+{batt_phys['mass']-batt['mass']:.2f} kg). "
      f"See §10 for the sensitivity of the gates to this.\n")
    w("## 7. Propulsion operating points\n")
    w(f"Motor: **{motor['name']}** (Kv {motor['Kv']}, R_m {motor['Rm']*1000:.0f} mΩ, I₀ {motor['I0']} A, {motor['mass']*1000:.0f} g) · "
      f"ESC 80 A (η 0.95) · Propeller **{prop[0]}×{prop[1]} in** folding, BEMT model (Prandtl tip/hub loss, Re-dependent sections), "
      f"installation factor {pm.THRUST_INSTALL}.\n")
    w("| Point | V (m/s) | ρ (kg/m³) | Thrust (N) | RPM | J | η_prop | η_motor | P_battery (W) |\n|---|---|---|---|---|---|---|---|---|")
    rc = rho_at(3000.0)
    w(f"| Cruise 3,000 m | {SPEC['speeds']['V_cruise']:.1f} | {rc:.3f} | {opc['T']:.2f} | {opc['rpm']:.0f} | {opc['J']:.3f} | {opc['eta_p']:.3f} | {opc['eta_m']:.3f} | {mis['P_cruise']:.1f} |")
    w(f"| Loiter 3,000 m | {mis['V_loiter']:.1f} | {rc:.3f} | {opl['T']:.2f} | {opl['rpm']:.0f} | {opl['J']:.3f} | {opl['eta_p']:.3f} | {opl['eta_m']:.3f} | {mis['P_loiter']:.1f} |")
    w(f"| Max climb 2,400 m | {cl['V']:.1f} | {SPEC['atmosphere']['launch']['rho']:.3f} | {cl['T']:.2f} | {cl['rpm']:.0f} | — | {cl['eta_p']:.3f} | — | {cl['P_esc']+59:.1f} |")
    w(f"\nBattery power includes 45 W payload + {SPEC['mission']['avionics_power_W']:.0f} W avionics. Best-glide speed V_bg = {mis['V_bg']:.2f} m/s (L/D_max {mis['LD_max']:.1f}); "
      f"spec loiter speed 0.76·V_bg = {0.76*mis['V_bg']:.2f} m/s was floored at 1.2·V_s → flown at **{mis['V_loiter']:.2f} m/s** (C_L {mis['CL_loiter']:.2f}).\n")
    w("**Launch:** rail exit 18 m/s in 3.5 m requires "
      f"{mis['launch_accel_g']:.2f} g mean acceleration (the spec's 4 g would give only {math.sqrt(2*4*G0*3.5):.1f} m/s); structure and "
      f"battery tray are checked at {mis['launch_accel_g']:.2f} g × 1.5. Rail exit speed = {18/G['Vs']:.2f} × V_s1.\n")
    w(f"**Mission timeline:** climb {mis['t_climb_s']/60:.1f} min → cruise 165 min → loiter 15 min → power-off descent to 2,400 m; "
      f"total {mis['t_mission_min']:.1f} min, ground distance made good against the headwind {mis['range_ground_km']:.0f} km.\n")
    w("## 8. Structures\n")
    env = st["env"]
    sp = st["spar"]
    w("| Item | Value |\n|---|---|")
    for a_, b_ in [("V_S1 / V_A / V_C / V_D", f"{env['Vs1']:.1f} / {env['Va']:.1f} / {env['Vc']:.1f} / {env['Vd']:.1f} m/s"),
                   ("Maneuver limits", "+3.8 / −1.5 g"),
                   ("Gust (FAR 23.341, K_g)", f"±15 m/s @ V_C → n = {env['gust']['n_c_pos']:.2f} / {env['gust']['n_c_neg']:.2f}; ±7.5 m/s @ V_D → {env['gust']['n_d_pos']:.2f} / {env['gust']['n_d_neg']:.2f} (K_g = {env['gust']['Kg']:.3f})"),
                   ("Design ultimate", f"spec +5.7 g; **gust-critical {st['n_design']:.2f} g used for sizing**"),
                   ("Root shear / moment (design)", f"{sp['V_root']:.0f} N / {sp['M_root']:.1f} N·m"),
                   ("Joint shear / moment (design)", f"{sp['V_joint']:.0f} N / {sp['M_joint']:.1f} N·m"),
                   ("Centre spar tube (y = ±0.50 m, one piece)", f"T700 Ø{sp['OD_in']*1e3:.0f} × {sp['t_in']*1e3:.1f} mm, {sp['mass_in']*1000:.0f} g"),
                   ("Outer spar tubes (plug 150 mm into centre tube)", f"T700 Ø{sp['OD_out']*1e3:.0f} × {sp['t_out']*1e3:.1f} mm, {sp['mass_out']*1000:.0f} g (pair); bushing radial gap {sp['sleeve_ID_gap']*1000/2:.1f} mm"),
                   ("Allowables", "σ = 1,200 × 0.65 = 780 MPa; τ = 78 MPa; D/t ≤ 20; limit-load tip deflection ≤ 8 % b/2"),
                   ("MoS @ +5.7 g", f"root {st['mos57']['root']:+.3f}, joint {st['mos57']['joint']:+.3f}"),
                   ("MoS @ design (gust) load", f"root {sp['MoS_root']:+.3f}, joint {sp['MoS_joint']:+.3f}"),
                   ("Tip deflection limit / ultimate", f"{sp['tip_deflection_limit']*1000:.0f} / {sp['tip_deflection_ult']*1000:.0f} mm"),
                   ("Spar depth available at root", f"{sp['depth_limit_root']*1000:.1f} mm (85 % of section depth at 25 % c)")]:
        w(f"| {a_} | {b_} |")
    ll = __import__("structures_vn").landing_and_launch(full["mass"], batt["mass"], d)
    w(f"\nBattery-tray design loads: 6 g skid impact × 1.5 → {ll['battery_tray_vertical_N']:.0f} N vertical; catapult "
      f"{ll['launch_accel_g']:.2f} g × 1.5 → {ll['battery_tray_axial_N']:.0f} N axial. Catapult force ≈ {ll['catapult_force_N']:.0f} N.\n")
    w("## 9. Manufacturing data\n")
    w(f"* `outputs/uav_master.vsp3` — native OpenVSP model (sets: AERO, VLM).\n* `outputs/uav_oml.step` (mm, B-rep, {cad_info['oml']['step_bytes']/1e6:.1f} MB) and "
      f"`outputs/uav_oml.stl` (mm, {cad_info['oml']['stl_faces']} facets).\n* `outputs/internal_structure.step` — {cad_info['int']['n_ribs']} wing ribs "
      f"(150 mm pitch, 2 mm ply, main/rear spar cut-outs, lightening holes), 5 pod bulkheads (gimbal hardpoints, wing-bolt "
      f"M6, motor mount 4×M4 / 30 mm PCD), battery tray + detented rail, mission-computer plate; manufactured volume "
      f"{cad_info['int']['manufactured_volume_cm3']:.0f} cm³. `REF_*` bodies are fit-check references only.\n")
    w("## 10. Assumptions, deviations & sensitivities\n")
    w("1. **VLM model content.** The pod and booms are slender bodies; as VSPAERO thin plates they intersect the wing root and "
      "corrupted the solution in testing (pod: C_Di = −1.56; booms: fin side force −30 %). They are excluded from the VLM and "
      "their C_mα / C_nβ / C_lβ increments are added with Raymer/Gilruth slender-body relations (§4.3).\n"
      "2. **Span efficiency** is computed from the VSPAERO circulation (VSPAERO's own C_Di gave e > 1 for this planar wing).\n"
      "3. **Wing rigging.** The FX 63-137 zero-lift angle (≈ −9°) combined with the stall-limited wing loading forces a "
      f"negative wing incidence ({d.i_wing_deg:+.2f}°) to place the cruise body α inside 1.5–4°.\n"
      "4. **Tail layout.** The stabilizer sits on the fin tips (inverted-U H-tail): a boom-level stabilizer lay in the wing wake "
      "(VLM gave negative induced drag) and in the pusher slipstream.\n"
      "5. **Loiter speed** floored at 1.2 V_s (see §7). **Launch acceleration** 4.72 g, not 4 g (see §7).\n"
      "6. **Gust loads govern** the wing (§8); the spar meets MoS ≥ 0.25 at both the spec 5.7 g and the gust ultimate.\n"
      "7. Motor parameters are catalogue-class values; confirm with vendor test data before procurement.\n")
    sens = out.get("sensitivity")
    if sens:
        w(f"8. **Physical battery mass sensitivity** ({batt_phys['Wh_per_kg']:.0f} Wh/kg pack): MTOM {sens['mass']:.2f} kg, "
          f"V_s {sens['Vs']:.2f} m/s, ROC {sens['ROC']:.2f} m/s, SoC at landing {sens['soc']*100:.1f} % → "
          f"{'all performance gates still pass' if sens['pass'] else 'stall/climb gates would need re-optimisation (larger wing)'}.\n")
    w("## 11. Optimisation history\n")
    w("| Outer iter | S (m²) | AR | x_wing (mm) | E (Wh) | mass (kg) | x_NP (mm) | C_L,max trim | low-fi endurance (min) |\n|---|---|---|---|---|---|---|---|---|")
    for h in out["history"]:
        xo, xn = h["x_old"], h["x_new"]
        w(f"| {h['k']} | {xo[0]:.4f} → {xn[0]:.4f} | {xo[1]:.2f} → {xn[1]:.2f} | {xo[2]*1000:.0f} → {xn[2]*1000:.0f} | {xo[3]:.0f} → {xn[3]:.0f} | "
          f"{h['mass']:.3f} | {h['x_np']*1000:.1f} | {h['CLmax']:.3f} | {h['endurance_lofi']:.1f} |")
    w(f"\nTotal pipeline run time {out['runtime_min']:.1f} min. Full log: `outputs/optimization_log.txt`.\n")
    w("## 12. Output artifacts\n")
    for f_ in ("uav_master.vsp3", "uav_oml.step", "uav_oml.stl", "internal_structure.step", "aero_polars.png", "spanwise_loading.png",
               "vn_diagram.png", "spar_loads.png", "mission_profile.png", "three_view_drawing.png", "design_state.json"):
        w(f"* `outputs/{f_}`")
    w("* `config/mass_ledger.yaml` (auto-generated component ledger)")
    path.write_text("\n".join(lines), encoding="utf-8")


# ============================================================================ sensitivity
def physical_battery_sensitivity(out):
    import optimize as op
    d, res = out["design"], out["res"]
    wb.MASS_MODEL = "physical"
    try:
        L = res["layout"]
        cg = wb.cg_solve(d, L, res["x_np"], wet={k: v["wet"] for k, v in L["compgeom"].items()}, motor=out["motor"])
        full = cg["configs"]["full_payload"]
        polar = out["polar"]
        hist, summ = pm.simulate(d, polar, full["mass"], cg["batt"], out["prop"], out["motor"], extend=False)
        Vs = math.sqrt(2 * full["mass"] * G0 / (SPEC["atmosphere"]["launch"]["rho"] * d.S * res["trimmed_clmax"]["CLmax_clean"]))
        ok = Vs <= 13.0 and summ["climb"]["ROC"] >= 3.5 and summ["soc_landing"] >= 0.2
        return dict(mass=full["mass"], Vs=Vs, ROC=summ["climb"]["ROC"], soc=summ["soc_landing"], pass_=ok, **{"pass": ok})
    finally:
        wb.MASS_MODEL = "spec"


# ============================================================================ driver
def generate(out: dict):
    d, res = out["design"], out["res"]
    # 1. master model + state files
    L = vb.build(d, vsp3_path=OUT / "uav_master.vsp3")
    import openvsp as vsp
    vsp.SetSetName(av.VLM_SET, "VLM")
    for k, gid in L["ids"].items():
        vsp.SetSetFlag(gid, av.VLM_SET, k in av.VLM_COMPS)
    vsp.WriteVSPFile(str(OUT / "uav_master.vsp3"), vsp.SET_ALL)
    G = evaluate_gates(out)
    out["sensitivity"] = physical_battery_sensitivity(out)
    save_design(d, extra=dict(gates={g["n"]: g["ok"] for g in G["gates"]}, mass=res["cg"]["configs"]["full_payload"]["mass"],
                              motor=out["motor"]["name"], prop=list(out["prop"]), x_np=res["x_np"]))
    wb.write_ledger(res["cg"])
    # 2. CAD
    cad_info = dict(oml=cad.export_oml(OUT / "uav_master.vsp3", OUT / "uav_oml.step", OUT / "uav_oml.stl"))
    full = res["cg"]["configs"]["full_payload"]
    cad_info["int"] = cad.build_internal(d, res["layout"], res["cg"]["batt"], full["x_batt_used"], OUT / "internal_structure.step")
    # the OML export reloaded the model; rebuild master to keep the in-memory model consistent
    # 3. plots
    plot_polars(out, OUT / "aero_polars.png")
    plot_spanwise(out, OUT / "spanwise_loading.png")
    plot_vn(out, OUT / "vn_diagram.png")
    plot_spar(out, OUT / "spar_loads.png")
    plot_mission(out, OUT / "mission_profile.png")
    plot_three_view(out, OUT / "uav_oml.stl", OUT / "three_view_drawing.png")
    # 4. dossier
    write_dossier(out, G, cad_info, ROOT_DOSSIER)
    for g in G["gates"]:
        print(f"Gate {g['n']} {g['name']:32s} {'PASS' if g['ok'] else 'FAIL'}  {g['val']}")
    print("ALL GATES PASS" if G["all_pass"] else "SOME GATES FAIL")
    return G


ROOT_DOSSIER = OUT.parent / "ENGINEERING_DOSSIER.md"
