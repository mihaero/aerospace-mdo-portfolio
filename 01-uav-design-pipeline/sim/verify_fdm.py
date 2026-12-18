"""Headless verification of flightgear/TacticalTwinBoom with the JSBSim Python bindings.

    set PYTHONUTF8=1
    python sim/verify_fdm.py

Checks
  0. package integrity: every XML parses, AC3D objects referenced by animations exist
  1. trim at 2,400 m MSL (Addis Ababa elevation), 22 m/s and 16 m/s: closed-loop auto-trim, then controls
     frozen and the state re-checked (JSBSim's built-in trimmer resets the prop to 0 rpm, which the physical
     motor torque limit cannot recover from inside a trim iteration, so the trim is flown instead)
  2. 60-s open-loop test flight from trim with elevator / aileron / rudder doublets: response signs,
     short-period damping, no divergence
  3. spawn on the launch-rail cradle on 2,400 m terrain, settle, Shift+L catapult, climb-out
Writes sim/verify_fdm.png and sim/verify_report.json; exits non-zero if any check fails.
"""
from __future__ import annotations

import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import jsbsim
import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
FG = ROOT / "flightgear"
AC = FG / "TacticalTwinBoom"
FT, KT = 0.3048, 0.514444
H_MSL = 2400.0
DT = 1 / 120

results: dict = {}
checks: list[tuple[str, bool, str]] = []


def check(name, ok, detail):
    checks.append((name, bool(ok), detail))
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}: {detail}")


def new_fdm():
    f = jsbsim.FGFDMExec(str(FG), None)
    f.set_debug_level(0)
    f.set_aircraft_path(".")
    f.set_dt(DT)
    if not f.load_model("TacticalTwinBoom"):
        raise RuntimeError("load_model failed")
    return f


def S(f):
    """Snapshot of the quantities we log (SI)."""
    return dict(
        t=f["simulation/sim-time-sec"], V=f["velocities/vt-fps"] * FT, ias=f["velocities/vc-kts"] * KT,
        h=f["position/h-sl-ft"] * FT, agl=f["position/h-agl-ft"] * FT, hdot=f["velocities/h-dot-fps"] * FT,
        alpha=f["aero/alpha-deg"], beta=f["aero/beta-deg"], theta=f["attitude/theta-deg"], phi=f["attitude/phi-deg"],
        psi=f["attitude/psi-deg"], p=f["velocities/p-rad_sec"], q=f["velocities/q-rad_sec"], r=f["velocities/r-rad_sec"],
        de=f["fcs/elevator-cmd-norm"], da=f["fcs/aileron-cmd-norm"], dr=f["fcs/rudder-cmd-norm"],
        thr=f["fcs/throttle-cmd-norm"], rpm=f["propulsion/engine/propeller-rpm"],
        T=f["propulsion/engine/thrust-lbs"] * 4.44822, Pb=f["systems/electrical/battery-power-W"],
        soc=f["systems/electrical/soc-pct"], nz=f["accelerations/n-pilot-z-norm"],
        cat=f["systems/catapult/force-lbf"] * 4.44822, cradle=f["systems/catapult/cradle-pos"],
        wow=f["gear/unit[13]/WOW"],
    )


def finite(log):
    return all(all(math.isfinite(v) for v in s.values()) for s in log)


# ================================================================================ 0. package integrity
def package_checks():
    print("\n0. Package integrity")
    bad = []
    for p in AC.rglob("*.xml"):
        try:
            ET.parse(p)
        except ET.ParseError as e:
            bad.append(f"{p.name}: {e}")
    check("XML well-formed", not bad, f"{len(list(AC.rglob('*.xml')))} files" + (f"; {bad}" if bad else ""))
    ac = (AC / "Models" / "uav_visual.ac").read_text().splitlines()
    names = [ln.split('"')[1] for ln in ac if ln.startswith("name ")]
    anim = ET.parse(AC / "Models" / "uav_visual.xml").getroot()
    used = {e.text for e in anim.iter("object-name")}
    missing = used - set(names)
    nsurf = sum(int(ln.split()[1]) for ln in ac if ln.startswith("numsurf"))
    check("3D model objects", not missing, f"{len(names)} objects, {nsurf} triangles; animated: {sorted(used)}"
          + (f"; MISSING {missing}" if missing else ""))
    verts, i = [], 0
    while i < len(ac):
        if ac[i].startswith("numvert"):
            n = int(ac[i].split()[1])
            verts += [list(map(float, ln.split())) for ln in ac[i + 1:i + 1 + n]]
            i += n
        i += 1
    verts = np.array(verts)
    # AC stores (x, z, -y)
    span = verts[:, 2].max() - verts[:, 2].min()
    length = verts[:, 0].max() - verts[:, 0].min()
    check("3D model scale (m)", abs(span - 2.80) < 0.01 and 1.6 < length < 1.8,
          f"span {span:.3f} m, length {length:.3f} m, nose at x = {verts[:, 0].min():.3f}")
    set_root = ET.parse(AC / "TacticalTwinBoom-set.xml").getroot()
    check("-set.xml links JSBSim FDM", set_root.findtext("sim/flight-model") == "jsb"
          and set_root.findtext("sim/aero") == "TacticalTwinBoom", "flight-model=jsb, aero=TacticalTwinBoom")


# ================================================================================ 1. trim
def autotrim(V0, h0=H_MSL, T=45.0, flaps=0.0):
    """Fly the aircraft level at V0 with simple loops, return mean controls over the last 8 s."""
    f = new_fdm()
    f["ic/h-sl-ft"] = h0 / FT
    f["ic/vt-fps"] = V0 / FT
    f["ic/alpha-deg"] = f["ic/theta-deg"] = 2.5
    f["ic/psi-true-deg"] = 0
    f.run_ic()
    f["fcs/flap-cmd-norm"] = flaps
    f["fcs/throttle-cmd-norm"] = 0.4
    i_th = i_v = i_phi = 0.0
    hist = []
    while f["simulation/sim-time-sec"] < T:
        V = f["velocities/vt-fps"] * FT
        h = f["position/h-sl-ft"] * FT
        hdot = f["velocities/h-dot-fps"] * FT
        th = math.radians(f["attitude/theta-deg"])
        phi = math.radians(f["attitude/phi-deg"])
        th_cmd = math.radians(2.5) + np.clip(0.01 * (h0 - h) - 0.03 * hdot, -0.15, 0.15)
        e = th - th_cmd
        i_th += e * DT
        f["fcs/elevator-cmd-norm"] = float(np.clip(2.5 * e + 0.6 * i_th + 0.4 * f["velocities/q-rad_sec"], -1, 1))
        i_v += (V0 - V) * DT
        f["fcs/throttle-cmd-norm"] = float(np.clip(0.4 + 0.08 * (V0 - V) + 0.03 * i_v, 0, 1))
        i_phi += phi * DT
        f["fcs/aileron-cmd-norm"] = float(np.clip(-2.0 * phi - 0.8 * i_phi - 0.25 * f["velocities/p-rad_sec"], -1, 1))
        f["fcs/rudder-cmd-norm"] = float(np.clip(1.5 * math.radians(f["aero/beta-deg"]), -1, 1))
        f.run()
        hist.append(S(f))
    last = [s for s in hist if s["t"] > T - 8]
    m = {k: float(np.mean([s[k] for s in last])) for k in last[0]}
    m["hdot_std"] = float(np.std([s["hdot"] for s in last]))
    return m, hist


def frozen_check(trim, V0, h0=H_MSL, T=10.0):
    """Re-initialise at the trim point with frozen controls: verify it stays put (hands off)."""
    f = new_fdm()
    f["ic/h-sl-ft"] = h0 / FT
    f["ic/vt-fps"] = V0 / FT
    f["ic/alpha-deg"] = f["ic/theta-deg"] = trim["alpha"]
    f.run_ic()
    for k, p in (("de", "fcs/elevator-cmd-norm"), ("da", "fcs/aileron-cmd-norm"), ("dr", "fcs/rudder-cmd-norm"),
                 ("thr", "fcs/throttle-cmd-norm")):
        f[p] = trim[k]
    f["propulsion/engine/propeller-rpm"] = trim["rpm"]
    log = []
    while f["simulation/sim-time-sec"] < T:
        f.run()
        log.append(S(f))
    return f, log


def trim_checks():
    print("\n1. Trim at 2,400 m MSL")
    out = {}
    for V0, label in ((22.0, "cruise 22 m/s"), (16.0, "loiter 16 m/s")):
        m, _ = autotrim(V0)
        CL = 15.0556 * 9.80665 / (0.5 * 0.966 * V0 ** 2 * 1.28207)
        a_pred = math.degrees((CL - 0.28570) / 5.04978)       # pipeline CL0 / CLa (VLM sweep)
        out[label] = dict(alpha=m["alpha"], elevator_deg=m["de"] * 15, throttle=m["thr"], rpm=m["rpm"],
                          thrust_N=m["T"], battery_W=m["Pb"], aileron_trim_deg=m["da"] * 15,
                          CL_required=CL, alpha_pipeline=a_pred, hdot_std=m["hdot_std"])
        print(f"   {label}: alpha {m['alpha']:.2f} deg (pipeline {a_pred:.2f}), elevator {m['de'] * 15:+.2f} deg, "
              f"throttle {m['thr'] * 100:.0f} %, {m['rpm']:.0f} rpm, T {m['T']:.1f} N, battery {m['Pb']:.0f} W")
        check(f"trim {label}: alpha matches VSPAERO", abs(m["alpha"] - a_pred) < 0.6,
              f"{m['alpha']:.2f} vs {a_pred:.2f} deg")
        check(f"trim {label}: elevator within +-8 deg gate", abs(m["de"] * 15) <= 8.0, f"{m['de'] * 15:+.2f} deg")
        check(f"trim {label}: throttle margin", 0.05 < m["thr"] < 0.85, f"{m['thr'] * 100:.0f} %")
        if V0 == 22.0:
            out["_cruise_trim"] = m
            # cruise power: pipeline 410.9 W at 3,000 m; scale to 2,400 m by sqrt(rho ratio) for P ~ D V
            check("cruise battery power vs propulsion model", 300 < m["Pb"] < 520,
                  f"{m['Pb']:.0f} W (pipeline 411 W @ 3,000 m)")
    m = out["_cruise_trim"]
    _, log = frozen_check(m, 22.0)
    s = log[-1]
    dh = s["h"] - log[0]["h"]
    check("frozen-control trim holds (10 s hands off)", abs(dh) < 6 and abs(s["V"] - 22) < 1.0 and abs(s["phi"]) < 5,
          f"dh {dh:+.1f} m, V {s['V']:.2f} m/s, phi {s['phi']:+.1f} deg, theta {s['theta']:+.1f} deg")
    results["trim"] = {k: v for k, v in out.items() if not k.startswith("_")}
    return m


# ================================================================================ 2. 60-s test flight
def test_flight(trim):
    print("\n2. 60-s open-loop test flight from trim (2,400 m, 22 m/s)")
    f = new_fdm()
    f["ic/h-sl-ft"] = H_MSL / FT
    f["ic/vt-fps"] = 22.0 / FT
    f["ic/alpha-deg"] = f["ic/theta-deg"] = trim["alpha"]
    f.run_ic()
    f["propulsion/engine/propeller-rpm"] = trim["rpm"]
    base = dict(de=trim["de"], da=trim["da"], dr=trim["dr"])
    f["fcs/throttle-cmd-norm"] = trim["thr"]

    def inputs(t):
        de, da, dr = base["de"], base["da"], base["dr"]
        if 5.0 <= t < 6.0:
            de += 0.20            # stick forward (nose down)
        elif 6.0 <= t < 7.0:
            de -= 0.20            # stick back
        if 18.0 <= t < 19.5:
            da += 0.30            # stick right
        elif 19.5 <= t < 21.0:
            da -= 0.30
        if 32.0 <= t < 33.5:
            dr += 0.40            # right pedal
        elif 33.5 <= t < 35.0:
            dr -= 0.40
        return de, da, dr
    log = []
    while f["simulation/sim-time-sec"] < 60.0:
        t = f["simulation/sim-time-sec"]
        de, da, dr = inputs(t)
        f["fcs/elevator-cmd-norm"], f["fcs/aileron-cmd-norm"], f["fcs/rudder-cmd-norm"] = de, da, dr
        f.run()
        log.append(S(f))
    A = {k: np.array([s[k] for s in log]) for k in log[0]}
    t = A["t"]
    w = lambda a, b: (t >= a) & (t < b)
    q_fwd = A["q"][w(5.0, 6.0)].min()
    q_back = A["q"][w(6.0, 7.0)].max()
    p_right = A["p"][w(18.0, 19.5)].max()
    p_left = A["p"][w(19.5, 21.0)].min()
    r_right = A["r"][w(32.0, 33.5)].max()
    beta_right = A["beta"][w(32.0, 33.5)].min()
    check("no NaN / no crash over 60 s", finite(log) and A["agl"].min() > 100,
          f"min AGL {A['agl'].min():.0f} m, alt band {A['h'].min():.0f}-{A['h'].max():.0f} m MSL")
    check("pitch: stick forward -> nose down, back -> nose up", q_fwd < -0.05 and q_back > 0.05,
          f"q {math.degrees(q_fwd):+.1f} / {math.degrees(q_back):+.1f} deg/s")
    check("roll: stick right -> roll right", p_right > 0.2 and p_left < -0.2,
          f"p {math.degrees(p_right):+.0f} / {math.degrees(p_left):+.0f} deg/s for 30 % stick (4.5 deg aileron)")
    check("yaw: right pedal -> nose right", r_right > 0.02 and beta_right < -0.5,
          f"r {math.degrees(r_right):+.1f} deg/s, beta {beta_right:+.1f} deg for 40 % pedal (10 deg rudder)")
    # short-period: after the doublet (t > 7 s) alpha returns to trim within ~2 s
    a_dev = np.abs(A["alpha"] - trim["alpha"])
    settle = w(9.0, 12.0)
    check("short period well damped", a_dev[settle].max() < 1.0,
          f"|alpha - trim| <= {a_dev[settle].max():.2f} deg 2-5 s after the doublet")
    # Dutch roll: beta oscillation after rudder doublet decays
    b1 = np.abs(A["beta"][w(35.0, 38.0)]).max()
    b2 = np.abs(A["beta"][w(41.0, 44.0)]).max()
    check("Dutch roll damped", b2 < 0.6 * b1 + 0.2, f"|beta| {b1:.2f} -> {b2:.2f} deg (6 s later)")
    check("bounded hands-off motion (spiral / phugoid)", np.abs(A["phi"]).max() < 60 and 13.0 < A["V"].min()
          and A["V"].max() < 32.0, f"|phi|max {np.abs(A['phi']).max():.0f} deg, V {A['V'].min():.1f}-{A['V'].max():.1f} m/s")
    # short-period frequency estimate from pitch rate zero crossings after the doublet
    results["test_flight"] = dict(q_fwd_dps=math.degrees(q_fwd), q_back_dps=math.degrees(q_back),
                                  p_right_dps=math.degrees(p_right), p_left_dps=math.degrees(p_left),
                                  r_right_dps=math.degrees(r_right), beta_right_deg=float(beta_right),
                                  phi_max_deg=float(np.abs(A["phi"]).max()), V_min=float(A["V"].min()),
                                  V_max=float(A["V"].max()), soc_end=float(A["soc"][-1]))
    return A


# ================================================================================ 3. rail launch
def launch_test():
    print("\n3. Launch-rail catapult from 2,400 m terrain")
    f = new_fdm()
    f["ic/terrain-elevation-ft"] = H_MSL / FT
    f["ic/h-agl-ft"] = 0.47 / FT
    f["ic/vt-fps"] = 0
    f["ic/theta-deg"] = 9.9
    f["ic/psi-true-deg"] = 0
    f.run_ic()
    log = []

    def run_until(T, ctrl=None):
        while f["simulation/sim-time-sec"] < T:
            if ctrl:
                ctrl()
            f.run()
            log.append(S(f))
    run_until(4.0)
    s = log[-1]
    vz = max(abs(x["hdot"]) for x in log if x["t"] > 3.0)
    check("spawn on cradle: settles without bounce/crash", finite(log) and abs(s["theta"] - 9.9) < 2.5 and vz < 0.05
          and abs(s["phi"]) < 1, f"theta {s['theta']:.1f} deg, phi {s['phi']:.2f} deg, |hdot| {vz:.3f} m/s, "
          f"AGL(CG) {s['agl']:.3f} m")
    # pilot model after launch: hold 8 deg pitch, wings level
    f["fcs/throttle-cmd-norm"] = 1.0
    f["systems/catapult/cmd"] = 1
    t0 = f["simulation/sim-time-sec"]
    st = dict(i=0.0)

    def pilot():
        th = math.radians(f["attitude/theta-deg"])
        e = th - math.radians(8.0)
        st["i"] += e * DT
        f["fcs/elevator-cmd-norm"] = float(np.clip(2.5 * e + 0.5 * st["i"] + 0.4 * f["velocities/q-rad_sec"], -1, 1))
        f["fcs/aileron-cmd-norm"] = float(np.clip(-2.0 * math.radians(f["attitude/phi-deg"])
                                                  - 0.25 * f["velocities/p-rad_sec"], -1, 1))
    run_until(t0 + 25.0, pilot)
    A = {k: np.array([x[k] for x in log]) for k in log[0]}
    t = A["t"] - t0
    after = t >= 0
    i_exit = np.argmax((t > 0) & (A["cradle"] < 0.5))
    v_exit = A["V"][i_exit]
    x_lift = np.argmax((t > 0) & (A["agl"] > A["agl"][after][0] + 0.3))
    agl0 = A["agl"][after][0]
    post = (t > t[i_exit])
    check("rail exit speed (spec 18 m/s)", 17.0 < v_exit < 22.0,
          f"{v_exit:.1f} m/s at t = {t[i_exit]:.2f} s (catapult {A['cat'].max():.0f} N + full throttle)")
    check("clean climb-out, no sink back to ground", A["agl"][post].min() > agl0 - 0.05 and A["agl"][-1] - agl0 > 40,
          f"min AGL after rail {A['agl'][post].min():.2f} m, +{A['agl'][-1] - agl0:.0f} m at 25 s, "
          f"ROC(15-25 s) {np.mean(A['hdot'][t > 15]):.2f} m/s")
    check("climb speed safely above stall", A["V"][t > 3].min() > 15.0,
          f"V {A['V'][t > 3].min():.1f}-{A['V'][t > 3].max():.1f} m/s")
    results["launch"] = dict(v_exit=float(v_exit), t_exit=float(t[i_exit]), t_liftoff=float(t[x_lift]),
                             agl_gain_25s=float(A["agl"][-1] - agl0), roc_15_25=float(np.mean(A["hdot"][t > 15])),
                             V_climb=float(np.mean(A["V"][t > 15])), catapult_N=float(A["cat"].max()))
    return A, t0


# ================================================================================ plotting / main
def plot(F, L, t0):
    fig, ax = plt.subplots(3, 2, figsize=(13, 10), sharex="col")
    t = F["t"]
    ax[0, 0].plot(t, F["de"] * 15, label="elevator deg")
    ax[0, 0].plot(t, F["da"] * 15, label="aileron deg")
    ax[0, 0].plot(t, F["dr"] * 25, label="rudder deg")
    ax[0, 0].set_ylabel("control (deg)")
    ax[1, 0].plot(t, np.degrees(F["q"]), label="q")
    ax[1, 0].plot(t, np.degrees(F["p"]), label="p")
    ax[1, 0].plot(t, np.degrees(F["r"]), label="r")
    ax[1, 0].set_ylabel("body rate (deg/s)")
    ax[2, 0].plot(t, F["alpha"], label="alpha")
    ax[2, 0].plot(t, F["beta"], label="beta")
    ax[2, 0].plot(t, F["phi"], label="phi")
    ax[2, 0].plot(t, F["theta"], label="theta")
    ax[2, 0].set_ylabel("deg")
    ax[2, 0].set_xlabel("time (s)")
    ax[0, 0].set_title("60-s test flight from trim, 2,400 m MSL, 22 m/s")
    tl = L["t"] - t0
    ax[0, 1].plot(tl, L["V"], label="TAS m/s")
    ax[0, 1].plot(tl, L["cat"] / 50, label="catapult force / 50 N")
    ax[0, 1].plot(tl, L["T"], label="prop thrust N")
    ax[1, 1].plot(tl, L["agl"], label="AGL of CG (m)")
    ax[1, 1].plot(tl, L["hdot"], label="climb rate m/s")
    ax[2, 1].plot(tl, L["theta"], label="theta")
    ax[2, 1].plot(tl, L["alpha"], label="alpha")
    ax[2, 1].plot(tl, L["de"] * 15, label="elevator deg")
    ax[2, 1].set_xlabel("time from Shift+L (s)")
    ax[0, 1].set_title("rail launch from 2,400 m terrain")
    for a in ax.ravel():
        a.grid(alpha=0.3)
        a.legend(fontsize=8, loc="best")
    fig.tight_layout()
    fig.savefig(ROOT / "sim" / "verify_fdm.png", dpi=110)


def main():
    print(f"JSBSim {jsbsim.__version__}  -  {AC}")
    package_checks()
    trim = trim_checks()
    F = test_flight(trim)
    L, t0 = launch_test()
    plot(F, L, t0)
    results["checks"] = [dict(name=n, passed=ok, detail=d) for n, ok, d in checks]
    (ROOT / "sim" / "verify_report.json").write_text(json.dumps(results, indent=2))
    n_fail = sum(not ok for _, ok, _ in checks)
    print(f"\n{len(checks) - n_fail}/{len(checks)} checks passed  ->  sim/verify_fdm.png, sim/verify_report.json")
    sys.exit(1 if n_fail else 0)


if __name__ == "__main__":
    main()
