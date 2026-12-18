"""Build the FlightGear aircraft package flightgear/TacticalTwinBoom/ from the converged pipeline state.

Every number is read from outputs/_results.pkl, outputs/design_state.json, config/mass_ledger.yaml and the
propulsion BEMT model (src/propulsion_mission.py).  Run in the `openvsp` env:

    set PYTHONUTF8=1
    python sim/build_flightgear.py

Frames
------
Pipeline / STL / JSBSim structural / FlightGear model frame all coincide:  origin = pod nose,
x aft, y right (starboard), z up, metres.  (STL is in mm -> scaled 1e-3.)  AC3D files are y-up, so the
writer stores (x, z, -y); FlightGear's AC loader rotates them back.
"""
from __future__ import annotations

import json
import math
import pickle
import sys
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from propulsion_mission import THRUST_INSTALL, prop_map  # noqa: E402

AC_DIR = ROOT / "flightgear" / "TacticalTwinBoom"
NAME = "TacticalTwinBoom"
DEG = math.pi / 180


# =============================================================================================== data
def load_data() -> dict:
    r = pickle.load(open(ROOT / "outputs" / "_results.pkl", "rb"))["res"]
    ds = json.load(open(ROOT / "outputs" / "design_state.json"))
    ml = yaml.safe_load(open(ROOT / "config" / "mass_ledger.yaml", encoding="utf-8"))
    spec = yaml.safe_load(open(ROOT / "config" / "mission_specs.yaml", encoding="utf-8"))
    lay = r["layout"]
    st = r["stab"]
    t = ml["totals"]
    D = dict(
        S=ds["S"], b=ds["b"], AR=ds["AR"], mac=ds["mac"], c_root=ds["c_root"], c_tip=ds["c_tip"],
        x_c4=lay["x_c4"], z_wing=lay["z_wing"],
        S_ht=lay["ht_c"] * lay["ht_span"], ht_c=lay["ht_c"], x_ht_le=lay["x_ht_le"], z_ht=lay["z_ht"],
        S_vt=lay["S_vt_total"], l_v=lay["l_v"], x_ac_ht=lay["x_ac_ht"],
        vt_h=lay["vt_h"], vt_cr=lay["vt_cr"], vt_ct=lay["vt_ct"], x_vt_le=lay["x_vt_le"], z_boom=lay["z_boom"],
        boom_y=lay["boom_y"], x_prop=lay["x_prop"], z_prop=lay["z_prop"], prop_R=lay["prop_R"],
        x_boom1=lay["x_boom1"],
        mass=t["mass_kg"], cg=t["cg_m"], Ixx=t["Ixx_kgm2"], Iyy=t["Iyy_kgm2"], Izz=t["Izz_kgm2"], Ixz=t["Ixz_kgm2"],
        x_ref=float(r["xcg_run"]), z_ref=float(r["zcg"]),
        alpha=np.asarray(r["alpha"], float), CL_vlm=np.asarray(r["CL_vlm"], float),
        CM_vlm=np.asarray(r["CM_vlm"], float), Cma_fus=float(r["fus"]["Cma"]),
        Cm_de=float(r["Cm_de"]), CL_de=float(r["CL_de"]),
        # lateral-directional: aircraft values from the dossier (VLM + slender-body increments)
        CYb=float(st["CS"]["Beta"]), Clb=float(r["Clb"]), Cnb=float(r["Cnb"]),
        # rate derivatives: VSPAERO .stab, non-dimensional (p b/2V, q c/2V, r b/2V).
        # VSPAERO CMz is negative-yaw-positive (CMz_beta = -Cn_beta) -> negate; CMl and CS are conventional.
        Clp=float(st["CMl"]["p"]), Clr=float(st["CMl"]["r"]),
        Cnp=-float(st["CMz"]["p"]), Cnr=-float(st["CMz"]["r"]),
        CYp=float(st["CS"]["p"]), CYr=float(st["CS"]["r"]),
        Cmq=float(st["CMy"]["q"]), CLq=float(st["CL"]["q"]),
        CLmax=float(r["CLmax_clean"]), alpha_stall=float(r["alpha_stall"]),
        CD0=0.02097, e=0.970, kb=0.009, CLb=0.95,          # mission drag model (dossier 4.1)
        dCL_flap=0.250,                                      # dossier 4.2
        aileron_eta=spec["geometry"]["aileron_eta"], flap_eta=spec["geometry"]["flap_eta"],
        cs_frac=spec["geometry"]["cs_chord_frac"], y_break=spec["geometry"]["y_break"],
        rho_launch=spec["atmosphere"]["launch"]["rho"], mu_launch=spec["atmosphere"]["launch"]["mu"],
        launch_g=None, rail_v=spec["launch_recovery"]["rail_exit_speed"],
        rail_len=spec["launch_recovery"]["rail_length"],
    )
    D["launch_g"] = D["rail_v"] ** 2 / (2 * D["rail_len"]) / 9.80665       # 4.72 g (dossier 7)
    return D


def chord(D, y):
    y = abs(y)
    if y <= D["y_break"]:
        return D["c_root"]
    return D["c_root"] - (D["c_root"] - D["c_tip"]) * (y - D["y_break"]) / (D["b"] / 2 - D["y_break"])


def control_estimates(D) -> dict:
    """Aileron / rudder derivatives (wing subsurfaces were excluded from the VLM, see dossier 10.1):
    strip theory (Roskam VI 10.3 / DATCOM flap effectiveness)."""
    semi = D["b"] / 2
    y1, y2 = D["aileron_eta"][0] * semi, D["aileron_eta"][1] * semi
    ys = np.linspace(y1, y2, 200)
    cy = np.array([chord(D, y) * y for y in ys])
    cla = 0.90 * 2 * math.pi * D["AR"] / (2 + math.sqrt(D["AR"] ** 2 + 4)) * 1.10   # ~3D-corrected section slope
    tau_a = 0.52 * 0.85                              # cf/c = 0.25, 85 % effectiveness (gaps, hinge)
    Clda = 2 * cla * tau_a * np.trapezoid(cy, ys) / (D["S"] * D["b"])
    # twin fins end-plated by the H-tail: effective AR ~ 1.4 x geometric
    A_v = 1.4 * D["vt_h"] ** 2 / (0.5 * D["S_vt"])
    CLa_v = 2 * math.pi * A_v / (2 + math.sqrt(A_v ** 2 + 4))
    tau_r = 0.60                                     # cf/c = 0.35
    eta_v = 0.95
    CYdr = CLa_v * tau_r * eta_v * D["S_vt"] / D["S"]
    z_v = D["z_boom"] + 0.45 * D["vt_h"] - D["cg"][2]
    Cndr = CYdr * D["l_v"] / D["b"]
    Cldr = CYdr * z_v / D["b"]
    # downwash / alpha-dot (Etkin & Reid 2.4)
    CLa_w = 2 * math.pi * D["AR"] / (2 + math.sqrt(D["AR"] ** 2 + 4))
    A_h = 1.3 * 4.6                                  # end-plated stabilizer
    CLa_t = 2 * math.pi * A_h / (2 + math.sqrt(A_h ** 2 + 4))
    deda = 2 * CLa_w / (math.pi * D["AR"])
    l_t = D["x_ac_ht"] - D["cg"][0]
    VH = D["S_ht"] * l_t / (D["S"] * D["mac"])
    Cmad = -2 * CLa_t * 0.9 * VH * (l_t / D["mac"]) * deda
    CLad = 2 * CLa_t * 0.9 * (D["S_ht"] / D["S"]) * deda
    return dict(Clda=Clda, CYdr=CYdr, Cndr=Cndr, Cldr=Cldr, Cmad=Cmad, CLad=CLad,
                Cnda_per_CL=-0.06, y_ail=(y1, y2), CLa_v=CLa_v)


# =============================================================================================== aero tables
def lift_table(D):
    a, cl = D["alpha"], D["CL_vlm"]
    CLa = (cl[-1] - cl[0]) / (a[-1] - a[0])
    rows = [(-90, 0.0), (-45, -0.55), (-30, -0.62), (-18, -0.70), (-14, -0.72)]
    rows += [(-10.0, cl[0] + CLa * (-10 - a[0])), (-7.0, cl[0] + CLa * (-7 - a[0]))]
    rows += [(float(ai), float(ci)) for ai, ci in zip(a, cl) if ai < D["alpha_stall"]]
    rows += [(D["alpha_stall"], D["CLmax"]), (16, 1.36), (18, 1.18), (20, 1.05), (25, 0.98), (30, 0.95),
             (45, 0.90), (60, 0.65), (90, 0.0)]
    return rows


def drag_stall_table():
    return [(-90, 1.30), (-30, 0.50), (-20, 0.20), (-15, 0.06), (-12, 0.0), (12, 0.0), (14, 0.015), (16, 0.06),
            (18, 0.12), (20, 0.20), (25, 0.36), (30, 0.50), (45, 0.90), (60, 1.15), (90, 1.30)]


def pitch_table(D):
    a = D["alpha"]
    cm = D["CM_vlm"] + D["Cma_fus"] * a * DEG           # VLM (moment ref = CG) + pod/boom increment
    s_hi = (cm[-1] - cm[-2]) / (a[-1] - a[-2])
    s_lo = (cm[1] - cm[0]) / (a[1] - a[0])
    rows = [(-90, 0.90), (-60, 0.75), (-30, float(cm[0] + s_lo * (-30 - a[0]))),
            (-15, float(cm[0] + s_lo * (-15 - a[0])))]
    rows += [(float(ai), float(ci)) for ai, ci in zip(a, cm)]
    rows += [(20, float(cm[-1] + s_hi * 6)), (30, float(cm[-1] + s_hi * 16)), (60, -0.75), (90, -0.90)]
    return rows


def tdata(rows, fmt="{:9.3f} {:10.5f}"):
    return "\n".join("          " + fmt.format(*r) for r in rows)


# =============================================================================================== JSBSim FDM
def fdm_xml(D, C) -> str:
    cg = D["cg"]
    k_i = 1 / (math.pi * D["e"] * D["AR"])
    W_N = D["mass"] * 9.80665
    F_cat = D["mass"] * D["launch_g"] * 9.80665                       # N
    t_rail = math.sqrt(2 * D["rail_len"] / (D["launch_g"] * 9.80665))  # s
    ail_max, ele_max, rud_max = 15.0, 15.0, 25.0
    k_struct = W_N / 0.01
    c_struct = 0.7 * 2 * math.sqrt(k_struct * D["mass"])
    return f"""<?xml version="1.0"?>
<?xml-stylesheet type="text/xsl" href="http://jsbsim.sourceforge.net/JSBSim.xsl"?>
<!--
  TacticalTwinBoom  -  twin-boom pusher tactical ISR UAV (JSBSim 6-DOF FDM)
  AUTO-GENERATED by sim/build_flightgear.py from the converged OpenVSP/VSPAERO pipeline state.
  Frame: structural = pod nose origin, x aft, y right, z up, metres.

  Sources
    geometry / mass / CG / inertia : config/mass_ledger.yaml (full-payload configuration)
    CL(alpha), Cm(alpha)           : VSPAERO VLM alpha sweep (moment ref = CG) + slender-body pod increment
    rate derivatives               : VSPAERO -stab (non-dimensional p b/2V, q c/2V, r b/2V)
    Cn_beta, Cl_beta, C_Y_beta     : VSPAERO + Raymer/Gilruth body increments (dossier 4.3)
    elevator                       : VSPAERO finite difference (Cm_de, CL_de)
    aileron / rudder / alpha-dot   : strip-theory estimates (wing subsurfaces excluded from VLM)
    drag                           : mission polar CD0 {D['CD0']:.5f}, e {D['e']:.3f}, + {D['kb']}(CL-{D['CLb']})^2
    propulsion                     : BEMT 18x14 prop map @ rho {D['rho_launch']} (installed x{THRUST_INSTALL}),
                                     T-Motor AT4130-KV450 class, 1250 W shaft limit
  Ground contact: Kevlar belly skid + wingtip/boom/tail hard points (STRUCTURE) and a retractable
  invisible-to-physics "launch rail cradle" (BOGEY x3) that drops away when the catapult stroke ends.
-->
<fdm_config name="{NAME}" version="2.0" release="BETA"
            xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance"
            xsi:noNamespaceSchemaLocation="http://jsbsim.sourceforge.net/JSBSim.xsd">

  <fileheader>
    <author>UAV design pipeline (OpenVSP 3.56 / VSPAERO 7.2.2)</author>
    <filecreationdate>2026-11-29</filecreationdate>
    <version>1.0</version>
    <description>Twin-boom pusher tactical ISR UAV, MTOM {D['mass']:.2f} kg, span {D['b']:.2f} m</description>
  </fileheader>

  <metrics>
    <wingarea  unit="M2"> {D['S']:.5f} </wingarea>
    <wingspan  unit="M">  {D['b']:.4f} </wingspan>
    <chord     unit="M">  {D['mac']:.5f} </chord>
    <htailarea unit="M2"> {D['S_ht']:.5f} </htailarea>
    <htailarm  unit="M">  {D['x_ac_ht'] - cg[0]:.4f} </htailarm>
    <vtailarea unit="M2"> {D['S_vt']:.5f} </vtailarea>
    <vtailarm  unit="M">  {D['l_v']:.4f} </vtailarm>
    <location name="AERORP" unit="M"> <x> {D['x_ref']:.4f} </x> <y> 0.0 </y> <z> {D['z_ref']:.4f} </z> </location>
    <location name="EYEPOINT" unit="M"> <x> 0.075 </x> <y> 0.0 </y> <z> -0.030 </z> </location>
    <location name="VRP" unit="M"> <x> 0.0 </x> <y> 0.0 </y> <z> 0.0 </z> </location>
  </metrics>

  <!-- ledger Ixz = +integral(x z dm) in body axes -> explicit, non-negated convention -->
  <mass_balance negated_crossproduct_inertia="false">
    <ixx unit="KG*M2"> {D['Ixx']:.4f} </ixx>
    <iyy unit="KG*M2"> {D['Iyy']:.4f} </iyy>
    <izz unit="KG*M2"> {D['Izz']:.4f} </izz>
    <ixy unit="KG*M2"> 0.0 </ixy>
    <ixz unit="KG*M2"> {D['Ixz']:.4f} </ixz>
    <iyz unit="KG*M2"> 0.0 </iyz>
    <emptywt unit="KG"> {D['mass']:.4f} </emptywt>
    <location name="CG" unit="M"> <x> {cg[0]:.4f} </x> <y> {cg[1]:.4f} </y> <z> {cg[2]:.4f} </z> </location>
  </mass_balance>

  <ground_reactions>
{contacts_xml(D, k_struct, c_struct)}
  </ground_reactions>

  <external_reactions>
    <!-- Launch-rail / catapult boost: {D['launch_g']:.2f} g x {D['mass']:.2f} kg = {F_cat:.0f} N for {t_rail:.3f} s
         (rail {D['rail_len']} m, exit {D['rail_v']} m/s per mission_specs.yaml) -->
    <force name="catapult" frame="BODY">
      <location unit="M"> <x> {cg[0]:.4f} </x> <y> 0.0 </y> <z> {cg[2]:.4f} </z> </location>
      <direction> <x> 1.0 </x> <y> 0.0 </y> <z> 0.0 </z> </direction>
    </force>
  </external_reactions>

  <propulsion>
    <engine file="AT4130_KV450">
      <location unit="M"> <x> 0.970 </x> <y> 0.0 </y> <z> {D['z_prop']:.3f} </z> </location>
      <orient unit="DEG"> <roll> 0 </roll> <pitch> 0 </pitch> <yaw> 0 </yaw> </orient>
      <feed> 0 </feed>
      <thruster file="prop_18x14_folding">
        <location unit="M"> <x> {D['x_prop']:.3f} </x> <y> 0.0 </y> <z> {D['z_prop']:.3f} </z> </location>
        <orient unit="DEG"> <roll> 0 </roll> <pitch> 0 </pitch> <yaw> 0 </yaw> </orient>
        <sense> 1 </sense>
      </thruster>
    </engine>
    <!-- dummy (empty) tank: electric engine draws no fuel; battery energy is tracked in systems/electrical -->
    <tank type="FUEL">
      <location unit="M"> <x> {cg[0]:.4f} </x> <y> 0 </y> <z> 0 </z> </location>
      <capacity unit="LBS"> 0.001 </capacity>
      <contents unit="LBS"> 0.001 </contents>
    </tank>
  </propulsion>

  <system name="catapult">
    <property value="0"> systems/catapult/cmd </property>
    <channel name="Launch rail">
      <switch name="systems/catapult/engaged">
        <default value="0"/>
        <test value="1"> systems/catapult/cmd GE 0.5 </test>
      </switch>
      <integrator name="systems/catapult/timer-s">
        <input> systems/catapult/engaged </input>
        <c1> 1.0 </c1>
      </integrator>
      <switch name="systems/catapult/force-lbf">
        <default value="0"/>
        <test logic="AND" value="{F_cat * 0.2248089:.2f}">
          systems/catapult/engaged GE 0.5
          systems/catapult/timer-s LT {t_rail:.3f}
        </test>
        <output> external_reactions/catapult/magnitude </output>
      </switch>
      <switch name="systems/catapult/launched">
        <default value="0"/>
        <test value="1"> systems/catapult/timer-s GE {t_rail:.3f} </test>
      </switch>
      <!-- cradle (retractable BOGEYs) present until the stroke ends -->
      <switch name="systems/catapult/cradle-pos">
        <default value="1"/>
        <test value="0"> systems/catapult/launched GE 0.5 </test>
        <output> gear/gear-pos-norm </output>
      </switch>
    </channel>
  </system>

  <system name="electrical">
    <!-- 6S20P Samsung 50S pack, 2160 Wh; motor eta 0.874 x ESC 0.95; payload 45 W + avionics 14 W -->
    <property value="2160.0"> systems/electrical/capacity-Wh </property>
    <channel name="Battery">
      <fcs_function name="systems/electrical/shaft-power-W">
        <function> <product> <property> propulsion/engine[0]/power-hp </property> <value> 745.7 </value> </product> </function>
      </fcs_function>
      <fcs_function name="systems/electrical/battery-power-W">
        <function> <sum>
          <quotient> <property> systems/electrical/shaft-power-W </property> <value> 0.8303 </value> </quotient>
          <value> 59.0 </value>
        </sum> </function>
      </fcs_function>
      <integrator name="systems/electrical/energy-used-Wh">
        <input> systems/electrical/battery-power-W </input>
        <c1> {1 / 3600:.8f} </c1>
      </integrator>
      <fcs_function name="systems/electrical/soc-pct">
        <function> <product> <value> 100.0 </value>
          <difference> <value> 1.0 </value>
            <quotient> <property> systems/electrical/energy-used-Wh </property> <property> systems/electrical/capacity-Wh </property> </quotient>
          </difference> </product> </function>
        <clipto> <min> 0 </min> <max> 100 </max> </clipto>
      </fcs_function>
      <fcs_function name="systems/electrical/pack-volts">
        <function> <difference>
          <product> <value> 6.0 </value>
            <table> <independentVar> systems/electrical/soc-pct </independentVar>
              <tableData>
                  0  3.00
                  5  3.28
                 10  3.42
                 20  3.54
                 30  3.61
                 40  3.67
                 50  3.73
                 60  3.81
                 70  3.89
                 80  3.97
                 90  4.06
                100  4.18
              </tableData> </table> </product>
          <product> <property> systems/electrical/battery-power-W </property> <value> {0.0048 / 21.6:.7f} </value> </product>
        </difference> </function>
      </fcs_function>
    </channel>
  </system>

  <flight_control name="FCS">
    <channel name="Motor">
      <!-- Outrunner torque limit (Kt 0.0212 N m/A x 80 A ESC ~ 1.7 N m, 2.0 N m used) and back-EMF rpm limit
           (Kv 450 x 0.95 duty x ~22 V ~ 9,400 rpm).  Commanded power = throttle x 1250 W is capped at
           Q_max x omega: this keeps JSBSim's propeller reaction torque (P / omega) physical from 0 rpm. -->
      <fcs_function name="systems/motor/omega-rad_sec">
        <function> <max> <value> 0.01 </value>
          <product> <property> propulsion/engine[0]/propeller-rpm </property> <value> 0.104720 </value> </product>
        </max> </function>
      </fcs_function>
      <fcs_function name="systems/motor/torque-limit-norm">
        <function> <quotient> <product> <value> 2.0 </value> <property> systems/motor/omega-rad_sec </property> </product>
          <value> 1250.0 </value> </quotient> </function>
      </fcs_function>
      <fcs_function name="systems/motor/rpm-limit-norm">
        <function> <quotient> <difference> <value> 9800 </value> <property> propulsion/engine[0]/propeller-rpm </property> </difference>
          <value> 400 </value> </quotient> </function>
        <clipto> <min> 0 </min> <max> 1 </max> </clipto>
      </fcs_function>
      <fcs_function name="systems/motor/throttle-limited">
        <function> <min>
          <property> fcs/throttle-cmd-norm </property>
          <property> systems/motor/torque-limit-norm </property>
          <property> systems/motor/rpm-limit-norm </property>
        </min> </function>
        <clipto> <min> 0 </min> <max> 1 </max> </clipto>
        <output> fcs/throttle-pos-norm </output>
      </fcs_function>
    </channel>
    <channel name="Pitch">
      <summer name="fcs/pitch-trim-sum">
        <input> fcs/elevator-cmd-norm </input>
        <input> fcs/pitch-trim-cmd-norm </input>
        <clipto> <min> -1 </min> <max> 1 </max> </clipto>
      </summer>
      <aerosurface_scale name="fcs/elevator-control">
        <input> fcs/pitch-trim-sum </input>
        <range> <min> -{ele_max * DEG:.4f} </min> <max> {ele_max * DEG:.4f} </max> </range>
        <output> fcs/elevator-pos-rad </output>
      </aerosurface_scale>
      <aerosurface_scale name="fcs/elevator-normalization">
        <input> fcs/elevator-pos-rad </input>
        <domain> <min> -{ele_max * DEG:.4f} </min> <max> {ele_max * DEG:.4f} </max> </domain>
        <range> <min> -1 </min> <max> 1 </max> </range>
        <output> fcs/elevator-pos-norm </output>
      </aerosurface_scale>
    </channel>
    <channel name="Roll">
      <summer name="fcs/roll-trim-sum">
        <input> fcs/aileron-cmd-norm </input>
        <input> fcs/roll-trim-cmd-norm </input>
        <clipto> <min> -1 </min> <max> 1 </max> </clipto>
      </summer>
      <!-- positive = stick right = left aileron TE down / right aileron TE up = right roll -->
      <aerosurface_scale name="fcs/aileron-control">
        <input> fcs/roll-trim-sum </input>
        <range> <min> -{ail_max * DEG:.4f} </min> <max> {ail_max * DEG:.4f} </max> </range>
        <output> fcs/aileron-pos-rad </output>
      </aerosurface_scale>
      <pure_gain name="fcs/left-aileron-norm">
        <input> fcs/roll-trim-sum </input> <gain> 1.0 </gain>
        <output> fcs/left-aileron-pos-norm </output>
      </pure_gain>
      <pure_gain name="fcs/right-aileron-norm">
        <input> fcs/roll-trim-sum </input> <gain> -1.0 </gain>
        <output> fcs/right-aileron-pos-norm </output>
      </pure_gain>
    </channel>
    <channel name="Yaw">
      <summer name="fcs/rudder-command-sum">
        <input> fcs/rudder-cmd-norm </input>
        <input> fcs/yaw-trim-cmd-norm </input>
        <clipto> <min> -1 </min> <max> 1 </max> </clipto>
      </summer>
      <!-- positive = right pedal = rudders TE right = nose right -->
      <aerosurface_scale name="fcs/rudder-control">
        <input> fcs/rudder-command-sum </input>
        <range> <min> -{rud_max * DEG:.4f} </min> <max> {rud_max * DEG:.4f} </max> </range>
        <output> fcs/rudder-pos-rad </output>
      </aerosurface_scale>
      <pure_gain name="fcs/rudder-normalization">
        <input> fcs/rudder-command-sum </input> <gain> 1.0 </gain>
        <output> fcs/rudder-pos-norm </output>
      </pure_gain>
    </channel>
    <channel name="Flaps">
      <kinematic name="fcs/flaps-control">
        <input> fcs/flap-cmd-norm </input>
        <traverse>
          <setting> <position> 0 </position> <time> 0 </time> </setting>
          <setting> <position> 30 </position> <time> 3 </time> </setting>
        </traverse>
        <output> fcs/flap-pos-deg </output>
      </kinematic>
      <aerosurface_scale name="fcs/flap-normalization">
        <input> fcs/flap-pos-deg </input>
        <domain> <min> 0 </min> <max> 30 </max> </domain>
        <range> <min> 0 </min> <max> 1 </max> </range>
        <output> fcs/flap-pos-norm </output>
      </aerosurface_scale>
    </channel>
  </flight_control>

  <aerodynamics>
    <function name="aero/function/kCLge">
      <description>Ground-effect lift factor (wing height / span)</description>
      <table> <independentVar> aero/h_b-mac-ft </independentVar>
        <tableData>
          0.00 1.20
          0.10 1.12
          0.20 1.07
          0.40 1.03
          0.60 1.01
          1.00 1.00
        </tableData> </table>
    </function>
    <function name="aero/coefficient/CL-basic">
      <description>CL(alpha), delta_e = 0, VSPAERO VLM sweep capped at CLmax_clean {D['CLmax']}</description>
      <table> <independentVar lookup="row"> aero/alpha-deg </independentVar>
        <tableData>
{tdata(lift_table(D))}
        </tableData> </table>
    </function>
    <function name="aero/coefficient/CL-total-est">
      <sum> <property> aero/coefficient/CL-basic </property>
        <product> <value> {D['dCL_flap']:.3f} </value> <property> fcs/flap-pos-norm </property> </product>
        <product> <value> {D['CL_de']:.4f} </value> <property> fcs/elevator-pos-rad </property> </product>
      </sum>
    </function>

    <axis name="LIFT">
      <function name="aero/force/Lift_alpha">
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property>
          <property> aero/function/kCLge </property> <property> aero/coefficient/CL-basic </property> </product>
      </function>
      <function name="aero/force/Lift_flap">
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property>
          <property> aero/function/kCLge </property> <property> fcs/flap-pos-norm </property> <value> {D['dCL_flap']:.3f} </value> </product>
      </function>
      <function name="aero/force/Lift_elevator">
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property>
          <property> fcs/elevator-pos-rad </property> <value> {D['CL_de']:.4f} </value> </product>
      </function>
      <function name="aero/force/Lift_q">
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property>
          <property> velocities/q-aero-rad_sec </property> <property> aero/ci2vel </property> <value> {D['CLq']:.4f} </value> </product>
      </function>
      <function name="aero/force/Lift_alphadot">
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property>
          <property> aero/alphadot-rad_sec </property> <property> aero/ci2vel </property> <value> {C['CLad']:.4f} </value> </product>
      </function>
    </axis>

    <axis name="DRAG">
      <function name="aero/force/Drag_basic">
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property> <value> {D['CD0']:.5f} </value> </product>
      </function>
      <function name="aero/force/Drag_induced">
        <description>CL^2 / (pi e AR), e = {D['e']}</description>
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property> <value> {k_i:.5f} </value>
          <pow> <property> aero/coefficient/CL-total-est </property> <value> 2 </value> </pow> </product>
      </function>
      <function name="aero/force/Drag_profile_CL">
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property> <value> {D['kb']} </value>
          <pow> <difference> <property> aero/coefficient/CL-basic </property> <value> {D['CLb']} </value> </difference> <value> 2 </value> </pow> </product>
      </function>
      <function name="aero/force/Drag_stall">
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property>
          <table> <independentVar lookup="row"> aero/alpha-deg </independentVar>
            <tableData>
{tdata(drag_stall_table())}
            </tableData> </table> </product>
      </function>
      <function name="aero/force/Drag_beta">
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property> <value> 0.15 </value>
          <pow> <property> aero/beta-rad </property> <value> 2 </value> </pow> </product>
      </function>
      <function name="aero/force/Drag_flap">
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property>
          <property> fcs/flap-pos-norm </property> <value> 0.025 </value> </product>
      </function>
      <function name="aero/force/Drag_controls">
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property> <value> 0.04 </value>
          <sum> <abs> <property> fcs/elevator-pos-rad </property> </abs> <abs> <property> fcs/rudder-pos-rad </property> </abs>
                <abs> <property> fcs/aileron-pos-rad </property> </abs> </sum> </product>
      </function>
    </axis>

    <axis name="SIDE">
      <function name="aero/force/Side_beta">
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property>
          <property> aero/beta-rad </property> <value> {D['CYb']:.4f} </value> </product>
      </function>
      <function name="aero/force/Side_rudder">
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property>
          <property> fcs/rudder-pos-rad </property> <value> {-C['CYdr']:.4f} </value> </product>
      </function>
      <function name="aero/force/Side_p">
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property>
          <property> velocities/p-aero-rad_sec </property> <property> aero/bi2vel </property> <value> {D['CYp']:.4f} </value> </product>
      </function>
      <function name="aero/force/Side_r">
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property>
          <property> velocities/r-aero-rad_sec </property> <property> aero/bi2vel </property> <value> {D['CYr']:.4f} </value> </product>
      </function>
    </axis>

    <axis name="ROLL">
      <function name="aero/moment/Roll_beta">
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property> <property> metrics/bw-ft </property>
          <property> aero/beta-rad </property> <value> {D['Clb']:.4f} </value> </product>
      </function>
      <function name="aero/moment/Roll_p">
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property> <property> metrics/bw-ft </property>
          <property> velocities/p-aero-rad_sec </property> <property> aero/bi2vel </property> <value> {D['Clp']:.4f} </value> </product>
      </function>
      <function name="aero/moment/Roll_r">
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property> <property> metrics/bw-ft </property>
          <property> velocities/r-aero-rad_sec </property> <property> aero/bi2vel </property> <value> {D['Clr']:.4f} </value> </product>
      </function>
      <function name="aero/moment/Roll_aileron">
        <description>Cl_da = {C['Clda']:.4f} /rad (strip theory, ailerons y = {C['y_ail'][0]:.3f}-{C['y_ail'][1]:.3f} m)</description>
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property> <property> metrics/bw-ft </property>
          <property> fcs/aileron-pos-rad </property> <value> {C['Clda']:.4f} </value>
          <table> <independentVar lookup="row"> aero/alpha-deg </independentVar>
            <tableData>
              -20  0.40
              -14  1.00
               12  1.00
               16  0.60
               25  0.35
               90  0.20
            </tableData> </table> </product>
      </function>
      <function name="aero/moment/Roll_rudder">
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property> <property> metrics/bw-ft </property>
          <property> fcs/rudder-pos-rad </property> <value> {-C['Cldr']:.4f} </value> </product>
      </function>
    </axis>

    <axis name="PITCH">
      <function name="aero/moment/Pitch_alpha">
        <description>Cm(alpha) about the CG: VLM sweep + pod/boom increment (SM 12 % MAC)</description>
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property> <property> metrics/cbarw-ft </property>
          <table> <independentVar lookup="row"> aero/alpha-deg </independentVar>
            <tableData>
{tdata(pitch_table(D))}
            </tableData> </table> </product>
      </function>
      <function name="aero/moment/Pitch_elevator">
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property> <property> metrics/cbarw-ft </property>
          <property> fcs/elevator-pos-rad </property> <value> {D['Cm_de']:.4f} </value> </product>
      </function>
      <function name="aero/moment/Pitch_q">
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property> <property> metrics/cbarw-ft </property>
          <property> velocities/q-aero-rad_sec </property> <property> aero/ci2vel </property> <value> {D['Cmq']:.4f} </value> </product>
      </function>
      <function name="aero/moment/Pitch_alphadot">
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property> <property> metrics/cbarw-ft </property>
          <property> aero/alphadot-rad_sec </property> <property> aero/ci2vel </property> <value> {C['Cmad']:.4f} </value> </product>
      </function>
      <function name="aero/moment/Pitch_flap">
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property> <property> metrics/cbarw-ft </property>
          <property> fcs/flap-pos-norm </property> <value> -0.030 </value> </product>
      </function>
    </axis>

    <axis name="YAW">
      <function name="aero/moment/Yaw_beta">
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property> <property> metrics/bw-ft </property>
          <property> aero/beta-rad </property> <value> {D['Cnb']:.4f} </value> </product>
      </function>
      <function name="aero/moment/Yaw_r">
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property> <property> metrics/bw-ft </property>
          <property> velocities/r-aero-rad_sec </property> <property> aero/bi2vel </property> <value> {D['Cnr']:.4f} </value> </product>
      </function>
      <function name="aero/moment/Yaw_p">
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property> <property> metrics/bw-ft </property>
          <property> velocities/p-aero-rad_sec </property> <property> aero/bi2vel </property> <value> {D['Cnp']:.4f} </value> </product>
      </function>
      <function name="aero/moment/Yaw_rudder">
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property> <property> metrics/bw-ft </property>
          <property> fcs/rudder-pos-rad </property> <value> {C['Cndr']:.4f} </value> </product>
      </function>
      <function name="aero/moment/Yaw_aileron_adverse">
        <product> <property> aero/qbar-psf </property> <property> metrics/Sw-sqft </property> <property> metrics/bw-ft </property>
          <property> fcs/aileron-pos-rad </property> <property> aero/coefficient/CL-basic </property> <value> {C['Cnda_per_CL']:.4f} </value> </product>
      </function>
    </axis>
  </aerodynamics>
</fdm_config>
"""


def contacts_xml(D, k, c) -> str:
    cg = D["cg"]
    semi = D["b"] / 2
    zt = D["z_wing"] + (semi - D["y_break"]) * math.tan(2.5 * DEG)
    xt = D["x_c4"]
    S = [  # STRUCTURE hard points
        ("SKID_FWD", 0.20, 0.0, -0.100), ("SKID_AFT", 0.72, 0.0, -0.100),
        ("SKID_AFT_L", 0.65, -0.03, -0.100), ("SKID_AFT_R", 0.65, 0.03, -0.100),
        ("NOSE", 0.00, 0.0, -0.010), ("GIMBAL_DOME", 0.075, 0.0, -0.092),
        ("WINGTIP_L", xt, -semi, zt), ("WINGTIP_R", xt, semi, zt),
        ("BOOM_END_L", D["x_boom1"], -D["boom_y"], D["z_boom"] - 0.0125),
        ("BOOM_END_R", D["x_boom1"], D["boom_y"], D["z_boom"] - 0.0125),
        ("STAB_TIP_L", D["x_ht_le"] + D["ht_c"], -D["boom_y"], D["z_ht"] + 0.02),
        ("STAB_TIP_R", D["x_ht_le"] + D["ht_c"], D["boom_y"], D["z_ht"] + 0.02),
        ("PROP_HUB", D["x_prop"], 0.0, D["z_prop"] - 0.03),
    ]
    out = []
    for n, x, y, z in S:
        out.append(f"""    <contact type="STRUCTURE" name="{n}">
      <location unit="M"> <x> {x:.4f} </x> <y> {y:.4f} </y> <z> {z:.4f} </z> </location>
      <static_friction> 0.45 </static_friction> <dynamic_friction> 0.35 </dynamic_friction>
      <spring_coeff unit="N/M"> {k:.0f} </spring_coeff> <damping_coeff unit="N/M/SEC"> {c:.0f} </damping_coeff>
    </contact>""")
    # launch-rail cradle: ~10 deg nose-up, prop disk clear of the ground; retracts after the stroke
    B = [("CRADLE_FRONT", 0.30, 0.0, -0.400), ("CRADLE_REAR_L", 0.70, -0.20, -0.330),
         ("CRADLE_REAR_R", 0.70, 0.20, -0.330)]
    for n, x, y, z in B:
        out.append(f"""    <contact type="BOGEY" name="{n}">
      <location unit="M"> <x> {x:.3f} </x> <y> {y:.3f} </y> <z> {z:.3f} </z> </location>
      <static_friction> 0.80 </static_friction> <dynamic_friction> 0.50 </dynamic_friction> <rolling_friction> 0.015 </rolling_friction>
      <spring_coeff unit="N/M"> 9000 </spring_coeff> <damping_coeff unit="N/M/SEC"> 450 </damping_coeff>
      <max_steer unit="DEG"> 0 </max_steer> <brake_group> NONE </brake_group> <retractable> 1 </retractable>
    </contact>""")
    return "\n".join(out)


# =============================================================================================== propulsion files
def engine_xml():
    return """<?xml version="1.0"?>
<!-- T-Motor AT4130-KV450 class outrunner (catalogue-class: Kv 450, Rm 32 mOhm, 408 g).
     Shaft-power limit 1250 W = max-climb operating point of the pipeline (1561 W battery, eta_m 0.874, ESC 0.95). -->
<electric_engine name="AT4130_KV450">
  <power unit="WATTS"> 1250.0 </power>
</electric_engine>
"""


def prop_xml(D):
    J, CT, CP = prop_map(18, 14, round(D["rho_launch"], 2), round(D["mu_launch"], 7))
    CT = CT * THRUST_INSTALL
    rows_t = [(float(j), float(t)) for j, t in zip(J, CT)]
    rows_p = [(float(j), float(max(p, -0.2))) for j, p in zip(J, CP)]
    jl = float(J[-1])
    for jx in (jl + 0.3, 2.5, 4.0):
        rows_t.append((jx, float(min(CT[-1], 0.0) - 0.02 * (jx - jl))))
        rows_p.append((jx, float(min(CP[-1], 0.0) - 0.03 * (jx - jl))))
    ixx = 2 * 0.024 * D["prop_R"] ** 2 / 3 + 0.15 * 0.025 ** 2      # blades + motor bell, kg m^2
    return f"""<?xml version="1.0"?>
<!-- 18x14 in 2-blade folding carbon pusher propeller.
     C_THRUST / C_POWER from the pipeline BEMT model (Prandtl tip/hub loss, Re-dependent sections)
     at rho = {D['rho_launch']} kg/m^3, 5000 rpm; C_THRUST includes the {THRUST_INSTALL} pusher installation factor. -->
<propeller name="prop_18x14_folding">
  <ixx unit="KG*M2"> {ixx:.6f} </ixx>
  <diameter unit="IN"> 18.0 </diameter>
  <numblades> 2 </numblades>
  <minpitch> 26.3 </minpitch>
  <maxpitch> 26.3 </maxpitch>
  <table name="C_THRUST" type="internal">
    <tableData>
{tdata(rows_t, "{:8.4f} {:9.5f}")}
    </tableData>
  </table>
  <table name="C_POWER" type="internal">
    <tableData>
{tdata(rows_p, "{:8.4f} {:9.5f}")}
    </tableData>
  </table>
</propeller>
"""


# =============================================================================================== visual model
def read_stl(path):
    d = path.read_bytes()
    n = int(np.frombuffer(d[80:84], np.uint32)[0])
    dt = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    t = np.frombuffer(d[84:84 + 50 * n], dt, count=n)
    return t["v"].astype(float) * 1e-3          # (n,3,3) metres


def components(tris):
    V = tris.reshape(-1, 3)
    u, inv = np.unique(np.round(V, 6), axis=0, return_inverse=True)
    F = inv.reshape(-1, 3)
    parent = list(range(len(u)))

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a
    for a, b, c in F:
        for p, q in ((a, b), (b, c)):
            rp, rq = find(p), find(q)
            if rp != rq:
                parent[rp] = rq
    lab = np.array([find(f[0]) for f in F])
    return [tris[lab == L] for L in np.unique(lab)]


def split_poly(poly, n, d):
    """Sutherland-Hodgman split of a convex polygon by plane n.x = d -> (front, back)."""
    front, back = [], []
    m = len(poly)
    for i in range(m):
        a, b = poly[i], poly[(i + 1) % m]
        da, db = np.dot(n, a) - d, np.dot(n, b) - d
        if da >= 0:
            front.append(a)
        if da <= 0:
            back.append(a)
        if (da > 0 and db < 0) or (da < 0 and db > 0):
            p = a + (b - a) * (da / (da - db))
            front.append(p)
            back.append(p)
    return front, back


def cut(tris, planes):
    polys = [list(t) for t in tris]
    for n, d in planes:
        n = np.asarray(n, float)
        new = []
        for p in polys:
            f, b = split_poly(p, n, d)
            for q in (f, b):
                if len(q) >= 3:
                    new.append(q)
        polys = new
    out = []
    for p in polys:
        for i in range(1, len(p) - 1):
            t = np.array([p[0], p[i], p[i + 1]])
            if np.linalg.norm(np.cross(t[1] - t[0], t[2] - t[0])) > 1e-12:
                out.append(t)
    return np.array(out)


def plane_vertical_through(p1, p2):
    """Plane containing the line p1-p2 and the z axis (normal points aft-ish)."""
    t = np.array(p2) - np.array(p1)
    n = np.cross(t, [0, 0, 1.0])
    if n[0] < 0:
        n = -n
    n /= np.linalg.norm(n)
    return n, float(np.dot(n, p1))


def plane_through_y(p1, p2):
    """Plane containing the line p1-p2 (in an x-z plane) and the y axis (normal aft-ish)."""
    t = np.array(p2) - np.array(p1)
    n = np.cross([0, 1.0, 0], t)
    if n[0] < 0:
        n = -n
    n /= np.linalg.norm(n)
    return n, float(np.dot(n, p1))


def build_visual(D):
    tris = read_stl(ROOT / "outputs" / "uav_oml.stl")
    comps = components(tris)
    named = {}
    for c in comps:
        lo, hi = c.reshape(-1, 3).min(0), c.reshape(-1, 3).max(0)
        if lo[0] < 0.01:
            named["Pod"] = c
        elif hi[1] - lo[1] > 2.0:
            named["Wing"] = c
        elif lo[0] > 0.9 and hi[0] < 1.1:
            named.setdefault("Prop", []).append(c)
        elif lo[0] > 1.1:
            named["Tail"] = c
        elif hi[1] < 0:
            named["Boom_L"] = c
        else:
            named["Boom_R"] = c
    named["Prop"] = np.concatenate(named["Prop"])
    semi = D["b"] / 2
    yb = D["y_break"]
    f = 1 - D["cs_frac"]
    x_le = lambda y: D["x_c4"] - 0.25 * chord(D, y)          # c/4 line unswept (dossier 3)
    xh = lambda y: x_le(y) + f * chord(D, y)
    za = D["z_wing"]
    ya0, ya1 = D["aileron_eta"][0] * semi, D["aileron_eta"][1] * semi
    yf0, yf1 = D["flap_eta"][0] * semi, D["flap_eta"][1] * semi
    gap = 0.02
    hinge = {}
    # --- wing: cut by spanwise stations and the two hinge planes
    ystations = [yf0, yb - gap, yb + gap, yf1, ya0, ya1]
    planes = []
    for y in ystations:
        planes += [((0, 1, 0), y), ((0, 1, 0), -y)]
    p_in = ((1, 0, 0), xh(0.0))
    pR = plane_vertical_through((xh(0.6), 0.6, za), (xh(1.3), 1.3, za))
    pL = plane_vertical_through((xh(0.6), -0.6, za), (xh(1.3), -1.3, za))
    planes += [p_in, pR, pL]
    W = cut(named["Wing"], planes)
    parts = {k: [] for k in ("Wing", "Aileron_L", "Aileron_R", "Flap_L_in", "Flap_R_in", "Flap_L_out", "Flap_R_out")}
    for t in W:
        cx, cy, _ = t.mean(0)
        ay = abs(cy)
        side = "R" if cy > 0 else "L"
        aft = cx > xh(cy) if ay > yb else cx > xh(0.0)
        if aft and ya0 < ay < ya1:
            parts[f"Aileron_{side}"].append(t)
        elif aft and yf0 < ay < yb - gap:
            parts[f"Flap_{side}_in"].append(t)
        elif aft and yb + gap < ay < yf1:
            parts[f"Flap_{side}_out"].append(t)
        else:
            parts["Wing"].append(t)
    for s, sg in (("R", 1), ("L", -1)):
        hinge[f"Aileron_{s}"] = ((xh(ya0), sg * ya0, za), (xh(ya1), sg * ya1, za + (ya1 - yb) * math.tan(2.5 * DEG)))
        hinge[f"Flap_{s}_in"] = ((xh(0.0), sg * yf0, za), (xh(0.0), sg * (yb - gap), za))
        hinge[f"Flap_{s}_out"] = ((xh(yb + gap), sg * (yb + gap), za), (xh(yf1), sg * yf1, za))
    za_t = za + (ya1 - yb) * math.tan(2.5 * DEG)
    hinge["Aileron_R"] = ((xh(ya0), ya0, za + (ya0 - yb) * math.tan(2.5 * DEG)), (xh(ya1), ya1, za_t))
    hinge["Aileron_L"] = ((xh(ya0), -ya0, za + (ya0 - yb) * math.tan(2.5 * DEG)), (xh(ya1), -ya1, za_t))
    # --- tail: elevator (30 % c) and rudders (35 % c)
    x_eh = D["x_ht_le"] + 0.70 * D["ht_c"]
    y_el = D["boom_y"] - 0.02
    z0r, z1r = D["z_boom"] + 0.035, D["z_ht"] - 0.03
    tan_le = math.tan(25 * DEG)
    vt_x_le = lambda z: D["x_vt_le"] + (z - D["z_boom"]) * tan_le
    vt_c = lambda z: D["vt_cr"] - (D["vt_cr"] - D["vt_ct"]) * (z - D["z_boom"]) / D["vt_h"]
    vt_xh = lambda z: vt_x_le(z) + 0.65 * vt_c(z)
    pr = plane_through_y((vt_xh(z0r), 0, z0r), (vt_xh(z1r), 0, z1r))
    tplanes = [((1, 0, 0), x_eh), ((0, 1, 0), y_el), ((0, 1, 0), -y_el), ((0, 0, 1), z0r), ((0, 0, 1), z1r), pr]
    T = cut(named["Tail"], tplanes)
    parts.update({"Tail": [], "Elevator": [], "Rudder_L": [], "Rudder_R": []})
    for t in T:
        cx, cy, cz = t.mean(0)
        if cz > z1r and abs(cy) < y_el and cx > x_eh:
            parts["Elevator"].append(t)
        elif abs(cy) > 0.45 and z0r < cz < z1r and np.dot(pr[0], (cx, cy, cz)) > pr[1]:
            parts["Rudder_R" if cy > 0 else "Rudder_L"].append(t)
        else:
            parts["Tail"].append(t)
    zh = D["z_ht"]
    hinge["Elevator"] = ((x_eh, -y_el, zh), (x_eh, y_el, zh))
    for s, sg in (("R", 1), ("L", -1)):
        hinge[f"Rudder_{s}"] = ((vt_xh(z0r), sg * D["boom_y"], z0r), (vt_xh(z1r), sg * D["boom_y"], z1r))
    for k in ("Pod", "Boom_L", "Boom_R", "Prop"):
        parts[k] = list(named[k])
    parts = {k: np.array(v) for k, v in parts.items()}
    # --- extra visual parts: belly skid, launch cradle, prop disc
    parts["Skid"] = box(0.175, 0.725, -0.03, 0.03, -0.100, -0.088)
    cr = []
    cr += list(box(0.29, 0.31, -0.012, 0.012, -0.400, -0.088))                 # front post
    for y in (-0.20, 0.20):
        cr += list(box(0.69, 0.71, y - 0.012, y + 0.012, -0.330, -0.085))      # rear posts
    cr += list(box(0.69, 0.71, -0.20, 0.20, -0.110, -0.088))                   # rear cross-beam
    cr += list(box(0.29, 0.71, -0.012, 0.012, -0.110, -0.088))                 # keel rail
    parts["LaunchCradle"] = np.array(cr)
    parts["PropDisc"] = disc(D["x_prop"] + 0.003, D["z_prop"], D["prop_R"])
    return parts, hinge


def box(x0, x1, y0, y1, z0, z1):
    v = np.array([[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
                  [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]])
    q = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
    out = []
    for a, b, c, d in q:
        out += [v[[a, b, c]], v[[a, c, d]]]
    return np.array(out)


def disc(x, zc, R, n=48):
    out = []
    for i in range(n):
        a0, a1 = 2 * math.pi * i / n, 2 * math.pi * (i + 1) / n
        out.append([[x, 0, zc], [x, R * math.cos(a0), zc + R * math.sin(a0)], [x, R * math.cos(a1), zc + R * math.sin(a1)]])
    return np.array(out)


MATERIALS = [  # name, rgb, transparency
    ("airframe_white", (0.93, 0.93, 0.92), 0.0),
    ("pod_grey", (0.62, 0.65, 0.68), 0.0),
    ("carbon", (0.12, 0.12, 0.13), 0.0),
    ("control_orange", (0.98, 0.50, 0.10), 0.0),
    ("prop_black", (0.05, 0.05, 0.05), 0.0),
    ("prop_disc", (0.25, 0.25, 0.25), 0.80),
    ("cradle_yellow", (0.95, 0.80, 0.10), 0.0),
]
PART_MAT = {"Pod": 1, "Wing": 0, "Tail": 0, "Boom_L": 2, "Boom_R": 2, "Prop": 4, "PropDisc": 5, "Skid": 2,
            "LaunchCradle": 6}


def write_ac(parts, path):
    lines = ["AC3Db"]
    for name, (r, g, b), tr in MATERIALS:
        lines.append(f'MATERIAL "{name}" rgb {r:.3f} {g:.3f} {b:.3f}  amb {r:.3f} {g:.3f} {b:.3f}  emis 0 0 0  '
                     f'spec 0.35 0.35 0.35  shi 40  trans {tr:.2f}')
    lines += ["OBJECT world", f"kids {len(parts)}"]
    for name, tris in parts.items():
        mat = PART_MAT.get(name, 3)
        V = tris.reshape(-1, 3)
        u, inv = np.unique(np.round(V, 6), axis=0, return_inverse=True)
        F = inv.reshape(-1, 3)
        lines += ["OBJECT poly", f'name "{name}"', "crease 40.0", f"numvert {len(u)}"]
        lines += [f"{x:.6f} {z:.6f} {-y:.6f}" for x, y, z in u]          # AC3D is y-up
        lines.append(f"numsurf {len(F)}")
        for a, b, c in F:
            lines += ["SURF 0x30", f"mat {mat}", "refs 3", f"{a} 0 0", f"{b} 0 0", f"{c} 0 0"]
        lines.append("kids 0")
    path.write_text("\n".join(lines) + "\n", encoding="ascii")


def model_xml(hinge, D):
    def rot(obj, prop, factor):
        (x1, y1, z1), (x2, y2, z2) = hinge[obj]
        return f"""  <animation>
    <type>rotate</type>
    <object-name>{obj}</object-name>
    <property>{prop}</property>
    <factor>{factor}</factor>
    <axis>
      <x1-m>{x1:.4f}</x1-m> <y1-m>{y1:.4f}</y1-m> <z1-m>{z1:.4f}</z1-m>
      <x2-m>{x2:.4f}</x2-m> <y2-m>{y2:.4f}</y2-m> <z2-m>{z2:.4f}</z2-m>
    </axis>
  </animation>"""
    # all wing/tail hinge axes are ordered with increasing y (rotation about +y => TE down);
    # rudder axes point up (+z => TE to the right)
    for k in list(hinge):
        p1, p2 = hinge[k]
        if k.startswith("Rudder"):
            if p2[2] < p1[2]:
                hinge[k] = (p2, p1)
        elif p2[1] < p1[1]:
            hinge[k] = (p2, p1)
    anims = [
        rot("Aileron_L", "surface-positions/left-aileron-pos-norm", 15),
        rot("Aileron_R", "surface-positions/right-aileron-pos-norm", 15),
        rot("Elevator", "surface-positions/elevator-pos-norm", 15),
        rot("Rudder_L", "surface-positions/rudder-pos-norm", 25),
        rot("Rudder_R", "surface-positions/rudder-pos-norm", 25),
    ] + [rot(f"Flap_{s}_{p}", "surface-positions/flap-pos-norm", 30) for s in "LR" for p in ("in", "out")]
    return f"""<?xml version="1.0"?>
<!-- TacticalTwinBoom visual model: outputs/uav_oml.stl (mm -> m) with control surfaces split at their hinge lines.
     Model frame = JSBSim structural frame: origin pod nose, x aft, y right, z up (VRP at origin).
     AUTO-GENERATED by sim/build_flightgear.py -->
<PropertyList>
  <path>uav_visual.ac</path>
  <offsets> <x-m>0</x-m> <y-m>0</y-m> <z-m>0</z-m> </offsets>

{chr(10).join(anims)}

  <animation>
    <type>spin</type>
    <object-name>Prop</object-name>
    <property>engines/engine[0]/rpm</property>
    <factor>1</factor>
    <center> <x-m>{D['x_prop']:.3f}</x-m> <y-m>0</y-m> <z-m>{D['z_prop']:.3f}</z-m> </center>
    <axis> <x>1</x> <y>0</y> <z>0</z> </axis>
  </animation>
  <animation>
    <type>select</type>
    <object-name>Prop</object-name>
    <condition> <less-than> <property>engines/engine[0]/rpm</property> <value>1200</value> </less-than> </condition>
  </animation>
  <animation>
    <type>select</type>
    <object-name>PropDisc</object-name>
    <condition> <greater-than-equals> <property>engines/engine[0]/rpm</property> <value>1200</value> </greater-than-equals> </condition>
  </animation>
  <animation>
    <type>select</type>
    <object-name>LaunchCradle</object-name>
    <condition> <greater-than> <property>fdm/jsbsim/systems/catapult/cradle-pos</property> <value>0.5</value> </greater-than> </condition>
  </animation>
</PropertyList>
"""


# =============================================================================================== FlightGear config
def set_xml():
    return f"""<?xml version="1.0"?>
<!-- TacticalTwinBoom - FlightGear master configuration. AUTO-GENERATED by sim/build_flightgear.py -->
<PropertyList>
  <sim>
    <description>TacticalTwinBoom ISR UAV (twin-boom pusher)</description>
    <long-description>15 kg, 2.8 m span twin-boom pusher tactical ISR / mapping UAV from the OpenVSP/VSPAERO
      design pipeline. Electric (6S20P Li-Ion, 2160 Wh), rail/catapult launched (Shift+L), belly-skid recovery.</long-description>
    <author>UAV design pipeline</author>
    <status>beta</status>
    <aircraft-version>1.0</aircraft-version>
    <tags> <tag>uav</tag> <tag>electric</tag> <tag>single-engine</tag> <tag>propeller</tag> <tag>pusher</tag> <tag>twin-boom</tag> </tags>
    <rating> <FDM type="int">3</FDM> <systems type="int">2</systems> <cockpit type="int">1</cockpit> <model type="int">3</model> </rating>

    <flight-model>jsb</flight-model>
    <aero>{NAME}</aero>

    <model>
      <path>Aircraft/{NAME}/Models/uav_visual.xml</path>
    </model>

    <!-- chase / helicopter views: sit 6 m behind this small airframe instead of the default 25 m -->
    <chase-distance-m type="double" archive="y">-6.0</chase-distance-m>

    <view n="0">
      <name>Nose Camera (EO/IR gimbal)</name>
      <internal archive="y">true</internal>
      <config>
        <x-offset-m archive="y">0.0</x-offset-m>
        <y-offset-m archive="y">-0.03</y-offset-m>
        <z-offset-m archive="y">0.02</z-offset-m>
        <pitch-offset-deg>-4</pitch-offset-deg>
        <default-field-of-view-deg>70</default-field-of-view-deg>
        <limits> <enabled type="bool">false</enabled> </limits>
      </config>
    </view>

    <hud>
      <path n="1">Aircraft/{NAME}/Huds/uav-hud.xml</path>
      <visibility n="1">true</visibility>
      <enable3d n="1">false</enable3d>
      <current-path type="int">1</current-path>
    </hud>

    <flaps>
      <setting>0.0</setting>
      <setting>0.5</setting>
      <setting>1.0</setting>
    </flaps>

    <help>
      <title>TacticalTwinBoom UAV</title>
      <key> <name>Shift+L</name> <desc>Launch-rail catapult boost (sets full throttle)</desc> </key>
      <key> <name>right mouse</name> <desc>cycle mouse mode: pointer / yoke / view</desc> </key>
      <key> <name>PgUp / PgDn</name> <desc>throttle up / down</desc> </key>
      <key> <name>[ / ]</name> <desc>flaps up / down</desc> </key>
      <key> <name>h</name> <desc>cycle HUD (UAV HUD is HUD 1)</desc> </key>
      <key> <name>v / Shift+v</name> <desc>next / previous view (starts in Chase View)</desc> </key>
      <line>Rail exit ~18 m/s; hold ~8 deg nose-up and full throttle; climb at 20-23 m/s.</line>
      <line>Cruise 22 m/s (43 kt) at ~25 % throttle; stall 13 m/s (25 kt) clean.</line>
      <line>Land on the belly skid: flaps full, 16-17 m/s, flare gently.</line>
    </help>
  </sim>

  <controls>
    <gear> <gear-down type="bool">true</gear-down> </gear>
    <engines> <engine n="0"> <throttle type="double">0.0</throttle> </engine> </engines>
  </controls>

  <input>
    <keyboard>
      <key n="76">
        <name>L</name>
        <desc>Launch-rail catapult boost</desc>
        <binding> <command>nasal</command> <script>tacuav.launch();</script> </binding>
      </key>
    </keyboard>
  </input>

  <nasal>
    <tacuav>
      <file>Aircraft/{NAME}/Nasal/tacuav.nas</file>
    </tacuav>
  </nasal>
</PropertyList>
"""


NASAL = r"""# TacticalTwinBoom helper: catapult launch, start-up view + HUD.
var CAT = "/fdm/jsbsim/systems/catapult/";

var launch = func {
    if (getprop(CAT ~ "launched")) { gui.popupTip("Already launched - File > Reset (Shift+Esc) re-arms the rail", 3); return; }
    if (getprop(CAT ~ "cmd")) return;
    setprop("/controls/engines/engine[0]/throttle", 1.0);
    setprop(CAT ~ "cmd", 1);
    gui.popupTip("CATAPULT: 4.7 g rail stroke - full throttle, hold ~8 deg nose-up", 4);
};

var startup = func {
    setprop(CAT ~ "cmd", 0);
    # start in the Chase View
    var views = props.globals.getNode("/sim").getChildren("view");
    forindex (var i; views) {
        var n = views[i].getNode("name");
        if (n != nil and n.getValue() == "Chase View") {
            setprop("/sim/current-view/view-number", i);
            break;
        }
    }
    # UAV HUD on
    setprop("/sim/hud/current-path", 1);
    setprop("/sim/hud/visibility[1]", 1);
    gui.popupTip("TacticalTwinBoom on the launch rail - press Shift+L to launch", 6);
};

setlistener("/sim/signals/fdm-initialized", func { settimer(startup, 0.5); }, 0, 0);
setlistener("/sim/signals/reinit", func { setprop(CAT ~ "cmd", 0); }, 0, 0);
"""


def hud_xml():
    def label(name, x, y, fmt, prop, factor=None, w=90, halign="left", cond=None):
        fac = f"\n      <factor>{factor}</factor>" if factor is not None else ""
        c = f"\n    <condition>{cond}</condition>" if cond else ""
        inp = f"""
    <input>
      <property>{prop}</property>{fac}
    </input>""" if prop else ""
        return f"""  <label>
    <name>{name}</name>
    <x>{x}</x> <y>{y}</y> <width>{w}</width> <height>12</height>
    <format>{fmt}</format>
    <halign>{halign}</halign>
    <box>false</box>{inp}{c}
  </label>"""

    def tape(name, x, y, w, h, opt, prop, factor, span, maj, mnr, minv=None):
        mn = f"\n      <min>{minv}</min>" if minv is not None else ""
        return f"""  <tape>
    <name>{name}</name>
    <x>{x}</x> <y>{y}</y> <width>{w}</width> <height>{h}</height>
    <option>{opt}</option>
    <option>vertical</option>
    <major-divisions>{maj}</major-divisions>
    <minor-divisions>{mnr}</minor-divisions>
    <display-span>{span}</display-span>
    <tick-bottom>true</tick-bottom> <tick-top>true</tick-top> <tick-right>false</tick-right> <tick-left>false</tick-left>
    <cap-bottom>false</cap-bottom> <cap-top>false</cap-top>
    <cap-right>{'true' if opt == 'left' else 'false'}</cap-right> <cap-left>{'true' if opt == 'right' else 'false'}</cap-left>
    <marker-offset>0.0</marker-offset>
    <enable-pointer>true</enable-pointer>
    <pointer-type>fixed</pointer-type>
    <tick-type>line</tick-type>
    <tick-length>variable</tick-length>
    <input>
      <property>{prop}</property>
      <factor>{factor}</factor>{mn}
    </input>
  </tape>"""
    J = "/fdm/jsbsim/systems/"
    rail = ("<greater-than><property>/fdm/jsbsim/systems/catapult/cradle-pos</property><value>0.5</value></greater-than>")
    items = [
        tape("IAS m/s", -280, -100, 28, 200, "right", "/velocities/airspeed-kt", 0.514444, 20.0, 5, 1, 0.0),
        tape("Altitude MSL m", 245, -100, 35, 200, "left", "/position/altitude-ft", 0.3048, 100.0, 20, 5),
        label("IAS m/s", -300, 110, "IAS %5.1f m/s", "/velocities/airspeed-kt", 0.514444),
        label("IAS kt", -300, 96, "IAS %5.0f kt", "/velocities/airspeed-kt"),
        label("GS m/s", -300, -118, "GS  %5.1f m/s", "/velocities/groundspeed-kt", 0.514444),
        label("AoA", -300, -132, "AoA %5.1f deg", "/fdm/jsbsim/aero/alpha-deg"),
        label("MSL m", 230, 110, "MSL %6.0f m", "/position/altitude-ft", 0.3048),
        label("AGL m", 230, 96, "AGL %6.1f m", "/position/altitude-agl-ft", 0.3048),
        label("VS m/s", 230, -118, "VS %+5.1f m/s", "/velocities/vertical-speed-fps", 0.3048),
        label("HDG", -30, 160, "HDG %03.0f", "/orientation/heading-deg", None, 60, "center"),
        label("Throttle", -300, -160, "THR  %3.0f %%", "/controls/engines/engine[0]/throttle", 100),
        label("Battery SoC", -300, -174, "BATT %5.1f %%", J + "electrical/soc-pct"),
        label("Pack V", -300, -188, "PACK %5.1f V", J + "electrical/pack-volts"),
        label("Battery W", -300, -202, "PWR  %5.0f W", J + "electrical/battery-power-W"),
        label("Motor rpm", 200, -160, "RPM %5.0f", "/engines/engine[0]/rpm"),
        label("Flaps", 200, -174, "FLAP %3.0f deg", "/fdm/jsbsim/fcs/flap-pos-deg"),
        label("Rail", -80, 60, "ON RAIL - SHIFT+L TO LAUNCH", None, None, 160, "center", rail),
    ]
    return f"""<?xml version="1.0"?>
<!-- TacticalTwinBoom UAV HUD (FlightGear new-style HUD). AUTO-GENERATED by sim/build_flightgear.py -->
<PropertyList>
  <name>TacticalTwinBoom UAV HUD</name>

  <ladder>
    <name>Pitch Ladder</name>
    <type>pitch</type>
    <x>-60</x> <y>-90</y> <width>120</width> <height>180</height>
    <roll-input> <property>/orientation/roll-deg</property> </roll-input>
    <pitch-input> <property>/orientation/pitch-deg</property> </pitch-input>
    <compression-factor>11.0</compression-factor>
    <display-span>45.0</display-span>
    <divisions>10.0</divisions>
    <screen-hole>50</screen-hole>
    <lbl-pos>0</lbl-pos>
    <glide-slope>0.0</glide-slope>
    <enable-fuselage-ref-line>false</enable-fuselage-ref-line>
    <enable-target-spot>true</enable-target-spot>
    <enable-velocity-vector>false</enable-velocity-vector>
    <enable-drift-marker>false</enable-drift-marker>
    <enable-alpha-bracket>false</enable-alpha-bracket>
    <enable-energy-marker>false</enable-energy-marker>
    <enable-climb-dive-marker>false</enable-climb-dive-marker>
    <enable-glide-slope-marker>false</enable-glide-slope-marker>
    <enable-energy-worm>false</enable-energy-worm>
    <enable-waypoint-marker>false</enable-waypoint-marker>
    <enable-zenith>true</enable-zenith>
    <enable-nadir>true</enable-nadir>
    <enable-hat>false</enable-hat>
  </ladder>

  <turn-bank-indicator>
    <name>Turn Bank Indicator</name>
    <x>-30</x> <y>-195</y> <width>60</width> <height>10</height>
    <bank-input> <property>/orientation/roll-deg</property> </bank-input>
    <sideslip-input> <property>/orientation/side-slip-deg</property> </sideslip-input>
    <gap-width>5</gap-width>
    <bank-scale>false</bank-scale>
    <bank-scale-radius>250</bank-scale-radius>
  </turn-bank-indicator>

  <tape>
    <name>Heading</name>
    <x>-100</x> <y>190</y> <width>200</width> <height>28</height>
    <input> <property>/orientation/heading-deg</property> </input>
    <display-span>25.0</display-span>
    <modulo>360</modulo>
    <option>top</option>
    <major-divisions>5</major-divisions>
    <minor-divisions>1</minor-divisions>
    <tick-bottom>false</tick-bottom> <tick-top>false</tick-top> <tick-right>true</tick-right> <tick-left>true</tick-left>
    <cap-bottom>true</cap-bottom> <cap-top>false</cap-top> <cap-right>false</cap-right> <cap-left>false</cap-left>
    <marker-offset>0.0</marker-offset>
    <enable-pointer>true</enable-pointer>
    <pointer-type>fixed</pointer-type>
    <tick-type>line</tick-type>
    <tick-length>variable</tick-length>
  </tape>

{chr(10).join(items)}
</PropertyList>
"""


# =============================================================================================== main
def main():
    D = load_data()
    C = control_estimates(D)
    for sub in ("Models", "Engines", "Huds", "Nasal"):
        (AC_DIR / sub).mkdir(parents=True, exist_ok=True)
    (AC_DIR / f"{NAME}.xml").write_text(fdm_xml(D, C), encoding="utf-8")
    (AC_DIR / "Engines" / "AT4130_KV450.xml").write_text(engine_xml(), encoding="utf-8")
    (AC_DIR / "Engines" / "prop_18x14_folding.xml").write_text(prop_xml(D), encoding="utf-8")
    parts, hinge = build_visual(D)
    write_ac(parts, AC_DIR / "Models" / "uav_visual.ac")
    (AC_DIR / "Models" / "uav_visual.xml").write_text(model_xml(hinge, D), encoding="utf-8")
    (AC_DIR / f"{NAME}-set.xml").write_text(set_xml(), encoding="utf-8")
    (AC_DIR / "Nasal" / "tacuav.nas").write_text(NASAL, encoding="utf-8")
    (AC_DIR / "Huds" / "uav-hud.xml").write_text(hud_xml(), encoding="utf-8")
    summary = {k: round(float(v), 5) for k, v in C.items() if not isinstance(v, tuple)}
    summary.update({k: round(float(D[k]), 5) for k in ("Clp", "Clr", "Cnp", "Cnr", "CYp", "CYr", "Cmq", "CLq",
                                                       "CYb", "Clb", "Cnb", "Cm_de", "CL_de", "launch_g")})
    (AC_DIR / "derivatives_used.json").write_text(json.dumps(summary, indent=2))
    print("parts:", {k: len(v) for k, v in parts.items()})
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
