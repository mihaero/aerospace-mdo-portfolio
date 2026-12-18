# Design Brief — Twin-Boom Pusher Tactical ISR & Mapping UAV (full prompt)

Role: Principal Aircraft Conceptual Design Engineer, Computational Aerodynamicist, and Structural Analyst.
Build a complete, deterministic, physics-validated, manufacturing-ready UAV design and optimization pipeline
using the `openvsp` Conda environment and `vspaero`.

## 0. Environment & tooling verification
1. Confirm active `openvsp` Conda environment.
2. Verify `import openvsp as vsp`; locate `vspaero`; store path in `config/system_paths.yaml`.
3. Check/install numpy, scipy, matplotlib, pyyaml, trimesh, cadquery without altering the openvsp install.

## 1. Hard mission & environmental requirements (`config/mission_specs.yaml`)
- Launch elevation 2,400 m MSL (rho = 0.966 kg/m^3, T = 272.6 K, mu = 1.71e-5 Pa·s); ceiling 4,000 m (rho = 0.819).
- Validate at 2,400 m (climb/stall) and 3,000 m (cruise).
- Payload 2.20 kg (1.60 kg EO/IR gimbal in nose + 0.60 kg Jetson Orin NX + LiDAR), 45 W continuous.
- V_cruise 22.0 m/s TAS @ 3,000 m; V_dash 32.0 m/s; V_stall <= 13.0 m/s @ 2,400 m (CLmax clean <= 1.45, flapped <= 1.85).
- Endurance 180 min: climb 2,400 -> 3,000 m at >= 3.5 m/s; 165 min cruise at 22 m/s vs 8 m/s headwind;
  15 min loiter at 0.76·V_bg; 20 % usable battery reserve (never below 3.0 V/cell).
- Span <= 2.80 m in 3 sections (1.00 m center + 2 x 0.90 m outer).
- High-wing twin-boom pusher, inverted-V or H-tail.
- Pneumatic catapult (4 g) launch; Kevlar/carbon skid belly landing (6 g).

## 2. Subsystem specifications
A. `src/vsp_builder.py` — OpenVSP geometry -> `outputs/uav_master.vsp3`. S1223 / E423 / FX 63-137 airfoil;
   stations y = 0, 0.50, 1.40 m; outer taper 0.55–0.65, rectangular center; -2.5° washout on outer panels;
   +2.5° outer dihedral; flaps 0.15b–0.45b, ailerons 0.50b–0.92b (25 % chord). 10-XSec fuselage pod
   (gimbal dome, >= 180 x 160 mm bay, wing saddle, motor bulkhead). Booms at y = ±0.50 m; tail sized by
   V_H ∈ [0.50, 0.65], V_V ∈ [0.035, 0.050], elevator + rudder. Pusher prop disk with >= 35 mm tip clearance.
B. `src/aero_vspaero.py` — CompGeom wetted areas; component build-up CD0 (Cf, FF, Q = 1.05/1.08/1.15, +10 %
   excrescence); VSPAERO VLM alpha sweep -4..14° step 2, beta sweep -6/0/+6 at alpha_cruise, -stab derivatives
   (Cmα, Cnβ, Clβ, Cmq, Cnr, Clp); parse .polar/.lod/.stab; verify c_l(y) root-first stall.
C. `src/weights_balance.py` + `config/mass_ledger.yaml` — component mass/CG/inertia table; 21700 Li-Ion pack
   (NsMp, 260 Wh/kg pack); automated CG solver locking SM = 12.0 ± 1.0 % MAC for full and min-weight configs.
D. `src/propulsion_mission.py` — motor KV/Rm, ESC 0.95, BEMT prop η corrected for density & J; 10-s time-step
   mission: rail launch 0 -> 18 m/s in 3.5 m, climb, 165-min headwind cruise, 15-min loiter, 45 W payload;
   SoC at landing >= 20 %.
E. `src/structures_vn.py` — V-n maneuver + gust envelope (n = +3.8/-1.5, ×1.5 ultimate -> +5.7 g, 15 m/s gust);
   VSPAERO spanwise lift at 5.7 g -> V(y), M(y); T700 CF tube spar (1200 MPa × 0.65 = 780 MPa allowable),
   MoS >= +0.25 at root and y = 0.50 m joiner.
F. `src/cad_internals.py` — `outputs/uav_oml.step`, `outputs/uav_oml.stl`; cadquery ribs at 150 mm spacing
   with spar cutouts + lightening holes, fuselage bulkheads with battery tray/payload hardpoints ->
   `outputs/internal_structure.step`.

## 3. Hard pass/fail acceptance gates (scipy.optimize over S, AR, x_wing, battery Wh; maximize endurance)
1. Cruise trim: alpha_cruise ∈ [1.5°, 4.0°], |δe| <= 8.0°.
2. Stall: V_stall <= 13.0 m/s at 2,400 m.
3. Longitudinal: SM ∈ [11 %, 13 %] MAC, Cmα < -0.5 /rad.
4. Lateral/directional: Cnβ > +0.06 /rad, Clβ < -0.05 /rad.
5. Climb: ROC >= 3.5 m/s at 2,400 m MSL.
6. Endurance: total mission >= 180 min vs 8 m/s headwind with >= 20 % battery remaining.
7. Structure: carbon main spar MoS >= +0.25 at +5.7 g ultimate.
8. Propeller clearance: >= 35 mm radial clearance between pusher prop tips and tail booms.

## 4. Required output artifacts in `outputs/`
1. `uav_master.vsp3`
2. `uav_oml.step`, `uav_oml.stl`, `internal_structure.step`
3. 300-dpi PNGs: `aero_polars.png` (CL–α, CD–CL, L/D–α, Cm–α), `spanwise_loading.png` (c_l(y) & lift vs
   elliptical, root-first stall), `vn_diagram.png`, `spar_loads.png` (V, M, MoS along half-span),
   `mission_profile.png` (altitude, airspeed, power, SoC over 180 min), `three_view_drawing.png`
   (dimensions, MAC, NP, CG).
4. `ENGINEERING_DOSSIER.md`: executive summary, gate scorecard, stability-derivative table, weight & CG
   ledger, battery build (NsMp), motor/prop operating points, spar dimensions.

## Execution order
1. Inspect env, test openvsp + vspaero. 2. Create config/, src/, outputs/. 3. Build & unit-test each module
(vsp_builder -> aero_vspaero -> weights_balance -> propulsion_mission -> structures_vn -> cad_internals).
4. Run coupled optimization until all 8 gates pass. 5. Generate plots, CAD, dossier.
