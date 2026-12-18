# 01 · Twin-Boom Pusher ISR UAV: Coupled Design & Optimization Pipeline

An end-to-end conceptual design pipeline for a 15 kg electric surveillance and mapping drone. Starting from a requirements file, it builds a parametric OpenVSP model, analyzes it with VSPAERO, sizes the battery, propeller and spar, and optimizes the design until it passes all eight acceptance gates. It then exports CAD and a flyable FlightGear model.

<p align="center">
  <img src="outputs/three_view_drawing.png" width="700" alt="General arrangement (3-view) of the converged design">
</p>

## Result

| | |
|---|---|
| Span / wing area / aspect ratio | 2.80 m / 1.28 m² / 6.1 |
| Max take-off mass | 15.06 kg (2.20 kg EO/IR + Jetson payload) |
| Cruise | 22 m/s at 3,000 m, L/D = 14.0, 411 W |
| Battery | 6S20P Samsung 50S, 2,160 Wh |
| Mission endurance | 189.9 min with 44.8 % charge left at landing (268 min to the 20 % reserve) |
| Static margin | 12.0 % MAC |
| Spar margin of safety | +1.17 at the root at 5.7 g ultimate |

**All 8 acceptance gates pass:** cruise trim, stall speed, longitudinal stability, lateral-directional stability, climb rate, endurance, structural margin and propeller clearance. Details are in [`ENGINEERING_DOSSIER.md`](ENGINEERING_DOSSIER.md).

| Aerodynamic polars | V-n diagram |
|---|---|
| ![polars](outputs/aero_polars.png) | ![vn](outputs/vn_diagram.png) |
| **Spanwise loading** | **Spar loads** |
| ![span](outputs/spanwise_loading.png) | ![spar](outputs/spar_loads.png) |
| **Mission profile** | **FlightGear FDM check** |
| ![mission](outputs/mission_profile.png) | ![fdm](sim/verify_fdm.png) |

## How the pipeline is built

| Module | Discipline |
|---|---|
| `src/vsp_builder.py` | Parametric OpenVSP geometry (wing, pod, twin booms, inverted-U tail) |
| `src/aero_vspaero.py` | Wetted-area CD0 build-up, VSPAERO runs and parsing, stall analysis |
| `src/weights_balance.py` | Mass ledger, inertia, battery series/parallel layout, CG solver |
| `src/propulsion_mission.py` | Blade-element propeller model, motor/ESC/battery, time-stepped mission simulation |
| `src/structures_vn.py` | V-n envelope, spanwise loads, carbon spar sizing |
| `src/cad_internals.py` | Outer-surface STEP/STL export, ribs and bulkheads (cadquery) |
| `src/optimize.py` | Variable-fidelity outer loop: VSPAERO-calibrated SLSQP |
| `src/report.py` | Gate checks, plots and the engineering dossier |
| `sim/build_flightgear.py`, `sim/verify_fdm.py` | Generates a JSBSim/FlightGear model and checks its trim against the pipeline |

Inputs live in `config/`. `mission_specs.yaml` holds the hard requirements, and `components.yaml` holds the component catalogue. Airfoil coordinates come from the UIUC Airfoil Coordinates Database (`data/`).

## Running it

Needs OpenVSP 3.56 with its Python API and VSPAERO, in a conda environment. Set the paths in `config/system_paths.yaml`.

```
pip install -r requirements.txt
set PYTHONUTF8=1
python run_pipeline.py            # optimize + generate all outputs (~1 h, VSPAERO-bound)
python run_pipeline.py optimize   # coupled optimization only
python run_pipeline.py outputs    # model, CAD, plots and dossier from saved results
```

The saved optimization results (`outputs/_results.pkl`) aren't in the repo. Run `optimize` once to regenerate them. To fly the aircraft in FlightGear, see [`flightgear/HOW_TO_FLY_WINDOWS.md`](flightgear/HOW_TO_FLY_WINDOWS.md).

## How I worked

I wanted to understand how a full conceptual-design and optimization workflow for an aircraft fits together, so I built one end to end. I wrote the mission requirements and design brief ([`docs/PROMPT.md`](docs/PROMPT.md)), set up the OpenVSP/VSPAERO toolchain in a conda environment, and used **Claude Code** to write the Python modules. I ran the pipeline and checked the converged design against the eight acceptance gates. The project taught me how geometry, aerodynamics, weights, propulsion, mission and structures feed each other inside an optimization loop.

*[add: which module you have studied in depth or rewritten by hand, e.g. "I re-derived the V-n and spar-sizing calculations and reproduced the results."]*
