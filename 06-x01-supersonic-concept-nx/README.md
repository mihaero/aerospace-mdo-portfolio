# 06 · X-01 "Project Hyperion": Mach 1.5 Experimental Aircraft Concept (Siemens NX)

A self-directed project to learn conceptual aircraft sizing and surface modeling together. The target was a single-seat experimental jet built purely for agility at speeds up to **Mach 1.5**.

<p align="center">
  <img src="Screenshots/Iteration%202/Screenshot%202026-08-24%20005036.png" width="720" alt="NX model, iteration 2: lofted fuselage and swept wings">
</p>

## What's here

| Item | Description |
|---|---|
| [`Documentation/project_hyperion_specification.pdf`](Documentation/project_hyperion_specification.pdf) | Concept specification: mission, requirements and a configuration trade study |
| [`x01_sizing_solver.py`](x01_sizing_solver.py) | First-pass sizing: ISA atmosphere model and root-finding for weight closure (NumPy/SciPy) |
| `Iteration 3.prt` | Latest NX model |
| `Screenshots/Iteration 1`, `Iteration 2` | How the model developed: fuselage built from section curves, airfoil-lofted wings, mirrored features |
| `Airfoil.csv`, `naca004.dat` | Airfoil coordinates used for the wing loft |
| `other_NX_parts/` | Earlier NX practice parts |
| `notes/` | NX build guide, expressions reference and a conceptual design report. **These notes were AI-generated (ChatGPT)** and I used them as learning material. |

## How I worked

To learn conceptual aircraft sizing and CAD together, I took on an ambitious target. I used ChatGPT to explain the theory and produce a sizing solver and build guide. I then modeled the aircraft myself in Siemens NX through three iterations. The project taught me the basic sizing logic (weight, thrust, drag, fuel) and parametric surface modeling in NX.

See also my weekly NX aerospace CAD exercises: [CAD---Projects---Aero-Siemens-NX-](https://github.com/mihaero/CAD---Projects---Aero-Siemens-NX-) *(private until you publish it)*.
