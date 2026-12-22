# 08 · Stepped Shaft: Static Structural Analysis in Ansys

A static finite element analysis of a 390 mm stepped steel shaft that carries a gear between two bearings and a coupling on the overhanging end. I built and solved the model in **Ansys Mechanical 2025 R2 (Student)**. The results were then checked against beam theory.

<p align="center">
  <img src="von_mises_ansys.png" width="820" alt="Von Mises stress on the shaft in Ansys, with a maximum of 73.8 MPa at the coupling-side fillet">
  <br><em>Von Mises stress in Ansys. The deformation is exaggerated.</em>
</p>

## The model

| Item | Value |
|---|---|
| Geometry | 390 mm long, diameters 40, 45, 55, 45, 40 and 35 mm, fillets at the steps, two keyways |
| Material | AISI 1040 steel, linear elastic, E = 200 GPa, ν = 0.29 |
| Mesh | 47,813 ten-node tetrahedra (SOLID187), 73,858 nodes, finest at the coupling-side fillet |
| Bearing A (x = 15 mm) | Held in x, y and z, free to tilt |
| Bearing B (x = 315 mm) | Held in y and z, free to tilt and to slide along the shaft |
| Gear load (x = 135 mm) | 2984 N tangential and 1086 N radial, applied 80 mm from the shaft axis, so it also gives 238.7 N·m of torque |
| Coupling (x = 360 mm) | Rotation about the shaft axis held, so it takes the torque |

Both bearings are free to tilt, so the shaft is simply supported. Fixing the whole bearing seat would stop the tilt and make the shaft act more like a clamped beam.

<p align="center">
  <img src="mesh.png" width="640" alt="Finite element mesh of the stepped shaft, finest at the coupling-side fillet">
</p>

## Check against beam theory

| Quantity | Beam theory | Ansys |
|---|---|---|
| Bearing A reaction, tangential / radial | 1790.4 N / 651.6 N | 1790.4 N / 651.6 N |
| Bearing B reaction, tangential / radial | 1193.6 N / 434.4 N | 1193.6 N / 434.4 N |
| Torque at the coupling | 238.7 N·m | 238.7 N·m |
| Bending stress, x = 195 to 280 mm | reference | within 0.2 % |
| Average von Mises stress, x = 195 to 280 mm | reference | within 0.2 % |

<p align="center">
  <img src="stress_vs_beam_theory.png" width="820" alt="Von Mises stress along the shaft: Ansys follows beam theory on the smooth sections and rises above it at the fillets and keyways">
</p>

Away from the steps, keyways and loaded areas, Ansys follows beam theory. At the fillets it goes above it, and beam theory alone cannot show that.

**Where is the shaft loaded most?** The bending moment is highest at the gear (228.6 N·m), but the highest stress in this model, **73.8 MPa**, is at the fillet next to the coupling. There is no bending there. The full torque passes through the smallest diameter (35 mm), and the fillet raises the stress to about 1.5 times the nominal 49.1 MPa. Published charts give about 1.4 for this shape.

## Limits

- **One mesh only.** A mesh study is still needed before the peak values can be trusted.
- **Sharp keyway corners.** The model shows 61.5 MPa at the coupling keyway, but the corners have no radius, so this value would keep rising with a finer mesh. The real stress there could be higher than at the fillet.
- **Static load only.** The shaft rotates, so the bending stress reverses every turn and a fatigue check is needed.
- Key contact and press fits are not modeled.

**Next step:** add a root radius to the keyways, run a mesh study, then do the fatigue check.

## Files

| File | What it is |
|---|---|
| [`shaft_ansys_project.zip`](shaft_ansys_project.zip) | Full Workbench project with results. Unzip and open `Shaft.wbpj` in Ansys 2025 R2 or newer. |
| [`nodal_stress.csv`](nodal_stress.csv) | Stresses exported from the solved model |
| [`compare_with_beam_theory.py`](compare_with_beam_theory.py) | Beam theory calculation and the plot above (NumPy, Matplotlib) |

## How I worked

I set up the material, supports, loads and mesh in Ansys and ran the solution myself. The shaft geometry came from my group's STEP file. I used an AI assistant to export the stresses, write the comparison script and draft this page.
