# 06 · Hydraulic Service Jack (20.5 kN, 100–480 mm): Machine Design + CAD Automation

Machine Design Project II at AAiT: the full design of a hydraulic floor jack, plus Python scripts that turn the design into SolidWorks models and engineering drawings automatically.

<p align="center">
  <img src="drawings_final/JACK-00_assembly.png" width="760" alt="General assembly drawing of the hydraulic service jack">
</p>

## The design
- **Capacity:** 20.5 kN (about 2,090 kg), lifting from 100 mm to 480 mm (380 mm of lift).
- **Working principle:** a hand pump delivers oil to a horizontal ram. The ram turns the bell crank of the lift arm, and a parallelogram linkage keeps the saddle level throughout the lift.
- **Linkage:** lift-arm swing of 24° below to 65° above horizontal, giving a 289.4 mm lift arm and a 129.9 mm bell crank.
- **Loads:** the ram force, computed over the whole lift, peaks at the lowest position at 47.7 kN (57.3 kN with a 1.2 service factor).
- **Hydraulics:** 20 mm pump bore and 63 mm ram bore give a working pressure of 18.4 MPa. An overload valve set at 23 MPa caps the load at 1.5× rated capacity.
- **Operation:** with a 1,250 mm handle, the operator needs about 152 N per stroke and about 39 strokes reach full height.
- **Components:** pins designed as ISO 2341 clevis pins and checked for shear, bending and crushing. Cylinders treated as thick-walled. Every component has a factor of safety above 1.5.

Full report: [`reports/Hydraulic_Service_Jack_with_Abstract.pdf`](reports/Hydraulic_Service_Jack_with_Abstract.pdf). Concept notes and the progress report are in `reports/`.

## Folder guide

| Folder | Contents |
|---|---|
| `reports/` | Final report (and two earlier versions), concept notes, progress report |
| `code_sizing_optimization/` | SciPy notebook exploring the sizing constraints |
| `code_solidworks_automation/` | `jack_solidworks3.py` drives the SolidWorks API (pywin32) to build **26 parts, lowest- and highest-position assemblies and an A1 drawing with BOM**. Output is in `latest_run_20261125_1731/`; earlier runs are in `archive_earlier_runs/`. |
| `code_drawing_generation/` | `jack_drawings_opus.py` generates the 2D part and assembly drawings as DXF (ezdxf) |
| `drawings_final/` | Final DXF/PDF/PNG drawings: general assembly, section A-A, lift arm, parallel link, frame plate, pins |
| `drawings_iterations/` | Earlier drawing iterations |

## How I worked

This was a two-person team project. *[add: your share of the design work]*. I did the design calculations and wrote the report. To explore the sizing constraints I used SciPy. Because I wanted to learn how engineers automate CAD, I used AI (**Claude Opus** for the drawing generator; *[confirm: tool used for the SolidWorks scripts]*) to write Python scripts that turn the report's dimensions into SolidWorks parts, assemblies and drawings, and into DXF part drawings. I went through several iterations, checking the generated parts and drawings against my design.
