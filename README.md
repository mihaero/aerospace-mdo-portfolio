# Miheret Zelalem: Aerospace Design & MDO Portfolio

Mechanical Engineering student at the **Addis Ababa Institute of Technology (AAiT)**, Addis Ababa University. *[add: year of study, expected graduation]*

I'm interested in **multidisciplinary design optimization (MDO) of aircraft**: coupling aerodynamics, structures, weights and propulsion in one model and letting an optimizer find the best design. This repository collects the projects I've built while teaching myself that workflow in Python, plus my mechanical design and CAD work.

<p align="center">
  <img src="01-uav-design-pipeline/outputs/three_view_drawing.png" width="720" alt="General arrangement of the twin-boom pusher UAV produced by the design pipeline">
</p>

## How I work

I came into aerospace design and engineering programming with no background. I deliberately handed most of the coding to AI tools (Claude Code, Claude, ChatGPT, Codex) so I could focus on understanding how real engineering systems and workflows fit together: requirements, modeling, analysis, optimization and verification. My own work is defining the problems, setting up the tools, running and checking the results, and learning the methods behind them. Every project below says which parts were AI-assisted and which I wrote by hand.

## Projects

### Aerospace design and optimization

| # | Project | What it shows | Tools |
|---|---|---|---|
| 01 | [**UAV design pipeline**](01-uav-design-pipeline/) | A coupled aero/weights/propulsion/structures design and optimization loop for a 15 kg ISR drone. All 8 design gates pass. | Python, OpenVSP, VSPAERO, SciPy, FlightGear |
| 02 | [**OpenMDAO wing optimization**](02-openmdao-wing-optimization/) | Hand-written OpenMDAO models, from a 1-variable problem to a geometry + aero + structure wing with analytic derivatives | Python, OpenMDAO |
| 03 | [**Morphing-wing MDO**](03-morphing-wing-mdo/) | Work in progress: modular OpenVSP/VSPAERO framework for a morphing UAV wing | Python, OpenVSP, VSPAERO |
| 04 | [**KESTREL-A1 agile UAV**](04-kestrel-agile-uav/) | Requirements-driven conceptual design where every configuration choice is justified | Python, OpenVSP |
| 06 | [**X-01 supersonic concept**](06-x01-supersonic-concept-nx/) | Conceptual sizing and three CAD iterations of a Mach 1.5 experimental aircraft | Siemens NX, Python |

### Mechanical design and mechanisms

| # | Project | What it shows | Tools |
|---|---|---|---|
| 05 | [**Hydraulic service jack**](05-hydraulic-service-jack/) | Full machine design (20.5 kN, 100–480 mm lift) plus Python-generated SolidWorks models and drawings | Python, SciPy, SolidWorks API, ezdxf |
| 07 | [**Whitworth quick-return mechanism**](07-whitworth-quick-return/) | Kinematic model and interactive Python simulator | Python, NumPy, Matplotlib |

### Other work
[`other-work/`](other-work/) holds mechatronics (classroom ventilation control, IMU gait recognition), SolidWorks and AutoCAD models, a shaft critical-speed lab, math notebooks and a technical writing paper.

## Skills at a glance
- **Design and analysis:** conceptual aircraft sizing, drag build-up, stability margins, V-n diagrams, spar sizing, machine element design (pins, cylinders, linkages)
- **Optimization:** OpenMDAO, SciPy (SLSQP), variable-fidelity loops
- **Simulation:** OpenVSP / VSPAERO, FlightGear (JSBSim FDM)
- **CAD:** Siemens NX, SolidWorks (including API automation), AutoCAD
- **Programming:** Python (NumPy, SciPy, Matplotlib, OpenMDAO)

## Contact
*[add: email / LinkedIn]*
