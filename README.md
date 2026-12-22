# Miheret Zelalem: Aerospace Design & MDO Portfolio

**4th-Year Mechanical Engineering Student (Expected Graduation: 2028)**<br>
College of Technology and Built Environment (CTBE), Addis Ababa University

I work on **multidisciplinary design optimization (MDO) of aircraft**: putting aerodynamics, structures, weights and propulsion in one model and letting an optimizer find the best design. The same way of thinking applies outside aircraft too, so I am also interested in coupled multiphysics modeling, numerical optimization, and thermal-fluid and mechanical systems. This repository has the projects I built while learning that workflow in Python, together with my machine design and CAD work.

**Research Interests:** Coupled Multiphysics Simulation • Multidisciplinary Design Optimization (MDO) • Aerodynamics & Thermal-Fluid Systems • CAD/CAE Automation

<p align="center">
  <img src="01-uav-design-pipeline/outputs/three_view_drawing.png" width="720" alt="General arrangement of the twin-boom pusher UAV produced by the design pipeline">
  <br><em>Project 01: general arrangement of the 15 kg twin-boom UAV, drawn by the design pipeline</em>
</p>

## How I work

I came into computational engineering self-taught, so I try to start from the physics. What are the requirements? Which equations govern the problem, and what limits does the design have to respect? The model comes after that.

To learn how MDO really works, I wrote my OpenMDAO models by hand, including the analytic derivatives of each discipline, and checked those derivatives against finite differences. On bigger projects like the UAV pipeline, I write the requirements and the design brief, run the analysis, and check the result against fixed limits on trim, stall, stability, climb, endurance and structural margin. I use AI coding assistants for implementation on those projects, and each project README says which parts were AI-assisted.

## Projects

### Aerospace design and optimization

| # | Project | What it shows | Tools |
|---|---|---|---|
| 01 | [**UAV design pipeline**](01-uav-design-pipeline/) | A coupled aerodynamics, weights, propulsion and structures optimization loop for a 15 kg ISR drone. All 8 design gates pass. | Python, OpenVSP, VSPAERO, SciPy, FlightGear |
| 02 | [**OpenMDAO wing optimization**](02-openmdao-wing-optimization/) | Hand-written OpenMDAO models, from a one-variable problem up to a wing with geometry, aerodynamics and structure components and analytic derivatives | Python, OpenMDAO |
| 03 | [**Morphing-wing MDO**](03-morphing-wing-mdo/) | Work in progress: a modular OpenVSP/VSPAERO framework for a morphing UAV wing | Python, OpenVSP, VSPAERO |
| 04 | [**KESTREL-A1 agile UAV**](04-kestrel-agile-uav/) | Conceptual design that starts from the requirements, with a reason given for each configuration choice | Python, OpenVSP |
| 05 | [**X-01 supersonic concept**](05-x01-supersonic-concept-nx/) | Conceptual sizing and three CAD iterations of a Mach 1.5 experimental aircraft | Siemens NX, Python |

### Mechanical design and mechanisms

| # | Project | What it shows | Tools |
|---|---|---|---|
| 06 | [**Hydraulic service jack**](06-hydraulic-service-jack/) | Full machine design (20.5 kN, 100 to 480 mm lift) with SolidWorks models and drawings generated from Python. Two-person team project. | Python, SciPy, SolidWorks API, ezdxf |
| 07 | [**Whitworth quick-return mechanism**](07-whitworth-quick-return/) | Kinematic model and interactive Python simulator. Three-person team project. | Python, NumPy, Matplotlib |
| 08 | [**Ansys shaft analysis**](08-ansys-shaft-analysis/) | Static stress analysis of a stepped shaft. Bearing reactions and smooth-section stresses match beam theory. | Ansys Mechanical, Python |

<p align="center">
  <img src="06-hydraulic-service-jack/drawings_final/JACK-00_assembly.png" width="720" alt="General assembly drawing of the hydraulic service jack, with side view, plan view and parts list">
  <br><em>Project 06: general assembly drawing of the hydraulic jack, generated from Python as DXF</em>
</p>

### Other work

[`other-work/`](other-work/) has mechatronics projects (classroom ventilation control, IMU gait recognition), SolidWorks and AutoCAD models, a shaft critical-speed lab, math notebooks and a technical writing paper.

## Skills

- **Design and analysis:** conceptual aircraft sizing, drag build-up, stability margins, V-n diagrams, spar sizing, machine element design (pins, cylinders, linkages)
- **Optimization:** OpenMDAO, SciPy (SLSQP), variable-fidelity loops
- **Simulation:** OpenVSP / VSPAERO, Ansys Mechanical, FlightGear (JSBSim)
- **CAD:** Siemens NX, SolidWorks (including API automation), AutoCAD
- **Programming:** Python (NumPy, SciPy, Matplotlib, OpenMDAO)

## Contact

Miheret Zelalem: [miheretzelalem2024@gmail.com](mailto:miheretzelalem2024@gmail.com)
