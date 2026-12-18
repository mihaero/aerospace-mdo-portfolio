# 03 · Morphing-Wing UAV MDO *(work in progress)*

The start of a framework for studying a **morphing UAV wing**: a wing whose shape adapts to each flight condition instead of being fixed for one design point.

## What exists so far
- `geometry/airfoil.py`: airfoil coordinate generation and handling
- `openvsp_bridge/vsp_builder.py`: builds the wing in OpenVSP from Python (`VSPMorphingWingBuilder`)
- `openvsp_bridge/vsp_aero.py`: runs VSPAERO and reads the results (`VSPAeroRunner`)
- `run_pipeline.py`: generates a baseline NACA 0012 wing, builds it and runs an angle-of-attack sweep
- `uav_morphing_wing.*`: the OpenVSP model and VSPAERO outputs from the baseline sweep (`.polar` holds the lift and drag polars, `.history` the solver convergence)

## Next steps
1. Parametrize the morphing degrees of freedom (e.g. camber or twist) as design variables.
2. Wrap the VSPAERO analysis in an OpenMDAO component.
3. Optimize the shape separately for each flight condition and compare against the best single fixed wing.

## Running it
Needs OpenVSP 3.56 with its Python API and VSPAERO. Set `OPENVSP_ROOT` at the top of `run_pipeline.py`.
```
python run_pipeline.py
```

## How I worked

I set out to study whether a morphing wing could improve UAV performance across flight conditions. I structured the project as reusable modules (geometry, an OpenVSP builder, a VSPAERO runner) with AI help on the code, and ran baseline VSPAERO sweeps on a NACA 0012 wing. The next step is to connect it to an optimizer.

*[add: the specific research question you want to answer]*
