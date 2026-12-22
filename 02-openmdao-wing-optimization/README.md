# 02 · OpenMDAO Wing Optimization

Three OpenMDAO models I wrote by hand to learn how MDO frameworks work. Each step adds one idea.

| Script | Idea | Problem |
|---|---|---|
| [`first_optimization.py`](first_optimization.py) | The basic OpenMDAO pattern: problem, component, design variable, objective, driver | Minimize f(x) = (x − 3)² + 2 with SLSQP |
| [`wing_optimization.py`](wing_optimization.py) | A physical model in a single `ExecComp` with a constraint | Choose span *b* and area *S* to minimize induced drag plus a size penalty, with C_L ≤ 0.8 |
| [`multidiciplinary_wing.py`](multidiciplinary_wing.py) | **Separate disciplines connected together, with analytic partial derivatives** | Geometry → aerodynamics → structure → objective, with C_L ≥ 0.5 and root bending moment ≤ 220 |

## Multidisciplinary wing

Four `ExplicitComponent`s (`WingGeometry`, `WingAerodynamics`, `WingStructure`, `WingObjective`) are connected in one OpenMDAO model. Each component declares its own **analytic partial derivatives**, and I checked them against **finite-difference** derivatives (`check_partials`).

**Result (SLSQP, 8 iterations, exit status SUCCESS):**
- span = 4.46 m, wing area = 2.81 m²
- C_L = 0.509 (limit: at least 0.5) and root bending moment = 195 N·m (limit: at most 220), so neither constraint is active
- objective = 0.0363

OpenMDAO's reports are in `*_out/reports/`. `opt_report.html` summarizes each run, and `n2.html` is the N² diagram of the model's data connections. Download them and open them in a browser; GitHub doesn't render HTML.

## Running it
```
pip install -r requirements.txt
python multidiciplinary_wing.py
```

## How I worked

I wrote these scripts by hand to learn OpenMDAO from the ground up. I started with a single-variable optimization, moved to a wing optimization, and then built a multidisciplinary wing model with separate geometry, aerodynamics and structures components, analytic partial derivatives, and finite-difference checks to verify them. This is where I learned how MDO frameworks pass data and derivatives between disciplines.

**Next step:** repeat this study with **OpenAeroStruct** (coupled VLM aerodynamics and beam structure), built on OpenMDAO.
