
import openmdao.api as om

# 1. Create the problem
prob = om.Problem()

# 2. Define the aerodynamic and sizing model
prob.model.add_subsystem(
    "wing",
   
om.ExecComp(
    [
        "AR = b**2 / S",

        "CL = W / (q * S)",

        "CDi = (W / (q * S))**2 / "
        "(3.141592653589793 * oswald_eff * (b**2 / S))",

        "cost = ((W / (q * S))**2 / "
        "(3.141592653589793 * oswald_eff * (b**2 / S))) "
        "+ 0.001*S**2 + 0.0007*b**2"
    ],
    W=350.0,
    q=245.0,
    oswald_eff=0.8
)


)

# 3. Define design variables
prob.model.add_design_var(
    "wing.b", lower=2.0, upper=5.0
)

prob.model.add_design_var(
    "wing.S", lower=1.5, upper=3.5
)

# 4. Define the constraint
prob.model.add_constraint(
    "wing.CL", upper=0.8
)

# 5. Define the objective
prob.model.add_objective("wing.cost")

# 6. Select optimizer
prob.driver = om.ScipyOptimizeDriver(
    optimizer="SLSQP",
    disp=True
)

# 7. Set up the problem
prob.setup()
prob.model.list_inputs()
prob.model.list_outputs()
# 8. Initial design
prob.set_val("wing.b", 3.5)
prob.set_val("wing.S", 2.5)

# 9. Run optimization
prob.run_driver()

# 10. Display results
print("\nOPTIMIZED WING")
print("--------------------------")
print("Span:", prob.get_val("wing.b"))
print("Wing area:", prob.get_val("wing.S"))
print("Aspect ratio:", prob.get_val("wing.AR"))
print("Lift coefficient:", prob.get_val("wing.CL"))
print("Induced drag coefficient:", prob.get_val("wing.CDi"))
print("Design cost:", prob.get_val("wing.cost"))
