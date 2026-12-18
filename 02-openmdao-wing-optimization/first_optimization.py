
import openmdao.api as om

# 1. Create the optimization problem
prob = om.Problem()

# 2. Define the design variable
prob.model.add_subsystem(
    "objective",
    om.ExecComp("f = (x - 3)**2 + 2")
)

# 3. Tell OpenMDAO what can change
prob.model.add_design_var("objective.x", lower=-10, upper=10)

# 4. Define what we want to minimize
prob.model.add_objective("objective.f")

# 5. Select the optimizer
prob.driver = om.ScipyOptimizeDriver(optimizer="SLSQP")

# 6. Set up the model
prob.setup()

# 7. Give the optimizer an initial guess
prob.set_val("objective.x", 0.0)

# 8. Run the optimization
prob.run_driver()

# 9. Display the answer
print("\nOptimization Results")
print("--------------------")
print("Optimal x:", prob.get_val("objective.x"))
print("Minimum f:", prob.get_val("objective.f"))
