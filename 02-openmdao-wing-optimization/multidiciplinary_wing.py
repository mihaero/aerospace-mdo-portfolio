
import openmdao.api as om


class WingGeometry(om.ExplicitComponent):

    def setup(self):
        self.add_input("span", val=4.0, units="m")
        self.add_input("area", val=2.5, units="m**2")
        self.add_output("aspect_ratio", val=6.4)

    def setup_partials(self):
        self.declare_partials(
        of="aspect_ratio",
        wrt=["span", "area"]
        )

        self.set_check_partial_options(
        wrt="*",
        method="cs"
        )

    def compute_partials(self, inputs, partials):
        span = inputs["span"]
        area = inputs["area"]

        partials["aspect_ratio", "span"] = 2.0 * span / area
        partials["aspect_ratio", "area"] = -(span**2) / (area**2)
    
    def compute(self, inputs, outputs):
        span = inputs["span"]
        area = inputs["area"]

        outputs["aspect_ratio"] = span**2 / area


class WingAerodynamics(om.ExplicitComponent):

    def setup(self):
        self.add_input("area", val=2.5, units="m**2")
        self.add_input("aspect_ratio", val=6.4)
        self.add_input("weight", val=350.0, units="N")
        self.add_input("dynamic_pressure", val=245.0, units="Pa")
        self.add_input("oswald_efficiency", val=0.8)

        self.add_output("CL", val=0.5)
        self.add_output("CDi", val=0.02)

    def setup_partials(self):
        self.declare_partials(
        of=["CL", "CDi"],
        wrt="*"
        )

    def compute_partials(self, inputs, partials):
        area = inputs["area"]
        AR = inputs["aspect_ratio"]
        weight = inputs["weight"]
        q = inputs["dynamic_pressure"]
        e = inputs["oswald_efficiency"]

        CL = weight / (q * area)
        CDi = CL**2 / (3.141592653589793 * e * AR)

        # Lift coefficient derivatives
        partials["CL", "area"] = -CL / area
        partials["CL", "aspect_ratio"] = 0.0
        partials["CL", "weight"] = 1.0 / (q * area)
        partials["CL", "dynamic_pressure"] = -CL / q
        partials["CL", "oswald_efficiency"] = 0.0

        # Induced drag derivatives
        partials["CDi", "area"] = -2.0 * CDi / area
        partials["CDi", "aspect_ratio"] = -CDi / AR
        partials["CDi", "weight"] = 2.0 * CDi / weight
        partials["CDi", "dynamic_pressure"] = -2.0 * CDi / q
        partials["CDi", "oswald_efficiency"] = -CDi / e

    def compute(self, inputs, outputs):
        area = inputs["area"]
        AR = inputs["aspect_ratio"]
        weight = inputs["weight"]
        q = inputs["dynamic_pressure"]
        e = inputs["oswald_efficiency"]

        CL = weight / (q * area)
        CDi = CL**2 / (3.141592653589793 * e * AR)

        outputs["CL"] = CL
        outputs["CDi"] = CDi


class WingStructure(om.ExplicitComponent):

    def setup(self):
        self.add_input("span", val=4.0, units="m")
        self.add_input("weight", val=350.0, units="N")

        self.add_output(
            "root_bending_moment",
            val=175.0,
            units="N*m"
        )

    def setup_partials(self):
        self.declare_partials(
        of="root_bending_moment",
        wrt=["span", "weight"]
        )

    def compute_partials(self, inputs, partials):
        span = inputs["span"]
        weight = inputs["weight"]
        partials["root_bending_moment", "span"] = weight / 8.0
        partials["root_bending_moment", "weight"] = span / 8.0

    def compute(self, inputs, outputs):
        span = inputs["span"]
        weight = inputs["weight"]

        outputs["root_bending_moment"] = weight * span / 8.0

class WingObjective(om.ExplicitComponent):

    def setup(self):
        self.add_input("CDi", val=0.02)
        self.add_input("span", val=4.0, units="m")
        self.add_input("area", val=2.5, units="m**2")

        self.add_output("cost", val=0.03)

    def setup_partials(self):
        self.declare_partials(
        of="cost",
        wrt=["CDi", "span", "area"]
    )

    def compute_partials(self, inputs, partials):
        span = inputs["span"]
        area = inputs["area"]
        partials["cost", "CDi"] = 1.0
        partials["cost", "span"] = 0.0014 * span
        partials["cost", "area"] = 0.002 * area

    def compute(self, inputs, outputs):
        CDi = inputs["CDi"]
        span = inputs["span"]
        area = inputs["area"]

        outputs["cost"] = (
            CDi
            + 0.001 * area**2
            + 0.0007 * span**2
        )

prob = om.Problem()

# Geometry subsystem
prob.model.add_subsystem(
    "geometry",
    WingGeometry()
)

# Aerodynamics subsystem
prob.model.add_subsystem(
    "aero",
    WingAerodynamics(),
    promotes_inputs=["weight"]
)

# Structural subsystem
prob.model.add_subsystem(
    "structure",
    WingStructure(),
    promotes_inputs=["weight"]
)

# Objective subsystem
prob.model.add_subsystem(
    "objective",
    WingObjective()
)

# Connect geometry output to aerodynamic input
prob.model.connect(
    "geometry.aspect_ratio",
    "aero.aspect_ratio"
)

# Share wing area between both components
prob.model.connect(
    "geometry.area",
    "aero.area"
)

# Geometry to structure
prob.model.connect(
    "geometry.span",
    "structure.span"
)

# Aircraft weight to structure
prob.model.set_input_defaults(
    "weight",
    val=350.0,
    units="N"
)

# Aerodynamics to objective
prob.model.connect(
    "aero.CDi",
    "objective.CDi"
)

# Geometry to objective
prob.model.connect(
    "geometry.span",
    "objective.span"
)

prob.model.connect(
    "geometry.area",
    "objective.area"
)

# Design variables
prob.model.add_design_var(
    "geometry.span",
    lower=2.0,
    upper=5.0
)

prob.model.add_design_var(
    "geometry.area",
    lower=1.5,
    upper=3.5
)

# Engineering constraints
prob.model.add_constraint(
    "aero.CL",
    lower=0.5
)

prob.model.add_constraint(
    "structure.root_bending_moment",
    upper=220.0
)

# Objective
prob.model.add_objective("objective.cost")

# Optimizer
prob.driver = om.ScipyOptimizeDriver(
    optimizer="SLSQP",
    disp=True
)

prob.setup()

# Check component derivatives
prob.run_model()

print("\nPARTIAL DERIVATIVE CHECK")
print("------------------------")



prob.check_partials(
    method="fd",
    compact_print=True
)

# Initial wing design
prob.set_val("geometry.span", 4.0)
prob.set_val("geometry.area", 2.5)

prob.run_driver()

# Save the optimized baseline
baseline_span = prob.get_val("geometry.span").item()
baseline_cost = prob.get_val("objective.cost").item()

# Perturb span by 0.001 m
new_span = baseline_span + 0.001
prob.set_val("geometry.span", new_span)

# Recalculate the model without running the optimizer
prob.run_model()

new_cost = prob.get_val("objective.cost").item()

# Calculate the actual change
actual_change = new_cost - baseline_cost

# Predict the change using the total derivative
predicted_change = -0.00029441 * 0.001

print("\nSPAN PERTURBATION TEST")
print("---------------------")
print(f"Baseline span: {baseline_span:.6f} m")
print(f"New span: {new_span:.6f} m")
print(f"Baseline cost: {baseline_cost:.8f}")
print(f"New cost: {new_cost:.8f}")
print(f"Actual cost change: {actual_change:.8f}")
print(f"Predicted cost change: {predicted_change:.8f}")

totals = prob.compute_totals(
    of=["objective.cost"],
    wrt=["geometry.span", "geometry.area"]
)

print("\nTOTAL DERIVATIVES")
print("-----------------")
print(totals)
print("\nMULTIDISCIPLINARY WING RESULTS")
print("------------------------------")
print("Aspect ratio:", prob.get_val("geometry.aspect_ratio"))
print("Lift coefficient:", prob.get_val("aero.CL"))
print("Induced drag coefficient:", prob.get_val("aero.CDi"))
print("Root bending moment:", prob.get_val("structure.root_bending_moment"))
print("Optimized cost:", prob.get_val("objective.cost"))
print("Final lift coefficient:", prob.get_val("aero.CL"))
print("Final root bending moment:", prob.get_val("structure.root_bending_moment"))
print("Optimized span:", prob.get_val("geometry.span"))
print("Optimized area:", prob.get_val("geometry.area"))