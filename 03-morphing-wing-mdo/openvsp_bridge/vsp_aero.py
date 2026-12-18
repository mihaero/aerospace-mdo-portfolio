
import openvsp as vsp


class VSPAeroRunner:
    def __init__(self, geom_id: str):
        self.geom_id = geom_id
        self.analysis_name = "VSPAEROSweep"
        self.results_id = None

    
    def setup_analysis(self, alpha: float = 5.0, mach: float = 0.1, reynolds: float = 1e6):
        # Step 1: Generate the aerodynamic geometry file.
        geometry_analysis = "VSPAEROComputeGeometry"
        vsp.SetAnalysisInputDefaults(geometry_analysis)

        print("Generating VSPAERO geometry...")
        geometry_results = vsp.ExecAnalysis(geometry_analysis)

        if not geometry_results:
            raise RuntimeError("VSPAERO geometry generation failed.")

        print("VSPAERO geometry generated successfully.")

        # Step 2: Configure the aerodynamic sweep.
        analysis_name = "VSPAEROSweep"
        vsp.SetAnalysisInputDefaults(analysis_name)

        vsp.SetDoubleAnalysisInput(
            analysis_name, "AlphaStart", [0.0]
        )
        vsp.SetIntAnalysisInput(analysis_name, "AlphaEnd", [12])
        vsp.SetIntAnalysisInput(analysis_name, "AlphaNpts", [13])
        vsp.SetDoubleAnalysisInput(
            analysis_name, "MachStart", [float(mach)]
        )
        vsp.SetIntAnalysisInput(
            analysis_name, "MachNpts", [1]
        )
        vsp.SetDoubleAnalysisInput(analysis_name, "Sref", [900000.0])
        vsp.SetDoubleAnalysisInput(analysis_name, "bref", [4000.0])
        vsp.SetDoubleAnalysisInput(analysis_name, "cref", [233.333333])
        vsp.Update()

        print(f"VSPAERO configured: Alpha = {alpha} deg, Mach = {mach}")
        vsp.PrintAnalysisInputs(analysis_name)

        return analysis_name


    def run_analysis(self, analysis_name: str):
        """
        Execute VSPAERO and return its result ID.
        """

        print("\nRunning VSPAERO solver...")

        if analysis_name not in list(vsp.ListAnalysis()):
            raise RuntimeError(
                f"Invalid analysis name: {analysis_name}"
            )

        results_id = vsp.ExecAnalysis(analysis_name)

        if not results_id:
            raise RuntimeError(
                "VSPAERO execution returned an empty result ID."
            )

        self.results_id = results_id

        print(
            f"VSPAERO execution returned: {results_id}"
        )

        # Display the returned result information.
        vsp.PrintResults(results_id)

        return results_id

    def extract_forces(self, results_id: str):
        """
        Extract total lift and drag coefficients
        from VSPAERO history results.
        """

        # VSPAERO stores aerodynamic history separately.
        history_id = vsp.FindLatestResultsID(
            "VSPAERO_History"
        )

        if not history_id:
            raise RuntimeError(
                "VSPAERO_History results were not found. "
                "Check the solver output."
            )

        available_data = list(
            vsp.GetAllDataNames(history_id)
        )

        print("\nAvailable aerodynamic result fields:")
        print(available_data)

        if "CLtot" not in available_data:
            raise RuntimeError(
                "CLtot was not found in VSPAERO_History."
            )

        if "CDtot" not in available_data:
            raise RuntimeError(
                "CDtot was not found in VSPAERO_History."
            )

        cl_values = list(
            vsp.GetDoubleResults(history_id, "CLtot")
        )

        cd_values = list(
            vsp.GetDoubleResults(history_id, "CDtot")
        )

        if not cl_values or not cd_values:
            raise RuntimeError(
                "VSPAERO returned empty aerodynamic results."
            )

        # Use the final available wake-iteration values.
        cl = float(cl_values[-1])
        cd = float(cd_values[-1])

        print("\nAerodynamic Results")
        print(f"CL = {cl:.6f}")
        print(f"CD = {cd:.6f}")

        return cl, cd


if __name__ == "__main__":

    print("VSPAERO runner module loaded successfully.")
