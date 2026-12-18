import os
import sys
import numpy as np

# Ensure OpenVSP DLL and python paths are configured
OPENVSP_ROOT = r"C:\OpenVSP\OpenVSP-3.56.0-win64"
if hasattr(os, 'add_dll_directory'):
    os.add_dll_directory(OPENVSP_ROOT)

# Import your modules (adjust paths if stored inside openvsp_bridge package)
from openvsp_bridge.vsp_builder import VSPMorphingWingBuilder
from openvsp_bridge.vsp_aero import VSPAeroRunner

def main():
    print("=== Starting Morphing UAV MDO Pipeline ===")
    
    # 1. Generate baseline NACA 0012 coordinates for testing
    theta = np.linspace(0, 2 * np.pi, 100)
    x_naca = 0.5 * (1.0 + np.cos(theta))
    y_naca = 0.6 * (0.2969 * np.sqrt(x_naca) - 0.1260 * x_naca - 0.3516 * (x_naca**2) + 0.2843 * (x_naca**3) - 0.1015 * (x_naca**4))
    base_airfoil = np.column_stack((x_naca, y_naca))
    
    # Define spanwise stations and outboard smoothstep deflections
    stations = np.array([0.0, 0.25, 0.5, 0.75, 1.0])
    deflections = np.array([0.0, 0.0, 0.05, 0.15, 0.30])  # Radians
    
    # 2. Build Morphing Wing Geometry in OpenVSP
    builder = VSPMorphingWingBuilder(span=2000.0, root_chord=300.0, tip_chord=150.0)
    builder.apply_spanwise_smoothstep_airfoils(stations, deflections, base_airfoil)
    
    # Save the model to a .vsp3 file for visual inspection
    vsp = sys.modules['openvsp']
    vsp.WriteVSPFile("uav_morphing_wing.vsp3")
    print("Model saved to uav_morphing_wing.vsp3")
    
    # 3. Initialize and Execute VSPAERO Analysis
    runner = VSPAeroRunner(geom_id="MorphingUAVWing")
    analysis_name = runner.setup_analysis(alpha=4.0, mach=0.1)
    
    # Run the CFD panel solver
    results_id = runner.run_analysis(analysis_name)
    
    # Extract aerodynamic forces
    cl, cd = runner.extract_forces(results_id)
    print(f"Pipeline execution complete! C_L = {cl:.4f}, C_D = {cd:.4f}")

if __name__ == "__main__":
    main()