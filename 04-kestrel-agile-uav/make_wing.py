import openvsp as vsp
import subprocess 

# 1. Start with a clean, blank OpenVSP model
vsp.VSPRenew()

# 2. Add a standard Wing component
wing_id = vsp.AddGeom("WING")

# 3. Change the wing's span, root chord, tip chord, and sweep
vsp.SetParmVal(wing_id, "Span", "XSec_1", 8.0)  # Half-span (total span = 16 m)
vsp.SetParmVal(wing_id, "Root_Chord", "XSec_1", 2.5)
vsp.SetParmVal(wing_id, "Tip_Chord", "XSec_1", 1.0)
vsp.SetParmVal(wing_id, "Sweep", "XSec_1", 25.0)  # 25 degrees sweep

# 4. Update the geometry and save it as a real OpenVSP file!
vsp.Update()
vsp.WriteVSPFile("my_first_wing.vsp3")

print("Success! Created my_first_wing.vsp3")

# Launches OpenVSP and loads your newly created file automatically!
subprocess.Popen([
    r"C:\OpenVSP\OpenVSP-3.56.0-win64\vsp.exe",
    "my_first_wing.vsp3",
])