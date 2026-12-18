import math
import openvsp as vsp

# Dimensions use OpenVSP's current length units (typically inches).
FUSELAGE_LENGTH = 1000.0
MAX_WIDTH = 150.0
MAX_HEIGHT = 150.0
OUTPUT_FILE = "sample_fuselage.vsp3"

# Start with a blank model.
vsp.ClearVSPModel()

fuselage_id = vsp.AddGeom("FUSELAGE")
vsp.SetGeomName(fuselage_id, "SampleFuselage")
vsp.SetParmVal(fuselage_id, "Length", "Design", FUSELAGE_LENGTH)

# Shape the cross-sections into a simple nose-to-tail taper.
xsec_surface = vsp.GetXSecSurf(fuselage_id, 0)
xsec_count = vsp.GetNumXSec(xsec_surface)

if xsec_count < 3:
    raise RuntimeError("The fuselage needs at least three cross-sections.")

for index in range(1, xsec_count - 1):
    position = index / (xsec_count - 1)
    scale = math.sin(math.pi * position) ** 0.7
    xsec_id = vsp.GetXSec(xsec_surface, index)

    vsp.SetXSecWidth(xsec_id, MAX_WIDTH * scale)
    vsp.SetXSecHeight(xsec_id, MAX_HEIGHT * scale)

vsp.Update()
vsp.WriteVSPFile(OUTPUT_FILE)
print(f"Saved OpenVSP model to {OUTPUT_FILE}")