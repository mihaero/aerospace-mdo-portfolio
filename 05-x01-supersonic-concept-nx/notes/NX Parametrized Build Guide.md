# X-01 NX Parametrized Build Guide 
## Fuselage, Wing, Inlet â€” First-Principles Feature Construction

**Purpose**: Step-by-step instructions to build a parametrized X-01 model in Siemens NX using expressions and datum-driven features. This guide is standalone; follow it in parallel with the Expressions list.

---

## PART 0: EXPRESSION SETUP (COPY-PASTE INTO NX)

Open your NX part. Go to **Tools â†’ Expressions** (or **Insert â†’ Reference â†’ Expression**).

Create these expressions in the order below. Paste the exact text after the `=` sign.

### A. Geometry Drivers (overall)
```
Fuselage_L_mm = 12075.0
Fuselage_Dmax_mm = 1050.0
Fineness = 11.50
Amax_m2 = 0.8659
fuselage_D = Fuselage_Dmax_mm
fuselage_L = Fuselage_L_mm
```

### B. Wing Planform
```
Wing_A_m2 = 8.1217
Wing_Span_mm = 4936.1
Wing_AR = 3.00
Wing_taper = 0.28
Wing_sweepLE_deg = 50.0
Wing_rootChord_mm = 2570.9
Wing_tipChord_mm = 719.9
Wing_MAC_mm = 1818.9
Wing_tOverC = 0.045
Wing_rootThickness_mm = 115.7
Wing_tipThickness_mm = 32.4
Wing_apex_STA_mm = 5020.0
Wing_rootTE_STA_mm = 7590.0
Wing_tipLE_STA_mm = 7961.0
Wing_tipTE_STA_mm = 8681.0
Wing_yMAC_mm = 1002.7
Wing_MAC_LE_STA_mm = 6214.0
```

### C. Tail Geometry
```
HT_S_m2 = 1.0875
VT_S_m2 = 0.5533
HT_quarterChord_STA_mm = 10750.0
VT_quarterChord_STA_mm = 10600.0
```

### D. Engine & Inlet
```
Engine_T_ab_kN = 26.283
Engine_T_dry_kN = 16.331
Engine_D_mm = 513.8
Engine_L_mm = 2605.3
EngineBay_D_mm = 650.8
EngineBay_L_mm = 3155.3
EngineFace_STA_mm = 9995.0
NozzleExit_STA_mm = 12600.0
Inlet_ramp_deg = 8.90
Inlet_captureArea_m2 = 0.1205
Inlet_captureArea_mm2 = Inlet_captureArea_m2 * 1e6
Inlet_captureArea_each_mm2 = Inlet_captureArea_mm2 / 2
Inlet_throatArea_m2 = 0.1070
Inlet_throatArea_mm2 = Inlet_throatArea_m2 * 1e6
Inlet_diffuser_L_mm = 3200.0
```

### E. Gear & Payload
```
NoseGear_STA_mm = 3550.0
MainGear_STA_mm = 7761.0
Wheelbase_mm = MainGear_STA_mm - NoseGear_STA_mm
Track_mm = 2100.0
CG_gross_STA_mm = 6797.0
```

### F. Area-ruled fuselage station definitions
Create one expression per section. Use this pattern:

```
STA_0_mm = 0
DIA_0_mm = 0
STA_45_mm = 450
DIA_45_mm = 249
STA_90_mm = 900
DIA_90_mm = 407
STA_135_mm = 1350
DIA_135_mm = 536
... (continue for all 31 stations from table below)
STA_1260_mm = 12600
DIA_1260_mm = 540
```

**Complete station table** (for copy-paste into Expressions):
```
STA_000_mm = 0      || DIA_000_mm = 0
STA_045_mm = 450    || DIA_045_mm = 249
STA_090_mm = 900    || DIA_090_mm = 407
STA_135_mm = 1350   || DIA_135_mm = 536
STA_180_mm = 1800   || DIA_180_mm = 645
STA_225_mm = 2250   || DIA_225_mm = 709
STA_270_mm = 2700   || DIA_270_mm = 738
STA_315_mm = 3150   || DIA_315_mm = 804
STA_360_mm = 3600   || DIA_360_mm = 907
STA_405_mm = 4050   || DIA_405_mm = 994
STA_450_mm = 4500   || DIA_450_mm = 1033
STA_495_mm = 4950   || DIA_495_mm = 1063
STA_540_mm = 5400   || DIA_540_mm = 1074
STA_585_mm = 5850   || DIA_585_mm = 1056
STA_630_mm = 6300   || DIA_630_mm = 1020
STA_675_mm = 6750   || DIA_675_mm = 980
STA_720_mm = 7200   || DIA_720_mm = 956
STA_765_mm = 7650   || DIA_765_mm = 971
STA_810_mm = 8100   || DIA_810_mm = 990
STA_855_mm = 8550   || DIA_855_mm = 991
STA_900_mm = 9000   || DIA_900_mm = 946
STA_945_mm = 9450   || DIA_945_mm = 888
STA_990_mm = 9900   || DIA_990_mm = 819
STA_1035_mm = 10350 || DIA_1035_mm = 738
STA_1080_mm = 10800 || DIA_1080_mm = 597
STA_1125_mm = 11250 || DIA_1125_mm = 540
STA_1170_mm = 11700 || DIA_1170_mm = 540
STA_1215_mm = 12150 || DIA_1215_mm = 540
STA_1260_mm = 12600 || DIA_1260_mm = 540
```

---

## PART 1: FUSELAGE BUILD

### Step 1.0: Datum Plane Foundation

Create datum planes in the XC plane (YZ is vertical, X is longitudinal).

| Datum | Type | Location | Purpose |
|---|---|---|---|
| DTM_NOSE | Planar | X = 0 | Reference nose station |
| DTM_WING_APEX | Planar | X = Wing_apex_STA_mm | Wing placement reference |
| DTM_CG | Planar | X = CG_gross_STA_mm | Balance check |
| DTM_ENGINE_FACE | Planar | X = EngineFace_STA_mm | Engine bay position |
| DTM_NOZZLE_EXIT | Planar | X = NozzleExit_STA_mm | Aft fuselage boundary |

**How to create in NX**:
1. **Insert â†’ Datum â†’ Plane**
2. **Through Point, Normal to Axis** or **Offset from Plane**
3. Use **X = [expression]** in the coordinate input

### Step 1.1: Fuselage Centerline Datum Axis

Create the main fuselage axis along the X direction through the origin.

1. **Insert â†’ Datum â†’ Axis**
2. Select the **Z-axis** (or define a line along X through XY plane origin)
3. This will be your fuselage rotation axis for all circular sections

### Step 1.2: Build the Nose-to-Cockpit Taper (STA 0 to STA 2.25 m)

Create a **Datum Curve** from the nose tip to the cockpit by sketching the profile in the XZ plane.

**Sketch on DTM_NOSE (YZ plane)**:
- Create a point at **[0, 0]** (nose apex, diameter = 0)
- Create a line tangent to a small arc that smooths to the side

Then create **revolved surfaces** using each diameter station:

1. **Sketch on YZ plane at X=STA_000**: circle, diameter = DIA_000_mm (= 0, so a point)
2. **Sketch on YZ plane at X=STA_045**: circle, diameter = DIA_045_mm
3. **Sketch on YZ plane at X=STA_090**: circle, diameter = DIA_090_mm
4. Continue to **STA_225** (cockpit region)
5. Use **Loft** or **Fill Surface** between consecutive circles

**Alternative (faster)**: 
- Sketch the outer profile in the XZ plane (half-nose profile)
- Use **Revolve** around the X-axis
- Use the diameter expressions directly as sketch constraints

### Step 1.3: Build the Fuselage Barrel (STA 2.25 to STA 10.35 m)

This is where the fuselage is at maximum diameter.

Create circles at each station and loft between them:

**Loop over stations STA_225 to STA_1035**:

For each station pair (e.g., STA_225 â†’ STA_270):
1. **Sketch on plane at X = STA_i**: create circle with diameter = DIA_i_mm, constrained to centerline axis
2. **Sketch on plane at X = STA_(i+1)**: create circle with diameter = DIA_(i+1)_mm
3. **Insert â†’ Surface â†’ Loft** between the two circles
4. Repeat for all consecutive pairs

**Pro tip**: Create datum planes at **every 450 mm station** (STA_045, STA_090, etc.). Then create circles on each. Then batch-loft between them. This is tedious but parametrized.

### Step 1.4: Build the Boattail/Nozzle Taper (STA 10.35 to STA 12.60 m)

The aft section tapers down to the nozzle exit.

**Constraints**:
- Diameter at STA_1035 = DIA_1035_mm = 738 mm
- Diameter at STA_1260 = DIA_1260_mm = 540 mm (nozzle exit floor)
- Minimum diameter floor is **540 mm** at the nozzle (constrain this; don't let it pinch smaller)

Use the same loft approach:
1. **Sketch circles at STA_1035, STA_1080, STA_1125, STA_1170, STA_1215, STA_1260**
2. **Loft** between consecutive circles with **Smooth** curvature continuity if possible

### Step 1.5: Cockpit & Canopy Window

Create the transparent canopy:

1. **Sketch on XZ plane**: canopy profile (parabolic windscreen from STA ~1950 to ~4050 mm, bulging outward)
2. **Revolve** around X-axis
3. Create a **swept surface** or **surface from curves** for the canopy glass (optional; can skip for first iteration)

### Step 1.6: Pilot Ingress (Canopy Cut)

Skip this for the first spiral or create a simple **Cavity Extrude** opening.

### Step 1.7: Air Intake Duct (Nose Avionics Volume)

Create a **cylindrical duct** from the nose probe inlet through to the cockpit avionics bay:

1. **Sketch a circle** on plane at X = 0, diameter â‰ˆ 150 mm (air-data probe)
2. **Extrude** this circle along the X-axis to ~STA_900, with decreasing diameter
3. Use **Swept Feature** with a centerline curve for smooth taper

---

## PART 2: WING BUILD

### Step 2.0: Wing Reference Datums

Create reference planes for the wing:

| Datum | Location | Purpose |
|---|---|---|
| DTM_WING_ROOT_LE | X = Wing_apex_STA_mm, sweep reference | Root leading-edge |
| DTM_WING_ROOT_TE | X = Wing_rootTE_STA_mm | Root trailing-edge |
| DTM_WING_TIP_LE | X = Wing_tipLE_STA_mm | Tip leading-edge |
| DTM_WING_TIP_TE | X = Wing_tipTE_STA_mm | Tip trailing-edge |
| DTM_WING_SEMISPAN | Y = Wing_yMAC_mm | MAC spanwise location |

### Step 2.1: Root Airfoil Section

Create the **root airfoil** (at Y = 0, attached to fuselage):

1. **Sketch on plane at X = Wing_apex_STA_mm**
2. Draw a **biconvex/supercritical airfoil profile**:
   - Chord = Wing_rootChord_mm = 2570.9 mm
   - Thickness = Wing_rootThickness_mm = 115.7 mm
   - Maximum thickness at ~30% chord
   - Leading-edge radius â‰ˆ 5 mm
   - Trailing-edge sharp (0.5 mm thickness for sharp)
3. Position so **leading-edge is at X = Wing_apex_STA_mm, Y = 0**
4. Constrain with expressions

**Parametrized biconvex template**:
```
Assuming symmetric airfoil, create two curves (upper/lower surface):
x_norm = x / chord  (normalized chordwise position)
y_upper = t_c * 4 * x_norm * (1 - x_norm)  (maximum at x_norm = 0.3)
y_lower = -y_upper
Then scale by actual chord and offset to fuselage centerline.
```

### Step 2.2: Tip Airfoil Section

Create the **tip airfoil** (at Y = Wing_b_mm/2 â‰ˆ 2468 mm):

1. **Sketch on plane at X = Wing_tipLE_STA_mm, Y = Wing_b_mm/2**
2. Draw airfoil:
   - Chord = Wing_tipChord_mm = 719.9 mm
   - Thickness = Wing_tipThickness_mm = 32.4 mm
   - Same biconvex template, scaled
3. Constrain leading-edge to **X = Wing_tipLE_STA_mm, Y = Wing_b_mm/2**

### Step 2.3: Loft the Wing Surface

Create the wing **solid** or **surface** by lofting between root and tip.

**Option A: Surface Loft (faster for visualization)**:
1. Create intermediate airfoil sections at Y = 0.5, 1.0, 1.5, 2.0 m (spanwise stations)
   - Interpolate chord and thickness linearly
   - Account for leading-edge sweep (LE moves aft with span)
2. **Insert â†’ Surface â†’ Loft** through all sections
3. Repeat for **upper surface** and **lower surface** separately, or use **Sweep** with a spine curve

**Option B: Solid Extrude + Sweep (parametrized)**:
1. Sketch the root airfoil profile as a 2D cross-section
2. Create a **swept datum curve** along the span that accounts for sweep and twist
3. Use **Sweep Feature** with this spine to extrude the airfoil along the span

### Step 2.4: Wing Carry-Through Box (Center Fuselage Integration)

Create a **solid box** for the wing root that passes through the fuselage:

1. **Sketch on XY plane** (looking down from top):
   - Rectangle: aft edge at X = Wing_rootTE_STA_mm, forward edge at X = Wing_apex_STA_mm
   - Width: Y = Â±200 mm (from fuselage centerline, extends into fuselage)
   - This is the structural box footprint
2. **Extrude** vertically (Z direction) with height â‰ˆ 100 mm
3. This becomes the internal spar/box structure

### Step 2.5: Wing-to-Fuselage Fillet

Create a smooth **fillet/blend** where the wing meets the fuselage:

1. Use **Face Fillet** at the wing-fuselage junction
2. Radius â‰ˆ 50 mm
3. Propagate along the root chord

---

## PART 3: INLET BUILD

### Step 3.0: Inlet Location & Orientation

The inlet sits on the **fuselage nose**, forward of the cockpit.

Reference:
- **Capture area location**: STA â‰ˆ 0â€“1200 mm
- **Throat location**: STA â‰ˆ 2000â€“2500 mm (approximate)
- **Engine face location**: STA = EngineFace_STA_mm = 9995 mm

### Step 3.1: External Inlet Capture Lip

Create the **supersonic ramp** geometry:

1. **Sketch on YZ plane at X â‰ˆ 0â€“500 mm**:
   - Draw a **circular arc** for the capture lip
   - Radius â‰ˆ **180 mm** (to match fuselage nose curvature)
   - Full circle initially, then trim to capture area width (Â±Inlet_captureArea_each_mm2^0.5 mm)

2. **Sketch on XZ plane (side view)**:
   - Draw the **external ramp profile**:
     - Forward edge (lip) at X â‰ˆ 0
     - Ramp angle = Inlet_ramp_deg = 8.90 degrees
     - Ramp extends aft about 1000 mm (STA 0 to STA 1000 approx)
     - Creates oblique shock structure

3. **Revolve** the ramp profile around the X-axis (for a **chin/belly inlet**), or **Sweep** it around the side (for **side inlets**)

### Step 3.2: Internal Duct (Oblique-Shock Compression Section)

After the external ramp, the air undergoes **oblique shock** and begins **subsonic diffusion**.

1. **Sketch circles** at key stations:
   - X â‰ˆ 1000 mm (post-oblique-shock): diameter â‰ˆ 350 mm
   - X â‰ˆ 1500 mm (diffuser entry): diameter â‰ˆ 370 mm
   - X â‰ˆ 5000 mm (diffuser mid-point): diameter â‰ˆ 450 mm
   - X â‰ˆ 8500 mm (pre-engine-face): diameter â‰ˆ 500 mm

2. **Loft** circles through these stations with **smooth continuity**
   - Area ratio from post-shock to engine face: â‰ˆ2.0:1
   - This is the subsonic diffuser

3. **Constraint check**: Ensure **throat area** at station ~2000 mm is â‰ˆ Inlet_throatArea_mm2 = 107,000 mmÂ² â†’ diameter â‰ˆ 370 mm

### Step 3.3: Boundary Layer Diverter / Bypass Doors

For static/low-speed operation, the inlet needs to bleed excess flow:

1. **Sketch a slot** or **scoop** opening on the fuselage side, ~50â€“80 mm width, spanning STA 500â€“1500 mm
2. **Extrude** inward to a bleed duct that routes to atmosphere
3. Alternatively, create a **flush-panel design** with hinged doors (skip in first spiral)

### Step 3.4: Diffuser S-Duct

The duct **must turn smoothly** to align with the engine (which sits on the centerline aft):

1. **Sketch a centerline curve** that:
   - Starts at X â‰ˆ 2000 mm, Z â‰ˆ +200 mm (below nose)
   - Ends at X = EngineFace_STA_mm, Z â‰ˆ 0 (engine centerline)
   - Total S-bend length: â‰ˆ 3200 mm (matches Inlet_diffuser_L_mm)

2. **Sweep a circle** (diameter starting â‰ˆ360 mm, ending â‰ˆ514 mm) along this centerline curve
   - Use **Swept Feature** with the centerline as the spine

### Step 3.5: Inlet Integration into Fuselage

The fuselage **must be cut** to accommodate the inlet duct:

1. **Create a datum surface** for the external inlet capture lip shape
2. **Trim the nose** of the fuselage using this surface (use **Sheet Body â†’ Trim**)
3. **Fillet edges** where the inlet meets the fuselage nose (radius â‰ˆ 30 mm)

---

## PART 4: ASSEMBLY & FINAL CHECKS

### Step 4.0: Create Subassemblies

For easy management, organize into:

```
TOP_ASSEMBLY
â”œâ”€â”€ FUSELAGE_BODY
â”‚   â”œâ”€â”€ Nose-to-Cockpit (STA 0â€“2250 mm)
â”‚   â”œâ”€â”€ Barrel (STA 2250â€“10350 mm)
â”‚   â””â”€â”€ Boattail (STA 10350â€“12600 mm)
â”œâ”€â”€ WING_ASSEMBLY
â”‚   â”œâ”€â”€ Left-Wing-Surface
â”‚   â”œâ”€â”€ Right-Wing-Surface
â”‚   â””â”€â”€ Wing-Carry-Through-Box
â”œâ”€â”€ INLET_ASSEMBLY
â”‚   â”œâ”€â”€ External-Ramp
â”‚   â”œâ”€â”€ Internal-Duct
â”‚   â”œâ”€â”€ Diffuser-S-Duct
â”‚   â””â”€â”€ Bleed-Scoop
â””â”€â”€ EMPENNAGE (Horizontal + Vertical Tail)
    â”œâ”€â”€ Horizontal-Tail
    â””â”€â”€ Vertical-Tail
```

### Step 4.1: Datum Axes for CG & Balance

Create reference axes and points:

1. **Point at CG_gross_STA_mm**: mark the balance point
   - X = CG_gross_STA_mm
   - Y = 0
   - Z = height of CG above fuselage centerline (estimate â‰ˆ 50 mm)

2. Create a **vertical datum axis** at this point for balance visualization

### Step 4.2: Mass Properties Check

1. **Tools â†’ Mass Properties**
2. Assign densities:
   - Fuselage structure: 2700 kg/mÂ³ (aluminum)
   - Wing composite: 1600 kg/mÂ³
   - Empennage: 1600 kg/mÂ³
3. Verify:
   - Empty weight â‰ˆ 1632.5 kg
   - CG location â‰ˆ 6797 mm along length

### Step 4.3: Cross-Section Cuts for Visualization

Create **datum planes** at key stations and take section slices:

1. **DTM at X = Wing_apex_STA_mm** â†’ see fuselage + wing root
2. **DTM at X = Wing_yMAC_mm** â†’ see wing at MAC
3. **DTM at X = EngineFace_STA_mm** â†’ see engine/aft bay
4. Use **Insert â†’ Drawing â†’ Sketcher â†’ Create Section** on each datum

---

## PART 5: PARAMETRIC RELATIONSHIPS & CHANGE STRATEGY

### If you want to change overall size (scale the whole aircraft):

Create a **SCALE factor** expression:

```
SCALE = 1.0  || Change to 1.1 to scale everything +10%
```

Then modify key expressions:

```
Fuselage_L_mm = 12075.0 * SCALE
Fuselage_Dmax_mm = 1050.0 * SCALE
Wing_S_m2 = 8.1217 * SCALE  // Actually area scales with SCALE^2, be careful
Wing_b_mm = 4936.1 * SCALE
Wing_rootChord_mm = 2570.9 * SCALE
... (all linear dimensions Ã— SCALE)
```

### If you want to change Wing Loading (W/S):

```
W_S_target = 300.0  || kg/m^2
Wing_S_m2_new = W0_kg / W_S_target
```

Then recalculate span and chord:

```
Wing_b_mm = sqrt(Wing_AR * Wing_S_m2_new * 1e6)
Wing_rootChord_mm = 2.0 * Wing_S_m2_new * 1e6 / (Wing_b_mm * (1 + Wing_taper))
```

### If you want to change sweep or taper:

```
Wing_sweepLE_deg = 50.0  || Change directly
Wing_taper = 0.28  || Change directly
```

Then use **Feature Parameters â†’ Edit Constraints** to re-solve sketches.

---

## PART 6: MESH & CFD PREP

Once the CAD is parametrized, export for meshing:

1. **File â†’ Export â†’ .STEP or .IGES** (for external CFD tools)
2. **File â†’ Export â†’ .STL** (for visualization/quick checks)
3. For Ansys integration, export as **Parasolid** (.x_t) or native **STEP**

---

## TROUBLESHOOTING

### **Fuselage lofts are failing**
- Ensure all circles are on **perpendicular planes** at each station
- Use **Loft â†’ Spine** to guide the surface along a centerline curve
- If sections twist, adjust the **Section Angle** parameter in Loft

### **Wing airfoil sketches won't constrain properly**
- Pin down the **leading-edge** and **trailing-edge** points first with absolute coordinates
- Then let the maximum thickness location float (it should sit automatically at ~30% chord)
- Use **Project Curve** to snap the profile to the fuselage surface at the root

### **Engine duct won't sweep smoothly**
- Create the **spine curve** (centerline) first as a separate datum curve, not inline
- Use **Sweep â†’ Spine** and select that datum curve explicitly
- If the duct pinches, check that the **sweep profile diameter** doesn't shrink too fast

### **CG doesn't match predictions**
- Check that fuselage density is set correctly (2700 kg/mÂ³ for aluminum, not 1000)
- Make sure wing carry-through box is actually a **solid**, not a surface
- Verify that engine is modeled as a solid cylinder with correct density (~8000 kg/mÂ³ for titanium alloy engine)

---

## NEXT STEPS AFTER PARAMETRIC CAD

1. **Run a meshing study** on the fuselage + wing baseline
2. **Steady CFD** at M=0.9 / 6000 m (low-speed baseline) to get L/D
3. **Transonic run** at M=1.05 / 11000 m to find transonic drag rise
4. **Supersonic run** at M=1.5 / 15240 m to validate cruise
5. **Check trim & stability** (CG vs. neutral point)
6. **FEA load cases**: 9g pull-up wing bending, 3g landing gear impact
7. **Compare CFD drag vs. prediction** and iterate fuselage area ruling if needed

Good luck. The parametric part is the hard part. Once it's set up, changes are fast.