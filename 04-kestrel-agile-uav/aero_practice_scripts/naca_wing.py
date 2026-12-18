import numpy as np
import pythoncom
import win32com.client


def get_naca4_points(
    m=0.02, p=0.4, t=0.12, chord=0.25, num_points=40
):  # NACA 2412, 250 mm chord
  # Cosine spacing packs more points near the curved leading edge
  beta = np.linspace(0, np.pi, num_points)
  x = 0.5 * (1.0 - np.cos(beta))

  # Thickness distribution equation
  yt = (
      5
      * t
      * (
          0.2969 * np.sqrt(x)
          - 0.1260 * x
          - 0.3516 * x**2
          + 0.2843 * x**3
          - 0.1036 * x**4
      )
  )

  # Mean camber line
  yc = np.where(
      x < p,
      (m / p**2) * (2 * p * x - x**2),
      (m / (1 - p) ** 2) * ((1 - 2 * p) + 2 * p * x - x**2),
  )

  # Upper surface (Trailing Edge -> Leading Edge) + Lower surface (Leading Edge -> Trailing Edge)
  xu = np.flip(x) * chord
  yu = np.flip(yc + yt) * chord
  xl = x[1:] * chord
  yl = (yc[1:] - yt[1:]) * chord

  return np.concatenate([xu, xl]), np.concatenate([yu, yl])


# 1. Connect to SolidWorks
sw = win32com.client.Dispatch("SldWorks.Application")
model = sw.ActiveDoc

if model is None:
  print("Please open a blank Part in SolidWorks first!")
else:
  # 2. Start sketch on Front Plane and draw the NACA 2412 airfoil loop
  model.Extension.SelectByID2(
      "Front Plane",
      "PLANE",
      0,
      0,
      0,
      False,
      0,
      win32com.client.VARIANT(pythoncom.VT_DISPATCH, None),
      0,
  )
  model.SketchManager.InsertSketch(True)
  model.SketchManager.AddToDB = (
      True  # Speeds up drawing and disables auto-snapping glitches
  )

  xs, ys = get_naca4_points(
      m=0.02, p=0.4, t=0.12, chord=0.25
  )  # 250 mm chord NACA 2412
  for i in range(len(xs) - 1):
    model.SketchManager.CreateLine(
        float(xs[i]), float(ys[i]), 0.0, float(xs[i + 1]), float(ys[i + 1]), 0.0
    )

  model.SketchManager.AddToDB = False
  model.SketchManager.InsertSketch(True)

  # 3. Extrude the airfoil into a 0.60 m (600 mm) 3D wing!
  model.FeatureManager.FeatureExtrusion2(
      True,
      False,
      False,
      0,
      0,
      0.60,
      0.0,
      False,
      False,
      False,
      False,
      0.0,
      0.0,
      False,
      False,
      False,
      False,
      True,
      True,
      True,
      0,
      0,
      False,
  )

  # 4. Select the front airfoil face and cut 3 weight-saving circular holes through the wing
  model.Extension.SelectByID2(
      "",
      "FACE",
      0.10,
      0.005,
      0.60,
      False,
      0,
      win32com.client.VARIANT(pythoncom.VT_DISPATCH, None),
      0,
  )
  model.SketchManager.InsertSketch(True)
  model.SketchManager.AddToDB = True

  for hole_x in [0.07, 0.125, 0.175]:
    model.SketchManager.CreateCircleByRadius(hole_x, 0.004, 0.0, 0.007)

  model.SketchManager.AddToDB = False
  model.SketchManager.InsertSketch(True)

  # Through-all Extruded Cut (end condition 1 = Through All)
  model.FeatureManager.FeatureCut4(
      True,
      False,
      False,
      1,
      0,
      0.60,
      0.0,
      False,
      False,
      False,
      False,
      0.0,
      0.0,
      False,
      False,
      False,
      False,
      False,
      True,
      True,
      True,
      True,
      False,
      0,
      0.0,
      False,
      False,
  )

  model.ViewZoomtofit2()
  print("Success! 3D NACA 2412 Wing with weight-reduction holes generated!")
