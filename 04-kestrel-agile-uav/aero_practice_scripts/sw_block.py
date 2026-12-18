import pythoncom
import win32com.client

# 1. Connect to your active SolidWorks window
sw = win32com.client.Dispatch("SldWorks.Application")
model = sw.ActiveDoc

if model is None:
  print("Please open a blank Part in SolidWorks first!")
else:
  # 2. Select the Front Plane and start a new 2D sketch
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

  # 3. Draw a corner rectangle (Coordinates are in METERS: 0.2m x 0.1m = 200mm x 100mm)
  model.SketchManager.CreateCornerRectangle(0.0, 0.0, 0.0, 0.2, 0.1, 0.0)

  # 4. Close the sketch
  model.SketchManager.InsertSketch(True)

  # 5. Extrude the rectangle into a 3D solid block (Depth = 0.05m = 50mm)
  model.FeatureManager.FeatureExtrusion2(
      True,
      False,
      False,
      0,
      0,
      0.05,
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

  # 6. Zoom to fit so you can see your new 3D part clearly!
  model.ViewZoomtofit2()
  print("Success! 3D solid block created in SolidWorks!")
