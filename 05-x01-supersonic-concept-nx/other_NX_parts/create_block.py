import NXOpen


def main():
  # 1. Connect to the active Siemens NX session and current work part
  theSession = NXOpen.Session.GetSession()
  workPart = theSession.Parts.Work

  # 2. Set up a Block (solid box) builder
  nullFeatures_Feature = NXOpen.Features.Feature.Null
  blockBuilder = workPart.Features.CreateBlockFeatureBuilder(
      nullFeatures_Feature
  )

  # 3. Define origin corner (0, 0, 0) and dimensions in millimeters (Length, Width, Height)
  origin = NXOpen.Point3d(0.0, 0.0, 0.0)
  blockBuilder.SetOriginAndLengths(origin, "200.0", "50.0", "25.0")

  # 4. Build the 3D solid block and clean up memory
  blockBuilder.CommitFeature()
  blockBuilder.Destroy()


if __name__ == "__main__":
  main()
