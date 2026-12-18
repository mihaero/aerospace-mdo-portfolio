import numpy as np

# Basic rectangular wing dimensions (in meters)
wingspan = 10.0
chord = 1.5

wing_area = wingspan * chord
aspect_ratio = (wingspan ** 2) / wing_area

print("Wing Area (m^2):", wing_area)
print("Aspect Ratio:", aspect_ratio)
