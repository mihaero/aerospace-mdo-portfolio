import aerotools

# Aircraft parameters (a small Cessna-style plane)
weight = 11000.0  # Weight of the plane in Newtons
rho = 1.225  # Sea-level air density (kg/m^3)
area = 16.0  # Wing area (m^2)
cl_max = 1.4  # Maximum lift coefficient

# A list of test airspeeds (m/s)
test_speeds = [20, 25, 30, 35, 40, 45, 50]

# Loop through every speed in our list one by one
for speed in test_speeds:
  # Call YOUR function from aerotools.py
  lift = aerotools.calculate_lift(rho, speed, area, cl_max)

  # Make an engineering decision using if / else
  if lift >= weight:
    print(f"Speed {speed} m/s -> Lift is {lift:.0f} N -> CAN FLY!")
  else:
    print(f"Speed {speed} m/s -> Lift is {lift:.0f} N -> Too slow (Stall)")
