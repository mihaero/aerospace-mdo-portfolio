# File 1: aero_tools.py
def calculate_lift(rho, speed, area, cl):
  return 0.5 * rho * (speed**2) * area * cl


def calculate_drag(rho, speed, area, cd):
  return 0.5 * rho * (speed**2) * area * cd
