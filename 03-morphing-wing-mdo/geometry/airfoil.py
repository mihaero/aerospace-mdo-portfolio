import numpy as np
import matplotlib.pyplot as plt

def generate_naca4(naca_code: str, num_points: int = 100):
    """
    Generates upper and lower surface coordinates for a NACA 4-digit airfoil
    using analytical equations and cosine spacing.
    
    Parameters:
    - naca_code (str): 4-digit string (e.g., '2412')
    - num_points (int): Number of points along the chord (total points will be ~2 * num_points)
    
    Returns:
    - coords (np.ndarray): Array of shape (N, 2) containing [x, y] coordinates
    """
    m = int(naca_code[0]) / 100.0
    p = int(naca_code[1]) / 10.0
    t = int(naca_code[2:]) / 100.0

    # 1. Cosine spacing for x-coordinates (clusters points at leading & trailing edges)
    beta = np.linspace(0.0, np.pi, num_points)
    x = 0.5 * (1.0 - np.cos(beta))

    # 2. Thickness distribution (Standard NACA 4-digit formula)
    a0 =  0.2969
    a1 = -0.1260
    a2 = -0.3516
    a3 =  0.2843
    a4 = -0.1015  # Note: -0.1015 (or -0.1036 for closed trailing edge; standard uses -0.1015)

    yt = (t / 0.2) * (
        a0 * np.sqrt(x) + 
        a1 * x + 
        a2 * x**2 + 
        a3 * x**3 + 
        a4 * x**4
    )

    # 3. Mean camber line and its derivative
    yc = np.zeros_like(x)
    dyc_dx = np.zeros_like(x)

    if m > 0 and p > 0:
        # Forward of maximum camber
        mask_fwd = x <= p
        yc[mask_fwd] = (m / p**2) * (2.0 * p * x[mask_fwd] - x[mask_fwd]**2)
        dyc_dx[mask_fwd] = (2.0 * m / p**2) * (p - x[mask_fwd])

        # Aft of maximum camber
        mask_aft = x > p
        yc[mask_aft] = (m / (1.0 - p)**2) * ((1.0 - 2.0 * p) + 2.0 * p * x[mask_aft] - x[mask_aft]**2)
        dyc_dx[mask_aft] = (2.0 * m / (1.0 - p)**2) * (p - x[mask_aft])

    # 4. Calculate upper and lower surface coordinates
    theta = np.arctan(dyc_dx)

    xu = x - yt * np.sin(theta)
    yu = yc + yt * np.cos(theta)

    xl = x + yt * np.sin(theta)
    yl = yc - yt * np.cos(theta)

    # 5. Combine into a single continuous loop (Trailing edge -> Upper -> Leading -> Lower -> Trailing edge)
    # Order: Lower surface reversed (from leading edge to trailing edge) + Upper surface (from trailing to leading)
    x_combined = np.concatenate([xl[::-1], xu[1:]])
    y_combined = np.concatenate([yl[::-1], yu[1:]])

    coords = np.column_stack((x_combined, y_combined))
    return coords

def apply_morphing(coords: np.ndarray, hinge_x: float = 0.7, deflection_deg: float = 5.0):
    """
    Applies a smooth, gap-free trailing-edge deflection aft of a hinge point
    using a cubic smoothstep blending function to preserve structural continuity.
    
    Parameters:
    - coords (np.ndarray): Array of shape (N, 2) containing [x, y] airfoil coordinates
    - hinge_x (float): Chordwise location of the morphing hinge (0 to 1)
    - deflection_deg (float): Deflection angle in degrees (positive is trailing edge up/down)
    
    Returns:
    - morphed_coords (np.ndarray): Modified coordinates with a sealed, continuous trailing edge
    """
    delta = np.radians(deflection_deg)
    morphed_coords = coords.copy()
    
    x = morphed_coords[:, 0]
    y = morphed_coords[:, 1]
    
    # Initialize smooth blending weight (0 at/ahead of hinge, ramping smoothly to 1 at trailing edge)
    w = np.zeros_like(x)
    aft_mask = x >= hinge_x
    
    if np.any(aft_mask):
        # Normalized distance from hinge to trailing edge (0 to 1)
        xi = (x[aft_mask] - hinge_x) / (1.0 - hinge_x)
        # Cubic smoothstep formula: 3*xi^2 - 2*xi^3 (ensures zero slope/kink at the hinge)
        w[aft_mask] = 3.0 * xi**2 - 2.0 * xi**3
        
    # Both upper and lower surfaces deflect together smoothly along the camber line
    dy_deflection = (x - hinge_x) * np.tan(delta) * w
    
    # Apply vertical shift while keeping thickness distribution intact
    morphed_coords[:, 1] = y + dy_deflection
    
    return morphed_coords

if __name__ == "__main__":
    # Generate baseline and morphed airfoils
    baseline = generate_naca4("2412", num_points=150)
    morphed_up = apply_morphing(baseline, hinge_x=0.7, deflection_deg=10.0)
    morphed_down = apply_morphing(baseline, hinge_x=0.7, deflection_deg=-10.0)
    
    plt.figure(figsize=(10, 4))
    plt.plot(baseline[:, 0], baseline[:, 1], 'k--', lw=1.5, label="Baseline NACA 2412")
    plt.plot(morphed_up[:, 0], morphed_up[:, 1], 'b-', lw=2, label="Morphed (+10° TE)")
    plt.plot(morphed_down[:, 0], morphed_down[:, 1], 'r-', lw=2, label="Morphed (-10° TE)")
    
    plt.title("Parametric Morphing Airfoil Kinematics")
    plt.xlabel("Chord ($x/c$)")
    plt.ylabel("Thickness ($y/c$)")
    plt.axis("equal")
    plt.grid(True)
    plt.legend()
    plt.show()

