"""Compare the Ansys stresses on the shaft with beam theory and draw the plot.

nodal_stress.csv was exported from the solved Ansys model (element corner nodes).
Run: python compare_with_beam_theory.py
"""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = Path(__file__).parent

# Loads and supports, as set in the Ansys model (N, mm)
FY, FZ = -1086.0, 2984.0      # radial and tangential force at the gear seat
ARM = 80.0                    # the force acts 80 mm from the shaft axis
XA, XG, XB, XC = 15.0, 135.0, 315.0, 360.0   # bearing A, gear, bearing B, coupling
F = np.hypot(FY, FZ)
T = FZ * ARM                  # torque between gear and coupling, N mm
RA = F * (XB - XG) / (XB - XA)
RB = F - RA

# Shaft steps: (start, end, diameter) in mm
STEPS = [(0, 45, 40), (45, 165, 45), (165, 180, 55), (180, 292, 45), (292, 332, 40), (332, 390, 35)]


def moment(x):
    x = np.asarray(x, float)
    m = RA * (x - XA) - F * np.clip(x - XG, 0, None)
    return np.where((x >= XA) & (x <= XB), m, 0.0)


def diameter(x):
    x = np.asarray(x, float)
    d = np.full(x.shape, np.nan)
    for a, b, dia in STEPS:
        d[(x >= a) & (x <= b)] = dia
    return d


def von_mises(x, cos=1.0):
    d = diameter(x)
    sigma = 32 * moment(x) / (np.pi * d**3) * cos
    tau = np.where((x >= XG) & (x <= XC), 16 * T / (np.pi * d**3), 0.0)
    return np.sqrt(sigma**2 + 3 * tau**2)


x, y, z, sx, svm = np.loadtxt(HERE / "nodal_stress.csv", delimiter=",", skiprows=1).T
r = np.hypot(y, z)

print(f"Resultant force {F:.0f} N, torque {T/1000:.1f} N m")
print(f"Reactions: A {RA:.1f} N, B {RB:.1f} N; bending moment at gear {moment(XG)/1000:.1f} N m")

# Smooth part between the collar and the right bearing seat, away from fillets
m = (x > 195) & (x < 280) & (r > 22.48)
cos = (y[m] * FY + z[m] * FZ) / (r[m] * F)
theory = von_mises(x[m], cos)
bend = 32 * moment(x[m]) / (np.pi * 45**3) * cos
slope = np.linalg.lstsq(np.c_[bend, np.ones(m.sum())], sx[m], rcond=None)[0][0]
print(f"x = 195 to 280 mm, {m.sum()} surface nodes: bending stress FEA/theory = {slope:.3f}, "
      f"average von Mises FEA/theory = {svm[m].sum()/theory.sum():.3f}, "
      f"mean error {np.abs(svm[m]-theory).mean():.1f} MPa")
i = svm.argmax()
nominal = np.sqrt(3) * 16 * T / (np.pi * 35**3)
print(f"Peak {svm[i]:.1f} MPa at x = {x[i]:.1f} mm; nominal there {nominal:.1f} MPa; ratio {svm[i]/nominal:.2f}")

# Highest surface stress in each 3 mm slice
edges = np.arange(0, 391, 3.0)
cx, cs = [], []
for a, b in zip(edges[:-1], edges[1:]):
    k = (x >= a) & (x < b) & (r > np.nanmin(diameter(np.array([a, b]))) / 2 - 0.3)
    if k.any():
        j = np.where(k)[0][svm[k].argmax()]
        cx.append(x[j]); cs.append(svm[j])

INK, MUTED, GRID, BLUE = "#1f1f1e", "#6b6a66", "#e4e3df", "#257de0"
plt.rcParams.update({"font.size": 11, "text.color": INK, "axes.labelcolor": MUTED,
                     "xtick.color": MUTED, "ytick.color": MUTED, "axes.edgecolor": GRID})
fig, ax = plt.subplots(figsize=(10, 4.8), dpi=150)
xs = np.linspace(0, 390, 3901)
ax.plot(xs, von_mises(xs), color=INK, lw=2, label="Beam theory, no stress concentration", zorder=2)
ax.scatter(cx, cs, s=34, color=BLUE, edgecolor="white", lw=0.8, zorder=3,
           label="Ansys, highest surface stress in each 3 mm slice")
ax.annotate(f"Coupling-side fillet\n{svm[i]:.1f} MPa", (x[i], svm[i]), xytext=(x[i] - 12, svm[i] + 1),
            ha="right", va="center", fontsize=10.5)
for pos, name in ((XA, "Bearing A"), (XG, "Gear load"), (XB, "Bearing B"), (XC, "Coupling")):
    ax.axvline(pos, color=GRID, lw=1, zorder=0)
    ax.text(pos, 90, name, ha="center", va="bottom", fontsize=10, color=MUTED)
ax.set(xlim=(0, 390), ylim=(0, 90), xlabel="Position along the shaft (mm)", ylabel="Von Mises stress (MPa)")
ax.grid(axis="y", color=GRID, lw=0.8); ax.set_axisbelow(True)
for side in ("top", "right", "left"):
    ax.spines[side].set_visible(False)
ax.tick_params(length=0)
ax.legend(loc="upper left", frameon=False, bbox_to_anchor=(0.0, 0.98))
fig.tight_layout()
fig.savefig(HERE / "stress_vs_beam_theory.png", facecolor="white")
