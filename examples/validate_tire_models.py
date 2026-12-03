"""scratch probe: checks the tire models against textbook formulas and the burckhardt slide table. not a test.
run: python -m examples.validate_tire_models
"""
import math
import numpy as np

from Vehicle.Tire.Configs.tire1 import tire1
from Vehicle.Tire.Configs.tire1_mf import tire1_mf
from Vehicle.Tire.Configs.tire_r20 import tire_r20
from Vehicle.Tire.TireConfig import TireConfig
from Vehicle.Tire.MagicFormulaTireConfig import MagicFormulaTireConfig
from Vehicle.Tire.PacejkaR20TireConfig import PacejkaR20TireConfig

FZ = 667.0


def hdr(s):
    print("\n" + "=" * 78)
    print(s)
    print("=" * 78)


hdr("1. DUGOFF vs closed-form Rajamani (Vehicle Dynamics & Control, ch.13)")


def dugoff_reference(Cx, Cy, mu, Fz, k, alpha):
    # textbook dugoff, written out separately from the repo version
    lin_x = Cx * k
    lin_y = Cy * math.tan(alpha)
    mag = math.hypot(lin_x, lin_y)
    if mag == 0:
        return 0.0, 0.0
    lam = mu * Fz * (1 + k) / (2 * mag)
    f = lam * (2 - lam) if lam < 1 else 1.0
    return lin_x / (1 + k) * f, lin_y / (1 + k) * f


worst = 0.0
for k in (-0.9, -0.5, -0.2, -0.05, 0.0, 0.05, 0.2, 0.5, 0.9, 2.0):
    for a_deg in (-10, -3, 0, 3, 10):
        a = math.radians(a_deg)
        t = TireConfig(radius_m=0.2032, longitudinal_stiffness_per_load=25.691,
                       lateral_stiffness_per_load=33.959, tireroadfriction=1.5)
        fx, fy = t.calculateForces(FZ, k, a)
        rx, ry = dugoff_reference(25.691 * FZ, 33.959 * FZ, 1.5, FZ, k, a)
        worst = max(worst, abs(fx - rx), abs(fy - ry))
print(f"max |repo - textbook| over the k/alpha grid: {worst:.3e} N   -> {'MATCH' if worst < 1e-9 else 'MISMATCH'}")

# dugoff should never go past mu*Fz
over = 0.0
for k in np.linspace(-1, 3, 200):
    for a in np.radians(np.linspace(-25, 25, 100)):
        t = TireConfig(radius_m=0.2032, longitudinal_stiffness_per_load=25.691,
                       lateral_stiffness_per_load=33.959, tireroadfriction=1.5)
        fx, fy = t.calculateForces(FZ, float(k), float(a))
        over = max(over, math.hypot(fx, fy) / (1.5 * FZ))
print(f"max |F| / (mu*Fz) over the whole grid: {over:.4f}  (must be <= 1.0)")

# locked wheel continuity
t = TireConfig(radius_m=0.2032, longitudinal_stiffness_per_load=25.691,
               lateral_stiffness_per_load=33.959, tireroadfriction=1.5)
print("locked-wheel continuity (k -> -1), Fx should approach -mu*Fz = %.1f N:" % (-1.5 * FZ))
for k in (-0.99, -0.999, -0.9999, -1.0):
    t2 = TireConfig(radius_m=0.2032, longitudinal_stiffness_per_load=25.691,
                    lateral_stiffness_per_load=33.959, tireroadfriction=1.5)
    fx, fy = t2.calculateForces(FZ, k, 0.0)
    print(f"   k={k:<9} Fx={fx:9.2f} N")

hdr("2. MagicFormulaTireConfig vs closed-form Pacejka pure slip")


def mf_reference(mu, Fz, stiff_per_load, C, E, slip):
    D = mu * Fz
    B = stiff_per_load / (C * mu)
    x = B * slip
    return D * math.sin(C * math.atan(x - E * (x - math.atan(x))))


worst = 0.0
for k in (-0.3, -0.1, -0.02, 0.02, 0.1, 0.3):
    fx, fy = tire1_mf.calculateForces(FZ, k, 0.0)
    ref = mf_reference(1.5, FZ, 25.691, 1.5, 0.0, k)
    worst = max(worst, abs(fx - ref))
for a_deg in (-12, -5, -1, 1, 5, 12):
    a = math.radians(a_deg)
    fx, fy = tire1_mf.calculateForces(FZ, 0.0, a)
    ref = mf_reference(1.5, FZ, 33.959, 1.3, 0.0, a)
    worst = max(worst, abs(fy - ref))
print(f"pure-slip max |repo - closed form|: {worst:.3e} N -> {'MATCH' if worst < 1e-6 else 'MISMATCH'}")

print(f"peak slip ratio  = {tire1_mf.peak_slip_ratio:.4f}   (literature: ~0.08-0.15 for a slick)")
print(f"peak slip angle  = {math.degrees(tire1_mf.peak_slip_angle):.2f} deg (literature: ~6-10 deg for a slick)")

# B*C*D should give back the slip stiffness we asked for
B = tire1_mf.getB(25.691, 1.5)
print(f"B*C*D / Fz = {B * 1.5 * 1.5:.4f}  (should equal long_stiff_per_load = 25.691)")
B = tire1_mf.getB(33.959, 1.3)
print(f"B*C*D / Fz = {B * 1.3 * 1.5:.4f}  (should equal lat_stiff_per_load  = 33.959)")

# combined slip: friction circle at rho = 1
print("\ncombined-slip friction circle (|F| / mu*Fz at rho = 1, should all be 1.000):")
for frac in (0.0, 0.25, 0.5, 0.75, 1.0):
    k = tire1_mf.peak_slip_ratio * frac
    a = tire1_mf.peak_slip_angle * math.sqrt(max(0.0, 1 - frac ** 2))
    fx, fy = tire1_mf.calculateForces(FZ, k, a)
    print(f"   kn={frac:.2f}  |F|/(mu*Fz) = {math.hypot(fx, fy) / (1.5 * FZ):.4f}")

hdr("3. PacejkaR20TireConfig - peak mu and peak slip vs load / pressure / scale")

print(f"config in use: Vehicle/Tire/Configs/tire_r20.py -> psi={tire_r20.psi}, "
      f"track_grip_scale={tire_r20.track_grip_scale} (class default is {PacejkaR20TireConfig.TRACK_GRIP_SCALE})")


def peak_slip_of(tire, fz, lateral=False):
    # brute force search for the slip where |F| peaks
    if lateral:
        xs = np.linspace(0, math.radians(30), 4000)
        fs = [abs(tire.calculateForces(fz, 0.0, float(a))[1]) for a in xs]
    else:
        xs = np.linspace(0, 1.0, 4000)
        fs = [abs(tire.calculateForces(fz, float(k), 0.0)[0]) for k in xs]
    i = int(np.argmax(fs))
    return float(xs[i]), float(fs[i])


print("\n  scale   Fz(N)  peak_kappa  mu_x    peak_alpha  mu_y")
for scale in (0.6, 0.65, 1.0):
    for fz in (400.0, 667.0, 900.0):
        t = PacejkaR20TireConfig(psi=12.0, track_grip_scale=scale)
        pk, fx = peak_slip_of(t, fz)
        pa, fy = peak_slip_of(t, fz, lateral=True)
        print(f"  {scale:<6} {fz:<6.0f} {pk:<11.4f} {fx / fz:<7.3f} "
              f"{math.degrees(pa):<11.2f} {fy / fz:.3f}")

print("\n  psi sweep at Fz=667, scale=0.65:")
print("  psi   peak_kappa  mu_x    peak_alpha  mu_y")
for psi in (8.0, 10.0, 12.0, 14.0):
    t = PacejkaR20TireConfig(psi=psi, track_grip_scale=0.65)
    pk, fx = peak_slip_of(t, 667.0)
    pa, fy = peak_slip_of(t, 667.0, lateral=True)
    print(f"  {psi:<5} {pk:<11.4f} {fx / 667:<7.3f} {math.degrees(pa):<11.2f} {fy / 667:.3f}")

# is the curve held flat past the peak?
t = PacejkaR20TireConfig(psi=12.0, track_grip_scale=0.6)
print("\n  Fx vs kappa past the peak (Fz=667, the 'plateau' the comments describe):")
for k in (0.05, 0.07, 0.1, 0.15, 0.2, 0.3, 0.5, 1.0):
    print(f"   kappa={k:<5} Fx={t.calculateForces(667.0, k, 0.0)[0]:8.1f} N")

hdr("4. BURCKHARDT - reproduce Long Nguyen's slide table exactly")

SURFACES = {"dry_asphalt": (1.2801, 23.99, 0.52), "dry_concrete": (1.1973, 25.168, 0.5373)}


def bmu(s, c1, c2, c3):
    return c1 * (1 - math.exp(-c2 * s)) - c3 * s


for name, (c1, c2, c3) in SURFACES.items():
    s_peak = math.log(c1 * c2 / c3) / c2
    print(f"{name}: peak slip = {s_peak:.5f}, peak mu = {bmu(s_peak, c1, c2, c3):.4f}")

print("\nSlip ratio   Asphalt (% of peak force)   Concrete (% of peak force)")
print("---------    -------------------------   --------------------------")
for s in (0.105, 0.14, 0.2, 0.3, 0.5, 0.75, 1.0, 5.0):
    row = []
    for name, (c1, c2, c3) in SURFACES.items():
        s_peak = math.log(c1 * c2 / c3) / c2
        peak = bmu(s_peak, c1, c2, c3)
        sc = min(abs(s), 1.0)
        row.append(100.0 if sc <= s_peak else 100 * bmu(sc, c1, c2, c3) / peak)
    print(f"{s:<12} {row[0]:>25.1f}   {row[1]:>26.1f}")

hdr("5. CROSS-MODEL: peak longitudinal mu at Fz=667 N")
for label, t in (("dugoff tire1", tire1), ("magic formula tire1_mf", tire1_mf), ("pacejka_r20 tire_r20", tire_r20)):
    ks = np.linspace(0, 1.0, 3000)
    fs = [abs(t.calculateForces(FZ, float(k), 0.0)[0]) for k in ks]
    i = int(np.argmax(fs))
    print(f"  {label:<24} mu_x = {fs[i] / FZ:.3f} at kappa = {ks[i]:.4f}")
