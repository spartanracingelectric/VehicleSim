"""scratch probe for the chassis: load transfer, slip clamp, wheel integration. not a test.
run: python -m examples.validate_chassis_loads
"""
import math
from copy import deepcopy

from Vehicle.Chassis.Configs.chassis1 import chassis1
from Vehicle.Chassis.ChassisConfig import ChassisConfig
from Vehicle.Tire.Configs.tire1 import tire1
from Functions.constants import G_MPS2


def hdr(s):
    print("\n" + "=" * 78)
    print(s)
    print("=" * 78)


hdr("chassis1 parameters as configured")
for k in ("wheelbase_m", "cg_height_m", "rear_weight_fraction", "track_front_m",
          "track_rear_m", "roll_stiffness_front_fraction", "wheel_inertia_kgm2",
          "min_slip_speed_mps", "drag_area_m2", "rolling_resistance_coeff"):
    print(f"  {k:<32} {getattr(chassis1, k)}")

MASS = 204.1 + 60.0  # rough SR18 car + pack
W = MASS * G_MPS2

hdr("1. LATERAL LOAD TRANSFER vs hand-derived moment balance")
# each wheel moves by phi * m * ay * h / t, so the left-right difference is twice that
c = deepcopy(chassis1)
c.acceleration_mps2 = 0.0
ay = 10.0
c.lateral_acceleration_mps2 = ay
c.update_tire_loads(W, MASS)
FL, FR, RL, RR = c.tire_load_N
phi = c.roll_stiffness_front_fraction
expected_front_delta = phi * MASS * ay * c.cg_height_m / c.track_front_m
print(f"  ay = {ay} m/s^2, phi = {phi}, h = {c.cg_height_m}, t_f = {c.track_front_m}")
print(f"  code:     FL={FL:8.2f}  FR={FR:8.2f}   half-difference = {(FR - FL) / 2:8.2f} N")
print(f"  textbook: expected per-wheel transfer                = {expected_front_delta:8.2f} N")
print(f"  ratio code/textbook = {((FR - FL) / 2) / expected_front_delta:.3f}   <-- should be 1.000")

# roll-moment closure check: do the four tire loads actually react m*ay*h?
moment_code = (FR - FL) * (c.track_front_m / 2) + (RR - RL) * (c.track_rear_m / 2)
print(f"\n  roll moment reacted by the four tire loads = {moment_code:9.2f} N*m")
print(f"  roll moment that must be reacted (m*ay*h)  = {MASS * ay * c.cg_height_m:9.2f} N*m")
print(f"  ratio = {moment_code / (MASS * ay * c.cg_height_m):.3f}   <-- should be 1.000")

hdr("2. INSIDE-WHEEL LIFT THRESHOLD (static rollover check)")
# classic threshold: ay/g = t / (2h)
print(f"  classic t/(2h) = {c.track_front_m / (2 * c.cg_height_m):.2f} g")
found = None
for i in range(1, 2000):
    ay = i * 0.05
    c2 = deepcopy(chassis1)
    c2.acceleration_mps2 = 0.0
    c2.lateral_acceleration_mps2 = ay
    c2.update_tire_loads(W, MASS)
    if c2.tire_load_N[0] <= 0.0:
        found = ay / G_MPS2
        break
print(f"  model lifts the inside front at  = {found:.2f} g")

hdr("3. LONGITUDINAL LOAD TRANSFER (for comparison - expected to be correct)")
c = deepcopy(chassis1)
c.lateral_acceleration_mps2 = 0.0
ax = 10.0
c.acceleration_mps2 = ax
c.update_tire_loads(W, MASS)
FL, FR, RL, RR = c.tire_load_N
expected = MASS * ax * c.cg_height_m / c.wheelbase_m        # total axle transfer
print(f"  ax = {ax} m/s^2")
print(f"  code front axle total = {W * (1 - c.rear_weight_fraction) - (FL + FR):8.2f} N")
print(f"  textbook m*ax*h/L     = {expected:8.2f} N")
print(f"  ratio = {(W * (1 - c.rear_weight_fraction) - (FL + FR)) / expected:.3f}  <-- should be 1.000")

hdr("4. YAW INERTIA the model assumes")
a = c.rear_weight_fraction * c.wheelbase_m
b = a - c.wheelbase_m
izz_model = MASS * (a ** 2 + b ** 2)
print(f"  model: m*(a^2 + b^2)        = {izz_model:7.1f} kg*m^2")
print(f"  common estimate m*a*|b|     = {MASS * a * abs(b):7.1f} kg*m^2")
print(f"  typical measured FSAE Izz   = ~90-130 kg*m^2 (see notes)")
print(f"  model is {izz_model / 110:.1f}x a typical measured value")

hdr("5. SLIP RATIO CLAMP - what the chassis lets the tire see")
print(f"  MAX_DRIVE_SLIP_RATIO = {__import__('Vehicle.Chassis.ChassisConfig', fromlist=['x']).MAX_DRIVE_SLIP_RATIO}")
print(f"  min_slip_speed_mps   = {chassis1.min_slip_speed_mps}")
print("  -> a launch from rest with the wheels spinning can never present a slip")
print("     ratio above that clamp to the tire model.")
print("\n  wheel surface speed needed to reach a given slip ratio at v = 1 m/s:")
for k in (0.1, 0.5, 0.99, 2.0, 5.0):
    print(f"    slip {k:<5} -> wheel speed {(k * 1.0 + 1.0) / 0.2032:7.2f} rad/s "
          f"({(k * 1.0 + 1.0):.2f} m/s at the contact patch)")

hdr("6. WHEEL INTEGRATION: explicit (vd-integration) stability at low speed")
# explicit euler on the wheel is only stable if dt * r^2 * Cx / (ref_speed * J) < 2
r = 0.2032
Cx = 25.691 * 500.0          # ~500 N on a wheel
J = chassis1.wheel_inertia_kgm2 + 0.0
for dt in (5e-6, 3.85e-5, 1e-4):
    for ref in (1.0, 5.0):
        g = dt * r * r * Cx / (ref * J)
        print(f"  dt={dt:<9.2e} ref_speed={ref:<4} gain = {g:7.3f}  "
              f"{'STABLE' if g < 2 else 'UNSTABLE (rings/diverges)'}")
print(f"  (wheel_inertia_kgm2 = {J}, Cx at 500 N = {Cx:.0f} N/slip)")
