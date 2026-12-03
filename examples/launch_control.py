"""launch control study: how much drive force can we put down without spinning the tires.
run: python -m examples.launch_control [--quick] [--save out.png]
"""
import argparse
from copy import deepcopy

import numpy as np

from Vehicle.MainConfigs.SR18 import create_sr18
from Vehicle.Simulation.launch import (
    bestTarget, runLaunch, sweepTargetSlip, uncontrolledLaunch,
)
from Vehicle.Tire.BurckhardtR20TireConfig import BurckhardtR20TireConfig
from Vehicle.Tire.Configs.tire1 import tire1
from Vehicle.Tire.Configs.tire_r20 import tire_r20
from Vehicle.Tire.Configs.tire_r20_burckhardt import tire_r20_burckhardt
from Vehicle.VCU.LaunchControlConfig import LaunchControlConfig

FZ_N = 667.0                 # roughly one corner of SR18 at rest
FAST_MOTOR_DT_S = 3.846153846153846e-05
RUN_TIME_S = 4.0
DISTANCE_M = 75.0


def car_with(tire):
    car = create_sr18()
    car.tire = deepcopy(tire)
    return car


def make_controller(target):
    # engage/release default to 1.5x and 0.5x the target, so every target in the sweep is valid
    return LaunchControlConfig(target_slip_ratio=target)


def plot_mu_slip(axis):
    # panel 1: which tire models even have a peak worth aiming at
    slips = np.linspace(0.0, 0.8, 400)
    for label, tire in (("dugoff (tire1)", tire1),
                        ("pacejka_r20", tire_r20),
                        ("pacejka_r20 + burckhardt", tire_r20_burckhardt)):
        tire = deepcopy(tire)
        forces = [abs(tire.calculateForces(FZ_N, float(s), 0.0)[0]) for s in slips]
        axis.plot(slips, np.array(forces) / FZ_N, label=label)

    aligned = BurckhardtR20TireConfig(psi=12.0, track_grip_scale=0.6, align_peak_slip=True)
    axis.plot(slips, np.array(aligned.getLongitudinalCurve_N(FZ_N, slips)) / FZ_N,
              "--", label="burckhardt, peak-aligned")

    best = deepcopy(tire_r20_burckhardt).getOptimalSlipRatio(FZ_N)
    axis.axvline(best, color="grey", linestyle=":", linewidth=1)
    axis.annotate(f"optimum {best:.3f}", (best, 0.25), fontsize=8,
                  xytext=(best + 0.04, 0.2), color="grey")
    axis.set(xlabel="slip ratio", ylabel=f"mu = Fx / Fz  (Fz = {FZ_N:.0f} N)",
             title="1. Longitudinal mu-slip curve")
    axis.grid(True, alpha=0.3)
    axis.legend(fontsize=7)


def plot_sweep(axis, rows):
    # panel 2: which target slip is fastest
    targets = [r.target_slip_ratio for r in rows]
    forces = [r.mean_drive_force_N for r in rows]
    axis.plot(targets, forces, "o-", color="tab:blue", label="mean drive force")
    axis.set(xlabel="target slip ratio", ylabel="mean drive force (N)",
             title=f"2. Target slip sweep ({DISTANCE_M:.0f} m run)")
    axis.grid(True, alpha=0.3)

    times = [(r.target_slip_ratio, r.time_to_distance_s) for r in rows if r.time_to_distance_s]
    if times:
        twin = axis.twinx()
        twin.plot([t[0] for t in times], [t[1] for t in times], "s--",
                  color="tab:red", label=f"{DISTANCE_M:.0f} m time")
        twin.set_ylabel(f"{DISTANCE_M:.0f} m time (s)", color="tab:red")
        twin.tick_params(axis="y", labelcolor="tab:red")

    best = bestTarget(rows, key="mean_drive_force_N")
    if best:
        axis.axvline(best.target_slip_ratio, color="grey", linestyle=":", linewidth=1)
    axis.legend(fontsize=7, loc="lower left")


def plot_slip_trace(axis, baseline, controlled):
    # panel 3: wheel slip over time
    axis.plot(baseline.time_s, baseline.mean_slip, label="no launch control", color="tab:red")
    axis.plot(controlled.time_s, controlled.mean_slip, label="launch control", color="tab:green")
    axis.axhline(controlled.target_slip_ratio, color="grey", linestyle=":", linewidth=1)
    axis.annotate(f"target {controlled.target_slip_ratio:.3f}",
                  (controlled.time_s[-1] * 0.55, controlled.target_slip_ratio + 0.02),
                  fontsize=8, color="grey")
    axis.set(xlabel="time (s)", ylabel="mean slip ratio", title="3. Wheel slip")
    axis.grid(True, alpha=0.3)
    axis.legend(fontsize=8)


def plot_force_and_speed(axis, baseline, controlled):
    # panel 4: drive force and speed over time
    axis.plot(baseline.time_s, baseline.total_force_x_N, color="tab:red", alpha=0.8,
              label="drive force, no LC")
    axis.plot(controlled.time_s, controlled.total_force_x_N, color="tab:green", alpha=0.8,
              label="drive force, LC")
    axis.set(xlabel="time (s)", ylabel="total drive force (N)", title="4. Drive force and speed")
    axis.grid(True, alpha=0.3)

    twin = axis.twinx()
    twin.plot(baseline.time_s, baseline.speed_mps * 3.6, "--", color="tab:red", alpha=0.5)
    twin.plot(controlled.time_s, controlled.speed_mps * 3.6, "--", color="tab:green", alpha=0.5)
    twin.set_ylabel("speed (km/h, dashed)")
    axis.legend(fontsize=7, loc="lower right")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--quick", action="store_true", help="coarser sweep, much faster")
    parser.add_argument("--save", metavar="PATH", help="write the figure here instead of showing it")
    args = parser.parse_args()

    import matplotlib
    if args.save:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    tire = tire_r20_burckhardt     # the only model with a real optimum, see panel 1
    targets = ([0.05, 0.105, 0.2, 0.4] if args.quick
               else [0.04, 0.06, 0.08, 0.105, 0.13, 0.16, 0.20, 0.28, 0.40, 0.55])

    print(f"tire model: {tire.model_name}  (surface {tire.surface}, psi {tire.psi}, "
          f"track_grip_scale {tire.track_grip_scale})")
    print(f"tire's own optimal slip at Fz = {FZ_N:.0f} N: "
          f"{deepcopy(tire).getOptimalSlipRatio(FZ_N):.4f}")

    print("\nbaseline: full pedal, no launch control ...")
    baseline = uncontrolledLaunch(vehicle=car_with(tire), run_time_s=RUN_TIME_S,
                                  stop_at_distance_m=DISTANCE_M, motor_dt_s=FAST_MOTOR_DT_S)

    print(f"sweeping {len(targets)} target slip ratios ...")
    rows = sweepTargetSlip(targets, vehicle=car_with(tire), controller_factory=make_controller,
                           run_time_s=RUN_TIME_S, stop_at_distance_m=DISTANCE_M)

    best = bestTarget(rows, key="mean_drive_force_N")
    controlled = runLaunch(vehicle=car_with(tire), launch_control=make_controller(best.target_slip_ratio),
                           run_time_s=RUN_TIME_S, stop_at_distance_m=DISTANCE_M,
                           motor_dt_s=FAST_MOTOR_DT_S)

    print("\n  target   mean Fx (N)   peak Fx (N)   75 m (s)   0-100 km/h (s)")
    print("  ------   -----------   -----------   --------   --------------")
    for row in rows:
        mark = " <-- best" if row is best else ""
        time_75 = f"{row.time_to_distance_s:8.3f}" if row.time_to_distance_s else "     n/a"
        time_100 = f"{row.time_to_100kph_s:14.3f}" if row.time_to_100kph_s else "           n/a"
        print(f"  {row.target_slip_ratio:6.3f}   {row.mean_drive_force_N:11.0f}   "
              f"{row.peak_drive_force_N:11.0f}   {time_75}   {time_100}{mark}")

    base_75 = f"{baseline.time_to_distance_s:.3f} s" if baseline.time_to_distance_s else f"not reached in {RUN_TIME_S} s"
    print(f"\n  no launch control: mean Fx {baseline.mean_drive_force_N:.0f} N, "
          f"75 m {base_75}, peak slip {baseline.mean_slip.max():.2f}")
    print(f"  best ({best.target_slip_ratio:.3f}):      mean Fx {best.mean_drive_force_N:.0f} N  "
          f"(+{100 * (best.mean_drive_force_N / baseline.mean_drive_force_N - 1):.0f}%)")

    figure, axes = plt.subplots(2, 2, figsize=(13, 9))
    plot_mu_slip(axes[0][0])
    plot_sweep(axes[0][1], rows)
    plot_slip_trace(axes[1][0], baseline, controlled)
    plot_force_and_speed(axes[1][1], baseline, controlled)
    figure.suptitle("SR18 launch control - maximising drive force without spinning", fontsize=13)
    figure.tight_layout()

    if args.save:
        figure.savefig(args.save, dpi=120)
        print(f"\nwrote {args.save}")
    else:
        plt.show()


if __name__ == "__main__":
    main()
