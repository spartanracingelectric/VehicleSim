# closed-loop launch runs (scenario.py is open loop, launch control needs slip feedback)
# runLaunch = one run, sweepTargetSlip = same run at each target slip, uncontrolledLaunch = baseline
from copy import deepcopy
from types import SimpleNamespace

import numpy as np

from Vehicle.MainConfigs.SR18 import create_sr18
from Vehicle.VCU.LaunchControlConfig import LaunchControlConfig

FL, FR, RL, RR = 0, 1, 2, 3


def runLaunch(vehicle=None, launch_control=None, run_time_s=5.0, stop_at_distance_m=75.0,
              pedal_percent=100.0, motor_dt_s=5e-6, record_every_s=0.002,
              stop_at_speed_mps=None):
    # one standing start. launch_control=None is the baseline
    # motor_dt_s = one substep per inverter period is ~8x faster and barely changes the result
    vehicle = deepcopy(vehicle) if vehicle is not None else create_sr18()
    control_period_s = vehicle.getControlPeriod_s()
    full_pedal_A = vehicle.vcu.max_current_request_A
    driver_request_A = pedal_percent / 100.0 * full_pedal_A

    controller = deepcopy(launch_control) if launch_control is not None else None
    if controller is not None:
        controller.reset()

    record_every = max(1, round(record_every_s / control_period_s))
    log = []
    ticks = round(run_time_s / control_period_s)

    for tick in range(ticks):
        time_s = tick * control_period_s
        chassis = vehicle.chassis
        slips = chassis.getSlipRatios()

        if controller is not None:
            commands_A = controller.update(slips, driver_request_A, chassis.speed_mps, control_period_s)
        else:
            commands_A = [driver_request_A] * vehicle.num_motors

        vehicle.update(current_request_A=commands_A, dt_s=motor_dt_s)

        finished = (chassis.getDistance_m() >= stop_at_distance_m
                    or (stop_at_speed_mps is not None and chassis.speed_mps >= stop_at_speed_mps))
        if tick % record_every == 0 or finished:
            log.append(_readCar(vehicle, time_s, commands_A, controller))
        if finished:
            break

    result = SimpleNamespace(**{name: np.array([row[name] for row in log]) for name in log[0]})
    result.control_period_s = control_period_s
    result.tire_model = vehicle.tire.model_name
    result.finished_distance_m = vehicle.chassis.getDistance_m()
    result.end_time_s = result.time_s[-1]
    result.target_slip_ratio = controller.target_slip_ratio if controller is not None else None
    result.launch_control = controller is not None
    result.ever_engaged = bool(controller.ever_engaged) if controller is not None else False
    result.time_to_distance_s = _timeToDistance(result, stop_at_distance_m)
    result.time_to_100kph_s = _timeToSpeed(result, 100.0 / 3.6)
    result.time_to_60kph_s = _timeToSpeed(result, 60.0 / 3.6)
    result.mean_drive_force_N = float(np.mean(result.total_force_x_N))
    result.peak_drive_force_N = float(np.max(result.total_force_x_N))
    return result


def _readCar(vehicle, time_s, commands_A, controller):
    chassis = vehicle.chassis
    forces_x = list(chassis.tire_force_x_N)
    return {
        "time_s": time_s,
        "speed_mps": chassis.speed_mps,
        "distance_m": chassis.getDistance_m(),
        "acceleration_mps2": chassis.acceleration_mps2,
        "slip_fl": chassis.slip_ratio[FL], "slip_fr": chassis.slip_ratio[FR],
        "slip_rl": chassis.slip_ratio[RL], "slip_rr": chassis.slip_ratio[RR],
        "mean_slip": sum(chassis.slip_ratio) / 4.0,
        "load_fl": chassis.tire_load_N[FL], "load_rr": chassis.tire_load_N[RR],
        "force_x_fl": forces_x[FL], "force_x_rr": forces_x[RR],
        "total_force_x_N": sum(forces_x),
        "command_fl_A": commands_A[FL], "command_rr_A": commands_A[RR],
        "mean_command_A": sum(commands_A) / len(commands_A),
        "torque_fl_Nm": vehicle.torque_feedback_Nm[FL],
        "engaged": float(controller.isEngaged()) if controller is not None else 0.0,
        "pack_current_A": vehicle.battery.current_A,
        "soc": vehicle.battery.soc,
    }


def _timeToDistance(result, distance_m):
    hit = np.nonzero(result.distance_m >= distance_m)[0]
    return float(result.time_s[hit[0]]) if hit.size else None


def _timeToSpeed(result, speed_mps):
    hit = np.nonzero(result.speed_mps >= speed_mps)[0]
    return float(result.time_s[hit[0]]) if hit.size else None


def uncontrolledLaunch(vehicle=None, **kwargs):
    # full pedal, no launch control
    return runLaunch(vehicle=vehicle, launch_control=None, **kwargs)


def sweepTargetSlip(targets, vehicle=None, controller_factory=None, motor_dt_s=None,
                    run_time_s=5.0, stop_at_distance_m=75.0, **kwargs):
    # same launch at each target slip, one row per target
    if controller_factory is None:
        def controller_factory(target):
            return LaunchControlConfig(target_slip_ratio=target)
    # one substep per inverter period, for speed
    motor_dt_s = motor_dt_s if motor_dt_s is not None else 3.846153846153846e-05

    rows = []
    for target in targets:
        result = runLaunch(vehicle=vehicle, launch_control=controller_factory(target),
                           motor_dt_s=motor_dt_s, run_time_s=run_time_s,
                           stop_at_distance_m=stop_at_distance_m, **kwargs)
        rows.append(SimpleNamespace(
            target_slip_ratio=target,
            time_to_distance_s=result.time_to_distance_s,
            time_to_60kph_s=result.time_to_60kph_s,
            time_to_100kph_s=result.time_to_100kph_s,
            mean_drive_force_N=result.mean_drive_force_N,
            peak_drive_force_N=result.peak_drive_force_N,
            final_speed_mps=float(result.speed_mps[-1]),
            distance_m=result.finished_distance_m,
            ever_engaged=result.ever_engaged,
            result=result,
        ))
    return rows


def bestTarget(rows, key="time_to_distance_s"):
    # lowest time, or highest force for a force key
    scored = [r for r in rows if getattr(r, key) is not None]
    if not scored:
        return None
    if "force" in key:
        return max(scored, key=lambda r: getattr(r, key))
    return min(scored, key=lambda r: getattr(r, key))


def tireOptimalSlip(tire, fz_N):
    # the tire's own best slip, only burckhardt has one (others return None)
    if hasattr(tire, "getOptimalSlipRatio"):
        return tire.getOptimalSlipRatio(fz_N)
    return None
