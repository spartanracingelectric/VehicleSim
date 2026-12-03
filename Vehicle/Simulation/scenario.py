import numpy as np
from copy import deepcopy
from dataclasses import dataclass, field
from types import SimpleNamespace
from typing import Callable

# One straight-line run of the car: who's driving (pedal over time), how the car starts, when it stops,
# and what has to be true afterwards. runScenario does the loop so a test only has to say what's different.

@dataclass
class Scenario:
    name: str
    pedal: Callable[[float], float]                 # time (s) -> pedal %, see Vehicle/Simulation/pedals.py
    checks: list = field(default_factory=list)      # rules for the result, see Vehicle/Simulation/validation.py
    run_time_s: float = 5.0                         # stops here at the latest
    stop_at_distance_m: float = None                # or as soon as the car has gone this far
    stop_when: Callable = None                      # or as soon as stop_when(vehicle) is True, e.g. stopWhenBmsShutsDown
    start_soc: float = None                         # None = whatever the car's config starts at
    start_temp_C: float = None
    start_speed_kph: float = 0.0
    record_every_s: float = None                    # None = log every tick (100 us), long runs can log less often
    vehicle: object = None                          # None = a new SR18 (create_sr18())
    brake: Callable[[float], float] = None          # time (s) -> brake pedal % (BPS), same shapes as pedal, None = no brakes
    steering: Callable[[float], float] = None      # time (s) -> steering angle (rad), None = straight

def stopWhenBmsShutsDown(vehicle):
    return vehicle.bms.isShutdown()

def runScenario(scenario):
    vehicle = startCar(scenario)
    control_period_s = vehicle.control_period_s
    record_every = 1 if scenario.record_every_s is None else max(1, round(scenario.record_every_s / control_period_s))

    # one pass = one inverter switching period (100 us): the driver's pedal goes into the car
    log = []
    for tick in range(round(scenario.run_time_s / control_period_s)):
        time_s = tick * control_period_s
        apps_percent = scenario.pedal(time_s)
        bps_percent = scenario.brake(time_s) if scenario.brake is not None else 0.0
        steering_angle_rad = scenario.steering(time_s) if scenario.steering is not None else 0.0
        vehicle.step(dt_s=control_period_s, apps_percent=apps_percent, bps_percent=bps_percent,
                     steering_angle_rad=steering_angle_rad)

        finished = isFinished(scenario, vehicle)
        if tick % record_every == 0 or finished:
            log.append(readCar(vehicle, tick, time_s, apps_percent, bps_percent))
        if finished:
            break

    # every reading becomes an array over the run: result.speed_mps[i] is the speed at result.time_s[i]
    result = SimpleNamespace(**{name: np.array([row[name] for row in log]) for name in log[0]})

    # numbers about the run and the car that the checks and plots need
    result.scenario_name = scenario.name
    result.control_period_s = control_period_s
    result.record_every = record_every
    result.end_time_s = result.time_s[-1] + control_period_s
    result.num_motors = vehicle.motor_count
    result.peak_torque_Nm = vehicle.motors[0].peak_torque_Nm    # all 4 are the same motor
    result.current_limit_A = max(max(i.current_max_A, -i.current_min_A) for i in vehicle.inverters)
    result.max_current_request_A = vehicle.vcu.max_current_request_A
    result.vcu_loop_period_s = vehicle.vcu.loop_period_s
    result.bms_sample_period_s = vehicle.bms.sample_period_s
    result.energy_used_kWh = vehicle.battery.discharged_energy_kWh - vehicle.battery.charged_energy_kWh
    result.bms_faults = bmsFaults(vehicle.bms)
    result.tire_model = vehicle.chassis.tire.model_name    # "dugoff", "magic_formula" or "pacejka_r20"
    return result

# a fresh copy of the car (so runs can't change each other), started the way the scenario says
def startCar(scenario):
    from Vehicle.VehicleConfigs.SR18 import create_sr18
    vehicle = deepcopy(scenario.vehicle) if scenario.vehicle is not None else create_sr18()
    vehicle.battery.save_history = False    # the scenario keeps its own log
    if scenario.start_soc is not None or scenario.start_temp_C is not None:
        vehicle.battery.reset(initial_soc=scenario.start_soc, initial_temp_C=scenario.start_temp_C)
    vehicle.chassis.reset(speed_mps=scenario.start_speed_kph / 3.6)
    return vehicle

def isFinished(scenario, vehicle):
    if scenario.stop_at_distance_m is not None and vehicle.chassis.distance_m >= scenario.stop_at_distance_m:
        return True
    return scenario.stop_when is not None and scenario.stop_when(vehicle)

# everything logged on one tick
def readCar(vehicle, tick, time_s, apps_percent, bps_percent=0.0):
    return {
        "tick": tick,
        "time_s": time_s,
        "apps_percent": float(apps_percent),
        "bps_percent": float(bps_percent),
        "front_brake_pressure_Pa": vehicle.brake.getFrontPressure_Pa(),
        "rear_brake_pressure_Pa": vehicle.brake.getRearPressure_Pa(),
        # each axle's two wheels, averaged
        "front_slip_ratio": float(np.mean(vehicle.chassis.slip_ratios[:2])),
        "rear_slip_ratio": float(np.mean(vehicle.chassis.slip_ratios[2:])),
        "slip_ratios": list(vehicle.chassis.slip_ratios),
        "current_request_A": vehicle.vcu.getCurrentRequest_A(),
        "motor_current_A": max(float(np.hypot(m.d_current_A, m.q_current_A)) for m in vehicle.motors),
        # per motor, averaged over the 4 (they all get the same request for now)
        "torque_command_Nm": float(np.mean([inverter.torque_command_Nm for inverter in vehicle.inverters])),
        "torque_feedback_Nm": float(np.mean([motor.torque_Nm for motor in vehicle.motors])),
        "speed_mps": vehicle.chassis.speed_mps,
        "distance_m": vehicle.chassis.distance_m,
        # the four motors' average, each turning gear_ratio times faster than its wheel
        "motor_rpm": float(np.mean(vehicle.chassis.wheel_speeds_radps)) * vehicle.gear_ratio * 60 / (2 * np.pi),
        "pack_power_W": vehicle.battery.terminal_power_W,
        "pack_current_A": vehicle.battery.current_A,
        "pack_voltage_V": vehicle.battery.terminal_voltage_V,
        "min_cell_voltage_mV": vehicle.bms.min_voltage_mV,
        "soc": vehicle.battery.soc,
        "pack_temp_C": vehicle.battery.temp_C,
        "motor_temp_C": max(m.thermal.temp_C for m in vehicle.motors),
        "motor_temperatures_C": [m.thermal.temp_C for m in vehicle.motors],
        "motor_currents_A": [float(m.q_current_A) for m in vehicle.motors],
        "motor_torques_Nm": [motor.torque_Nm for motor in vehicle.motors],
        "inverter_dc_currents_A": [inverter.dc_current_A for inverter in vehicle.inverters],
        "current_commands_A": list(vehicle.current_commands_A),
        "bms_power_kW": vehicle.bms.power_kW,
        "power_threshold_kW": vehicle.bms.max_power_threshold_kW,
        "overpower": vehicle.bms.has_overpower_fault(),
        "shutdown": vehicle.bms.isShutdown(),
        "voltage_saturated": any(inverter.is_voltage_saturated for inverter in vehicle.inverters),
        "traction_limited": vehicle.chassis.is_traction_limited,
        "steering_angle_rad": float(np.mean(vehicle.chassis.steer_angles_rad[:2])),    # front road wheels' average
        "lateral_velocity_mps": vehicle.chassis.lateral_speed_mps,
        "yaw_rate_radps": vehicle.chassis.yaw_rate_radps,
        "heading_rad": vehicle.chassis.heading_rad,
        "x_m": vehicle.chassis.x_m,
        "y_m": vehicle.chassis.y_m,
    }

# which faults are active at the end, for the summary
def bmsFaults(bms):
    faults = {
        "undervoltage": bms.has_undervoltage_fault(),
        "overvoltage": bms.has_overvoltage_fault(),
        "overtemperature": bms.has_overtemperature_fault(),
        "undertemperature": bms.has_undertemperature_fault(),
    }
    return [name for name, active in faults.items() if active]

# pedal and torque, speed and motor rpm, pack power vs the 80 kW flag, pack voltage and current
# save_path=None opens a window, otherwise saves a png there
def plotScenario(result, save_path=None):
    from Data.plot import plotAcceleration
    plotAcceleration(
        result.time_s,
        result.apps_percent,
        result.current_request_A,
        result.torque_feedback_Nm,
        result.speed_mps * 3.6,
        result.motor_rpm,
        result.pack_power_W / 1000,
        result.power_threshold_kW,
        result.overpower,
        result.pack_voltage_V,
        result.pack_current_A,
        result.scenario_name,
        save_path,
    )

# one line about how a run went
def summarize(result):
    text = (f"{result.scenario_name}: {result.end_time_s:.2f} s, {result.speed_mps[-1] * 3.6:.0f} km/h, "
            f"{result.distance_m[-1]:.1f} m, peak {np.max(result.pack_power_W) / 1000:.1f} kW, "
            f"used {result.energy_used_kWh:.3f} kWh, SOC {result.soc[0]:.1%} -> {result.soc[-1]:.1%}, "
            f"pack {result.pack_temp_C[-1]:.1f} C, motor {result.motor_temp_C[-1]:.1f} C, "
            f"{result.tire_model} tires")
    if result.overpower.any():
        text += f", overpower from {result.time_s[np.argmax(result.overpower)]:.2f} s"
    if result.shutdown.any():
        reason = ", ".join(result.bms_faults) or "latched earlier"
        text += f", bms shutdown at {result.time_s[np.argmax(result.shutdown)]:.2f} s ({reason})"
    return text
