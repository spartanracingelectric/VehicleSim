from types import SimpleNamespace
from copy import deepcopy

import numpy as np

from Vehicle.Battery.Configs.sr17 import sr17
from Vehicle.Inverter.Configs.vescSrInverter import vesc_sr_inverter
from Vehicle.Motor.Configs.amkDd5 import amk_dd5

# motor on a dyno (speed held fixed) driven through the VESC inverter, one control period at a time:
# motor runs on last period's phase voltages -> inverter samples its currents, turns its power into dc current,
# and sets the voltages for the next period -> battery. every channel is the average over one period

_MOTOR = amk_dd5()

# current steps at a fixed speed: motoring, the firmware's full-pedal 76.3 A, then regen
STEP_TEST = SimpleNamespace(
    name="current steps at 6000 rpm",
    speed_rpm=6000.0,
    duration_s=0.08,
    current_steps=[(0.0, 0.0), (0.005, 40.0), (0.03, 76.3), (0.055, -30.0)],
    initial_soc=0.9,    # leaves room for regen to charge it
)

# the current for full torque at high speed on a part-empty pack: the lower pack voltage can't push it against
# the motor's back-emf, so the inverter hits its voltage limit and field weakening comes in
SATURATION_TEST = SimpleNamespace(
    name="voltage limit at 17000 rpm, 30% pack",
    speed_rpm=17000.0,
    duration_s=0.2,    # the filtered duty that field weakening follows takes a while to build up
    current_steps=[(0.0, 0.0), (0.005, _MOTOR.q_current_for_torque_A(_MOTOR.peak_torque_Nm))],
    initial_soc=0.3,
)

def main():
    from Data.plot import plotDrive
    step_result = simulate(STEP_TEST)
    checkCurrentSteps(step_result)
    checkVoltageLimit(simulate(SATURATION_TEST))
    print("All motor + inverter checks passed")
    plotDrive(
        step_result.time_s,
        step_result.torque_command_Nm,
        step_result.torque_Nm,
        step_result.iq_desired_A,
        step_result.iq_A,
        step_result.id_A,
        step_result.vd_V,
        step_result.vq_V,
        step_result.voltage_magnitude_V,
        step_result.max_voltage_V,
        step_result.mech_power_W,
        step_result.motor_power_W,
        step_result.dc_power_W,
        step_result.dc_current_A,
        step_result.name,
    )

def getRequest_A(scenario, time_s):
    request_A = 0.0
    for step_time_s, step_request_A in scenario.current_steps:
        if time_s >= step_time_s:
            request_A = step_request_A
    return request_A

def simulate(scenario):
    motor = amk_dd5()
    inverter = vesc_sr_inverter(motor)
    battery = deepcopy(sr17)
    battery.save_history = False
    battery.reset(initial_soc=scenario.initial_soc)

    period_s = inverter.control_period_s
    speed_radps = scenario.speed_rpm * 2 * np.pi / 60
    motor.reset(speed_radps=speed_radps)
    time_s = np.arange(round(scenario.duration_s / period_s)) * period_s
    num_periods = len(time_s)

    result = SimpleNamespace(name=scenario.name, speed_radps=speed_radps, time_s=time_s)
    for channel in ("torque_command_Nm", "torque_Nm", "iq_desired_A", "iq_A", "id_A", "vd_V", "vq_V",
                    "voltage_magnitude_V", "max_voltage_V", "mech_power_W", "motor_power_W",
                    "dc_power_W", "dc_current_A", "copper_loss_W"):
        setattr(result, channel, np.zeros(num_periods))
    result.saturated = np.zeros(num_periods, dtype=bool)

    for period, t in enumerate(time_s):
        bus_voltage_V = battery.terminal_voltage_V
        # the phase voltages the inverter is holding go onto the motor, which the dyno holds at speed
        motor.step(phase_voltages_V=inverter.phase_voltages_V, speed_radps=speed_radps, dt_s=period_s)
        inverter.step(current_request_A=getRequest_A(scenario, t),
                      d_current_A=motor.average_d_current_A, q_current_A=motor.average_q_current_A,
                      electrical_speed_radps=motor.electrical_speed_radps(),
                      electrical_angle_rad=motor.electrical_angle_rad(),
                      motor_power_W=motor.electrical_power_W, bus_voltage_V=bus_voltage_V, dt_s=period_s)
        battery.update(inverter.dc_current_A, period_s)

        result.torque_command_Nm[period] = inverter.torque_command_Nm
        result.torque_Nm[period] = motor.torque_Nm
        result.iq_desired_A[period] = inverter.q_current_target_A
        result.iq_A[period] = motor.average_q_current_A
        result.id_A[period] = motor.average_d_current_A
        result.vd_V[period] = motor.average_d_voltage_V
        result.vq_V[period] = motor.average_q_voltage_V
        result.voltage_magnitude_V[period] = np.hypot(motor.average_d_voltage_V, motor.average_q_voltage_V)
        result.max_voltage_V[period] = inverter.max_voltage_V(bus_voltage_V)
        result.mech_power_W[period] = motor.torque_Nm * speed_radps
        result.motor_power_W[period] = motor.electrical_power_W
        result.copper_loss_W[period] = motor.copper_loss_W
        result.dc_power_W[period] = inverter.dc_power_W
        result.dc_current_A[period] = inverter.dc_current_A
        result.saturated[period] = inverter.is_voltage_saturated

    return result

# last 2 ms before each step changes, when things have settled
def getSettledWindows(scenario, result):
    end_times_s = [step_time_s for step_time_s, _ in scenario.current_steps[1:]] + [scenario.duration_s]
    return [(result.time_s > end_s - 0.002) & (result.time_s < end_s) for end_s in end_times_s]

# iq settles on the request, the torque is what that current makes (no field weakening at 6000 rpm, so iq times
# the motor's torque per amp), and the power balances
def checkCurrentSteps(result):
    assert not result.saturated.any(), "should stay under the voltage limit"
    Nm_per_A = 1 / _MOTOR.q_current_for_torque_A(1.0)

    for window in getSettledWindows(STEP_TEST, result):
        command_A = result.iq_desired_A[window][-1]
        iq_A = np.mean(result.iq_A[window])
        torque_Nm = np.mean(result.torque_Nm[window])
        id_A = np.mean(result.id_A[window])

        assert abs(iq_A - command_A) < 0.02 * abs(command_A) + 0.5, f"iq {iq_A:.2f} A, commanded {command_A} A"
        assert abs(torque_Nm - Nm_per_A * command_A) < 0.02 * abs(Nm_per_A * command_A) + 0.05
        assert abs(id_A) < 2.0

        # power balance: electrical in = shaft power + copper loss
        motor_power_W = np.mean(result.motor_power_W[window])
        balance_W = np.mean(result.mech_power_W[window] + result.copper_loss_W[window])
        assert abs(motor_power_W - balance_W) < 0.01 * abs(motor_power_W) + 5

        dc_current_A = np.mean(result.dc_current_A[window])
        assert np.sign(dc_current_A) == np.sign(command_A) or command_A == 0
        print(f"{command_A:6.1f} A request -> iq {iq_A:6.2f} A, {torque_Nm:6.2f} Nm "
              f"(= {Nm_per_A:.4f} Nm/A x {command_A:.1f} A), id {id_A:+.2f} A, "
              f"motor {motor_power_W / 1000:6.2f} kW = shaft + copper {balance_W / 1000:6.2f} kW, dc {dc_current_A:+6.2f} A")

    max_id_A = np.max(np.abs(result.id_A))
    print(f"largest id kick during the steps (period average): {max_id_A:.2f} A")

def checkVoltageLimit(result):
    window = getSettledWindows(SATURATION_TEST, result)[-1]
    request_A = SATURATION_TEST.current_steps[-1][1]
    torque_Nm = np.mean(result.torque_Nm[window])

    # the motor never sees more voltage than the inverter can make
    assert np.all(result.voltage_magnitude_V <= result.max_voltage_V * (1 + 1e-9))

    # torque falls short of what the request would make, but stays steady from one period to the next
    # (the rotor turns 25 deg per period here, so there's ripple inside each one; the channels are period averages)
    assert torque_Nm < _MOTOR.peak_torque_Nm
    assert np.std(result.torque_Nm[window]) < 0.01 * torque_Nm

    # field weakening is pushing id negative to get torque out of the voltage that's left
    id_A = np.mean(result.id_A[window])
    assert id_A < -10, f"field weakening isn't engaged, id is {id_A:.1f} A"
    print(f"{request_A:.1f} A request at {SATURATION_TEST.speed_rpm:.0f} rpm -> {torque_Nm:.2f} Nm, "
          f"voltage {np.mean(result.voltage_magnitude_V[window]):.1f} V, limit {np.mean(result.max_voltage_V[window]):.1f} V, "
          f"field weakening id {id_A:.1f} A")

if __name__ == "__main__":
    main()
