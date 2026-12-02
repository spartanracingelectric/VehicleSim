import math
import numpy as np
from Vehicle.Inverter.Configs.vescSrInverter import vesc_sr_inverter
from Vehicle.Motor.Configs.amkDd5 import amk_dd5
from Vehicle.Motor.motorFunctions import WindingThermal

# run: python -m tests.test_motor_thermal from the repo root
# the motor's one-node winding temperature, Cth * dT/dt = P_copper - (T - T_coolant) / Rth:
# first the thermal model on its own, fed a fixed copper loss, against the datasheet's S1 rating,
# then on a dyno through the inverter, where the heat comes from the motor's own currents

CONTINUOUS_CURRENT_ARMS = 53.1    # datasheet "Io", continuous at stall, rated S1 dT = 100 K
DATASHEET_RISE_K = 100.0
PEAK_CURRENT_ARMS = 105.0         # datasheet "Imax", allowed for 1.24 s
PEAK_CURRENT_TIME_S = 1.24
MOTOR_SUBSTEP_S = 5e-6

# dyno: held at a fixed speed, the inverter told the continuous current (A peak, like a VESC's set-current)
DYNO_TEST = dict(
    speed_rpm=6000.0,
    bus_voltage_V=500.0,
    current_A=CONTINUOUS_CURRENT_ARMS * math.sqrt(2),
    duration_s=0.2,
)

def main():
    test_continuous_rating()
    test_time_constant()
    test_step_size()
    test_cools_down()
    test_thermal_off()
    test_on_dyno()
    print_peak_current()
    print("All motor thermal checks passed")

# copper loss at a steady rms current: 3 phases x Rs x I^2 (the model's 1.5 * Rs * (id^2 + iq^2) in peak amps)
def copper_loss_W(motor, current_Arms):
    return 3 * motor.phase_resistance_ohm * current_Arms ** 2

# the datasheet's S1 rating: 53.1 A rms forever settles the windings 100 K over the coolant
def test_continuous_rating():
    motor = amk_dd5()
    thermal = motor.thermal
    for _ in range(3600):    # an hour in 1 s steps, ~50 time constants
        thermal.step(heat_W=copper_loss_W(motor, CONTINUOUS_CURRENT_ARMS), dt_s=1.0)

    rise_K = thermal.temp_C - thermal.coolant_temp_C
    assert abs(rise_K - DATASHEET_RISE_K) < 1.0, \
        f"settled {rise_K:.1f} K over the coolant, the datasheet says {DATASHEET_RISE_K:.0f} K"
    print(f"{CONTINUOUS_CURRENT_ARMS} A rms continuous: settles at {thermal.temp_C:.1f} C "
          f"(coolant + {rise_K:.1f} K, datasheet S1 dT = {DATASHEET_RISE_K:.0f} K)")

# after one time constant (Rth * Cth) it has done 63% of its rise, after three 95%
def test_time_constant():
    motor = amk_dd5()
    thermal = motor.thermal
    heat_W = copper_loss_W(motor, CONTINUOUS_CURRENT_ARMS)
    final_rise_K = heat_W * thermal.thermal_resistance_KpW

    step_s = 0.01
    for time_constants in (1, 2, 3):
        for _ in range(round(thermal.time_constant_s / step_s)):
            thermal.step(heat_W=heat_W, dt_s=step_s)
        fraction = (thermal.temp_C - thermal.coolant_temp_C) / final_rise_K
        expected = 1 - math.exp(-time_constants)
        assert abs(fraction - expected) < 1e-3, \
            f"after {time_constants} time constants it's {fraction:.1%} of the way, expected {expected:.1%}"
        print(f"after {time_constants * thermal.time_constant_s:.0f} s: {thermal.temp_C:.1f} C, {fraction:.1%} of the rise")

# the result doesn't depend on the step size: one 1 s step lands where 200 000 of the motor's 5 us steps do
def test_step_size():
    motor = amk_dd5()
    one_step, small_steps = amk_dd5().thermal, amk_dd5().thermal
    heat_W = copper_loss_W(motor, PEAK_CURRENT_ARMS)

    one_step.step(heat_W=heat_W, dt_s=1.0)
    for _ in range(round(1.0 / MOTOR_SUBSTEP_S)):
        small_steps.step(heat_W=heat_W, dt_s=MOTOR_SUBSTEP_S)

    difference_K = abs(one_step.temp_C - small_steps.temp_C)
    assert difference_K < 1e-6, f"1 s in one step and in 5 us steps end up {difference_K:.2e} K apart"
    print(f"1 s at {PEAK_CURRENT_ARMS:.0f} A rms in one step or in 5 us steps: {one_step.temp_C:.4f} C, "
          f"{difference_K:.0e} K apart")

# inverter off (open terminals): no current, the coolant takes the heat back out. falls toward the coolant,
# never below it
def test_cools_down():
    motor = amk_dd5()
    coolant_C = motor.thermal.coolant_temp_C
    motor.reset(winding_temp_C=coolant_C + DATASHEET_RISE_K)    # as hot as a long continuous run leaves it
    tau_s = motor.thermal.time_constant_s

    temps_C = [motor.thermal.temp_C]
    for _ in range(round(5 * tau_s)):    # 5 time constants in 1 s steps
        motor.step(phase_voltages_V=None, speed_radps=0.0, dt_s=1.0)
        temps_C.append(motor.thermal.temp_C)
    temps_C = np.array(temps_C)

    assert np.all(np.diff(temps_C) < 0), "the windings warmed up with no current"
    assert temps_C[-1] > coolant_C, "the windings cooled below the coolant"
    left = (temps_C[-1] - coolant_C) / DATASHEET_RISE_K
    assert abs(left - math.exp(-5)) < 1e-3, f"{left:.2%} of the rise left after 5 time constants, expected {math.exp(-5):.2%}"
    assert motor.torque_Nm == 0 and motor.copper_loss_W == 0
    print(f"cool-down with the inverter off: {temps_C[0]:.0f} C -> {temps_C[-1]:.1f} C after {5 * tau_s:.0f} s")

# a motor config without Rth / Cth just stays at the coolant temperature
def test_thermal_off():
    thermal = WindingThermal(thermal_resistance_KpW=0.175, heat_capacity_JpK=None, coolant_temp_C=25.0)
    thermal.step(heat_W=2000.0, dt_s=10.0)
    assert thermal.temp_C == thermal.coolant_temp_C, "heated up with no thermal values"
    print(f"no thermal values: stays at the coolant temperature ({thermal.temp_C:.0f} C)")

# the motor heats itself from its own copper loss, every 5 us substep, driven through the inverter.
# over 0.2 s next to nothing reaches the coolant (time constant 70 s), so the rise is copper energy / heat capacity
def test_on_dyno():
    motor = amk_dd5(max_substep_s=MOTOR_SUBSTEP_S)
    inverter = vesc_sr_inverter(motor)
    period_s = inverter.control_period_s
    speed_radps = DYNO_TEST["speed_rpm"] * 2 * np.pi / 60
    num_periods = round(DYNO_TEST["duration_s"] / period_s)

    copper_W = np.zeros(num_periods)
    for period in range(num_periods):
        motor.step(phase_voltages_V=inverter.phase_voltages_V, speed_radps=speed_radps, dt_s=period_s)
        inverter.step(current_request_A=DYNO_TEST["current_A"],
                      d_current_A=motor.average_d_current_A, q_current_A=motor.average_q_current_A,
                      electrical_speed_radps=motor.electrical_speed_radps(),
                      electrical_angle_rad=motor.electrical_angle_rad(),
                      motor_power_W=motor.electrical_power_W, bus_voltage_V=DYNO_TEST["bus_voltage_V"], dt_s=period_s)
        copper_W[period] = motor.copper_loss_W

    # once the current has settled the copper loss is the continuous rating's
    settled_loss_W = np.mean(copper_W[num_periods // 2:])
    expected_loss_W = copper_loss_W(motor, CONTINUOUS_CURRENT_ARMS)
    assert abs(settled_loss_W - expected_loss_W) < 0.01 * expected_loss_W, \
        f"copper loss settled at {settled_loss_W:.0f} W, expected {expected_loss_W:.0f} W"

    rise_K = motor.thermal.temp_C - motor.thermal.coolant_temp_C
    expected_rise_K = np.sum(copper_W) * period_s / motor.thermal.heat_capacity_JpK
    assert abs(rise_K - expected_rise_K) < 0.01 * expected_rise_K, \
        f"rose {rise_K:.4f} K, the copper energy says {expected_rise_K:.4f} K"
    print(f"dyno, {CONTINUOUS_CURRENT_ARMS} A rms at {DYNO_TEST['speed_rpm']:.0f} rpm for {DYNO_TEST['duration_s']} s: "
          f"copper {settled_loss_W:.0f} W, +{rise_K:.4f} K (copper energy / heat capacity = {expected_rise_K:.4f} K)")

# not a check, a known limit: the datasheet only allows Imax for 1.24 s, but the one-node average barely moves
# in that time, so that limit protects a hotspot this model can't see (it isn't enforced anywhere yet)
def print_peak_current():
    motor = amk_dd5()
    motor.thermal.step(heat_W=copper_loss_W(motor, PEAK_CURRENT_ARMS), dt_s=PEAK_CURRENT_TIME_S)
    print(f"note: {PEAK_CURRENT_ARMS:.0f} A rms for {PEAK_CURRENT_TIME_S} s (datasheet Imax): "
          f"only +{motor.thermal.temp_C - motor.thermal.coolant_temp_C:.1f} K on the average winding temperature")

if __name__ == "__main__":
    main()
