import numpy as np
from copy import deepcopy
from types import SimpleNamespace
from Vehicle.Inverter.Configs.vescSrInverter import vesc_sr_inverter
from Vehicle.Motor.Configs.amkDd5 import amk_dd5
from Vehicle.Battery.Configs.sr17 import sr17
from Vehicle.MainConfigs.SR18 import create_sr18

# run: python -m tests.test_vesc_inverter from the repo root
# the VESC firmware's limits and settings on the AMK on a dyno: current and battery current limits,
# speed fade, field weakening, decoupling, and the car running at the 26 kHz current loop

# the firmware's default 60 A, low enough that the checks stay under the voltage limit at high speed
LOW_LIMIT = dict(current_max_A=60.0, current_min_A=-60.0)

def main():
    test_decoupling()
    test_current_limit()
    test_battery_current_limit()
    test_speed_fade()
    test_field_weakening()
    test_vehicle_control_period()
    print("All VESC inverter checks passed")

# motor on a dyno at speed_rpm, held at current_request_A for duration_s, through an inverter with these
# settings changed from the SR config. returns the last 5 ms, averaged
def simulate(speed_rpm, current_request_A, duration_s=0.05, initial_soc=0.9, **inverter_settings):
    motor = amk_dd5()
    inverter = vesc_sr_inverter(motor, **inverter_settings)
    battery = deepcopy(sr17)
    battery.save_history = False
    battery.reset(initial_soc=initial_soc)

    period_s = inverter.control_period_s
    speed_radps = speed_rpm * 2 * np.pi / 60
    num_periods = round(duration_s / period_s)
    settled_periods = round(0.005 / period_s)

    iq_A, id_A, torque_Nm, dc_current_A = [], [], [], []
    for period in range(num_periods):
        bus_voltage_V = battery.terminal_voltage_V
        motor.step(phase_voltages_V=inverter.phase_voltages_V, speed_radps=speed_radps, dt_s=period_s)
        inverter.step(current_request_A=current_request_A,
                      d_current_A=motor.average_d_current_A, q_current_A=motor.average_q_current_A,
                      electrical_speed_radps=motor.electrical_speed_radps(),
                      electrical_angle_rad=motor.electrical_angle_rad(),
                      motor_power_W=motor.electrical_power_W, bus_voltage_V=bus_voltage_V, dt_s=period_s)
        battery.update(inverter.dc_current_A, period_s)
        if period >= num_periods - settled_periods:
            iq_A.append(motor.average_q_current_A)
            id_A.append(motor.average_d_current_A)
            torque_Nm.append(motor.torque_Nm)
            dc_current_A.append(inverter.dc_current_A)

    return SimpleNamespace(iq_A=np.mean(iq_A), id_A=np.mean(id_A), torque_Nm=np.mean(torque_Nm),
                           dc_current_A=np.mean(dc_current_A), saturated=inverter.is_voltage_saturated)

# 40 A from a standing start at 6000 rpm. with no decoupling (the firmware default) the integrator has to build
# the back-emf up itself and the cross terms (we * L = 0.75 ohm here) are 4x the 0.18 V/A Kp,
# so iq swings far past the request
def test_decoupling():
    off = simulate(6000.0, 40.0, duration_s=0.03, decoupling="none")
    on = simulate(6000.0, 40.0, duration_s=0.03)
    assert abs(on.iq_A - 40.0) < 0.5
    print(f"40 A at 6000 rpm after 30 ms: decoupling off iq {off.iq_A:.1f} A id {off.id_A:.1f} A, "
          f"cross_bemf iq {on.iq_A:.1f} A id {on.id_A:.1f} A")

# asking for more than l_current_max gets l_current_max, both driving and braking
def test_current_limit():
    for request_A, expected_A in ((40.0, 40.0), (100.0, 60.0), (-100.0, -60.0)):
        result = simulate(6000.0, request_A, **LOW_LIMIT)
        assert not result.saturated
        assert abs(result.iq_A - expected_A) < 0.5, f"iq {result.iq_A:.2f} A, expected {expected_A} A"
        assert abs(result.id_A) < 2.0
        print(f"{request_A:6.1f} A request at 6000 rpm, 60 A limit -> iq {result.iq_A:6.2f} A, {result.torque_Nm:6.2f} Nm")

# battery current per inverter is capped (l_in_current_max): iq comes down until mod_q * iq fits
def test_battery_current_limit():
    result = simulate(15000.0, 60.0, in_current_max_A=20.0, **LOW_LIMIT)
    assert result.iq_A < 55.0, "battery limit should have cut iq"
    assert abs(result.dc_current_A - 20.0) < 2.0, f"dc current {result.dc_current_A:.2f} A, limit 20 A"
    print(f"60 A request at 15000 rpm, 20 A battery limit -> iq {result.iq_A:.2f} A, dc {result.dc_current_A:.2f} A")

# l_erpm_start 0.8: at 90% of max speed the driving limit is halfway faded (60 -> 30 A). braking isn't faded,
# and a request already under the faded limit isn't scaled. (no field weakening here: its id would take its share
# of the total current limit)
def test_speed_fade():
    settings = dict(field_weakening_current_max_A=0.0, **LOW_LIMIT)
    driving = simulate(18000.0, 60.0, **settings)
    braking = simulate(18000.0, -60.0, **settings)
    small = simulate(18000.0, 20.0, **settings)
    assert abs(driving.iq_A - 30.0) < 1.0, f"iq {driving.iq_A:.2f} A, expected 30 A"
    assert abs(braking.iq_A + 60.0) < 1.0, f"iq {braking.iq_A:.2f} A, expected -60 A"
    assert abs(small.iq_A - 20.0) < 1.0
    print(f"at 18000 rpm: 60 A -> {driving.iq_A:.2f} A, -60 A -> {braking.iq_A:.2f} A, 20 A -> {small.iq_A:.2f} A")

# with fw current set, high duty pushes id negative and gets more torque out of a low pack than with it off
def test_field_weakening():
    off = simulate(17000.0, 60.0, duration_s=0.1, initial_soc=0.3, field_weakening_current_max_A=0.0, **LOW_LIMIT)
    on = simulate(17000.0, 60.0, duration_s=0.1, initial_soc=0.3, **LOW_LIMIT)
    # (with it off, id still drifts a little negative: the q axis is out of voltage and the d axis gets priority)
    assert on.id_A < off.id_A - 10.0, f"field weakening isn't engaged, id is {on.id_A:.1f} A"
    assert not on.saturated
    assert on.torque_Nm > off.torque_Nm
    print(f"60 A at 17000 rpm, 30% pack: fw off {off.torque_Nm:.2f} Nm (id {off.id_A:.1f} A), "
          f"fw on {on.torque_Nm:.2f} Nm (id {on.id_A:.1f} A)")

# the car runs one update per 26 kHz control loop, so a 10 ms VCU loop is 260 of them
def test_vehicle_control_period():
    vehicle = create_sr18()
    assert np.isclose(vehicle.control_period_s, 1 / 26000)
    vehicle.step(dt_s=0.01, current_request_A=40.0)
    assert vehicle.chassis.getSpeed_mps() > 0
    print(f"SR18: 10 ms at 40 A -> {[motor.torque_Nm for motor in vehicle.motors]} Nm (FL, FR, RL, RR)")

if __name__ == "__main__":
    main()
