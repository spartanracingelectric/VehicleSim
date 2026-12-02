import numpy as np
from Vehicle.Inverter.Configs.vescSrInverter import vesc_sr_inverter
from Vehicle.Motor.Configs.amkDd5 import amk_dd5

# run: python -m tests.test_motor_datasheet from the repo root
# motor + the VESC inverter at fixed speeds on a fixed dc voltage, the current for full torque requested,
# against the curves on Vehicle/Motor/Configs/amk_motor_datasheet.pdf (those are with AMK's own inverter).
# the VESC holds a current, not a torque, and starts field weakening early (from 80 % of max duty), so the
# negative id's reluctance torque (Lq > Ld) puts it over AMK's curve at mid speeds. from 80 % of its max erpm
# (16000 rpm) it fades the current limit out, and once that's under the request it falls well under AMK's curve.
# checked: at least AMK's torque until the fade cuts the request, no more than it after, nothing at the speed limit

# read off the datasheet's torque-speed curves (Nm), knee = last speed with full 21 Nm
DATASHEET = {
    500: {13000: 21.0, 15000: 18.4, 17000: 16.3, 19000: 14.6, 19600: 14.1},
    600: {16000: 21.0, 17000: 19.8, 18000: 18.7, 19000: 17.7, 19600: 17.2},
}
TOLERANCE = 0.02
SETTLE_S = 0.3          # long enough for field weakening (it follows a slowly filtered duty) to settle
RAMP_FROM_RPM = 10000   # the dyno spins up to each speed over RAMP_S like the car would, instead of starting there:
RAMP_S = 0.2            # past ~18000 rpm at 500 V the back-emf is over what the bus can make, and from a cold start
                        # the currents run away before the duty-following field weakening has built up
AVERAGE_S = 0.02
SUBSTEPS_PER_PERIOD = 20    # finer than the car's 8: the rotor turns up to 30 deg per period at 20000 rpm

def main():
    motor = amk_dd5()
    inverter = vesc_sr_inverter(motor)
    fade_start_rpm = inverter.erpm_start_fraction * inverter.max_erpm / motor.pole_pairs
    max_rpm = inverter.max_erpm / motor.pole_pairs
    # where the faded current limit drops under the request
    request_A = motor.q_current_for_torque_A(motor.peak_torque_Nm)
    cut_rpm = fade_start_rpm + (1 - request_A / inverter.current_max_A) * (max_rpm - fade_start_rpm)
    for bus_voltage_V, points in DATASHEET.items():
        print(f"--- {bus_voltage_V} V ---")
        for speed_rpm, datasheet_Nm in points.items():
            torque_Nm = maxTorque_Nm(bus_voltage_V, speed_rpm)
            error = (torque_Nm - datasheet_Nm) / datasheet_Nm
            print(f"{speed_rpm:6d} rpm: datasheet {datasheet_Nm:5.1f} Nm, sim {torque_Nm:5.1f} Nm ({error:+.0%})")
            if speed_rpm <= cut_rpm:
                assert error >= -TOLERANCE, f"{speed_rpm} rpm at {bus_voltage_V} V makes less than AMK's curve"
            else:
                assert error <= TOLERANCE, f"{speed_rpm} rpm at {bus_voltage_V} V is past the fade but over AMK's curve"

    # the inverter fades the current out at its 100k erpm speed limit (20000 rpm with 5 pole pairs)
    at_limit_Nm = maxTorque_Nm(600, max_rpm)
    assert abs(at_limit_Nm) < 0.5, f"still {at_limit_Nm:.1f} Nm at the speed limit"
    print(f"at the {max_rpm:.0f} rpm speed limit: {at_limit_Nm:.2f} Nm")
    print(f"All datasheet checks passed (the fade cuts the {request_A:.1f} A request from {cut_rpm:.0f} rpm)")

# average torque at a speed and dc voltage with the current for full torque requested, once it's settled there
def maxTorque_Nm(bus_voltage_V, speed_rpm):
    probe = amk_dd5()
    period_s = vesc_sr_inverter(probe).control_period_s
    motor = amk_dd5(max_substep_s=period_s / SUBSTEPS_PER_PERIOD)
    inverter = vesc_sr_inverter(motor)
    request_A = motor.q_current_for_torque_A(motor.peak_torque_Nm)

    num_periods = round(SETTLE_S / period_s)
    average_from = num_periods - round(AVERAGE_S / period_s)
    torques_Nm = []
    for period in range(num_periods):
        ramp = min(period * period_s / RAMP_S, 1.0)
        speed_radps = (RAMP_FROM_RPM + ramp * (speed_rpm - RAMP_FROM_RPM)) * 2 * np.pi / 60
        motor.step(phase_voltages_V=inverter.phase_voltages_V, speed_radps=speed_radps, dt_s=period_s)
        inverter.step(current_request_A=request_A,
                      d_current_A=motor.average_d_current_A, q_current_A=motor.average_q_current_A,
                      electrical_speed_radps=motor.electrical_speed_radps(),
                      electrical_angle_rad=motor.electrical_angle_rad(),
                      motor_power_W=motor.electrical_power_W, bus_voltage_V=bus_voltage_V, dt_s=period_s)
        if period >= average_from:
            torques_Nm.append(motor.torque_Nm)
    return float(np.mean(torques_Nm))

if __name__ == "__main__":
    main()


def test_datasheet_torque_envelope():
    main()
