import math
import numpy as np
import pytest
from Functions.clarkePark import clarke, inverseClarke, park, inversePark
from Vehicle.Inverter.inverter import Inverter

# run: python -m tests.test_inverter from the repo root

BUS_VOLTAGE_V = 500.0
ANGLES_RAD = np.linspace(0, 2 * np.pi, 37)

def main():
    test_power_conversion()
    test_clarke_round_trip()
    test_park_round_trip()
    test_average_voltage_matches_command()
    test_voltage_saturation()
    test_no_bus_stops_switching()
    print("All inverter checks passed")

# one control period with nothing asked for, after the motor took ac_power_W
def step_with_motor_power(inverter, ac_power_W, bus_voltage_V=BUS_VOLTAGE_V):
    inverter.step(current_request_A=0.0, d_current_A=0.0, q_current_A=0.0, electrical_speed_radps=0.0,
                  electrical_angle_rad=0.0, motor_power_W=ac_power_W, bus_voltage_V=bus_voltage_V,
                  dt_s=inverter.control_period_s)

# dc power and current for motoring and regen, at a constant efficiency
def test_power_conversion():
    inverter = Inverter(efficiency=0.97)

    step_with_motor_power(inverter, 20000.0)
    assert np.isclose(inverter.dc_power_W, 20000.0 / 0.97)
    assert np.isclose(inverter.dc_current_A, 20000.0 / 0.97 / BUS_VOLTAGE_V)
    assert inverter.loss_W > 0
    print(f"motoring: 20.0 kW ac -> {inverter.dc_power_W / 1000:.2f} kW dc, "
          f"{inverter.dc_current_A:.2f} A, {inverter.loss_W:.0f} W loss")

    step_with_motor_power(inverter, -20000.0)
    assert np.isclose(inverter.dc_power_W, -20000.0 * 0.97)
    assert inverter.dc_current_A < 0
    assert inverter.loss_W > 0
    print(f"regen:   -20.0 kW ac -> {inverter.dc_power_W / 1000:.2f} kW dc, "
          f"{inverter.dc_current_A:.2f} A, {inverter.loss_W:.0f} W loss")

def test_clarke_round_trip():
    rng = np.random.default_rng(0)
    for _ in range(100):
        a, b, c = rng.uniform(-400, 400, 3)
        assert np.allclose(inverseClarke(*clarke(a, b, c)), (a, b, c))
    print("clarke round trip ok")

def test_park_round_trip():
    for theta_e_rad in ANGLES_RAD:
        d_syn, q_syn = park(120.0, -75.0, theta_e_rad)
        assert np.allclose(inversePark(d_syn, q_syn, theta_e_rad), (120.0, -75.0))
    print("park round trip ok")

# commands under the limit should come back out of the phase voltages unchanged
def test_average_voltage_matches_command():
    inverter = Inverter()
    max_voltage_V = inverter.max_voltage_V(BUS_VOLTAGE_V)
    d_voltage_V, q_voltage_V = -0.3 * max_voltage_V, 0.9 * max_voltage_V

    for theta_e_rad in ANGLES_RAD:
        inverter.modulate(d_voltage_V=d_voltage_V, q_voltage_V=q_voltage_V, electrical_angle_rad=theta_e_rad,
                          bus_voltage_V=BUS_VOLTAGE_V)
        assert not inverter.is_voltage_saturated
        assert np.all((inverter.duty_cycles >= 0) & (inverter.duty_cycles <= 1))

        alpha_V, beta_V, _ = clarke(*inverter.phase_voltages_V)
        assert np.allclose(park(alpha_V, beta_V, theta_e_rad), (d_voltage_V, q_voltage_V))
    print(f"svm: average voltage = command, max vector {max_voltage_V:.1f} V")

# commands over the limit get scaled onto the limit and flag saturation
def test_voltage_saturation():
    inverter = Inverter()
    max_voltage_V = inverter.max_voltage_V(BUS_VOLTAGE_V)

    for theta_e_rad in ANGLES_RAD:
        inverter.modulate(d_voltage_V=0.0, q_voltage_V=2 * max_voltage_V, electrical_angle_rad=theta_e_rad,
                          bus_voltage_V=BUS_VOLTAGE_V)
        assert inverter.is_voltage_saturated
        assert np.all((inverter.duty_cycles >= -1e-12) & (inverter.duty_cycles <= 1 + 1e-12))

        alpha_V, beta_V, _ = clarke(*inverter.phase_voltages_V)
        assert np.isclose(np.hypot(alpha_V, beta_V), max_voltage_V)
    print("svm: saturation ok")

# no dc bus (contactors open): stops switching, no dc current, and starts clean when the bus comes back
def test_no_bus_stops_switching():
    inverter = Inverter()
    step_with_motor_power(inverter, 5000.0)
    assert inverter.is_switching and inverter.phase_voltages_V is not None

    step_with_motor_power(inverter, 0.0, bus_voltage_V=0.0)
    assert not inverter.is_switching
    assert inverter.phase_voltages_V is None
    assert inverter.dc_current_A == 0.0
    print("no bus: stopped switching")

def test_rejects_wrong_period_and_bad_inputs():
    inverter = Inverter()
    with pytest.raises(ValueError, match="control period"):
        inverter.step(current_request_A=0.0, d_current_A=0.0, q_current_A=0.0, electrical_speed_radps=0.0,
                      electrical_angle_rad=0.0, motor_power_W=0.0, bus_voltage_V=BUS_VOLTAGE_V, dt_s=1e-3)
    with pytest.raises(ValueError, match="current_request_A"):
        inverter.step(current_request_A=math.nan, d_current_A=0.0, q_current_A=0.0, electrical_speed_radps=0.0,
                      electrical_angle_rad=0.0, motor_power_W=0.0, bus_voltage_V=BUS_VOLTAGE_V,
                      dt_s=inverter.control_period_s)
    with pytest.raises(ValueError, match="decoupling"):
        Inverter(decoupling="cross_bemf")    # needs the motor's values

if __name__ == "__main__":
    main()
