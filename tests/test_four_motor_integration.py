import pytest

from Vehicle.MainConfigs.SR18 import create_sr18
from Vehicle.BMS.BMSModel import BMSModel


def test_each_motor_tracks_its_own_peak_current_and_pack_sums_dc_currents():
    car = create_sr18()
    car.battery.save_history = False
    request = [10, 20, 30, 40]
    car.step(dt_s=.02, current_request_A=request)
    assert [m.q_current_A for m in car.motors] == pytest.approx(request, abs=.5)
    assert car.current_commands_A == request
    assert car.battery.current_A == pytest.approx(sum(i.dc_current_A for i in car.inverters))
    assert car.motors[3].thermal.temp_C > car.motors[0].thermal.temp_C
    assert all(m.torque_Nm > 0 for m in car.motors)


def test_scalar_current_is_equivalent_to_four_equal_commands():
    scalar, corners = create_sr18(), create_sr18()
    scalar.step(dt_s=.005, current_request_A=20)
    corners.step(dt_s=.005, current_request_A=[20]*4)
    assert [m.torque_Nm for m in scalar.motors] == pytest.approx([m.torque_Nm for m in corners.motors])
    assert scalar.battery.current_A == pytest.approx(corners.battery.current_A)


def test_signed_corner_currents_are_preserved():
    car = create_sr18()
    car.chassis.speed_mps = 10
    car.step(dt_s=.02, current_request_A=[-10, 10, -20, 20])
    assert [m.q_current_A for m in car.motors] == pytest.approx([-10, 10, -20, 20], abs=1)
    assert car.motors[0].torque_Nm < 0 < car.motors[1].torque_Nm


def test_one_long_step_is_the_same_as_many_period_steps():
    long, short = create_sr18(), create_sr18()
    long.step(dt_s=.01, current_request_A=30)
    for _ in range(260):
        short.step(dt_s=short.control_period_s, current_request_A=30)
    assert long.chassis.speed_mps == short.chassis.speed_mps
    assert [m.torque_Nm for m in long.motors] == [m.torque_Nm for m in short.motors]


def test_reset_puts_the_drives_back():
    car = create_sr18()
    car.step(dt_s=.01, current_request_A=40)
    car.reset()
    assert all(m.q_current_A == 0 and m.torque_Nm == 0 for m in car.motors)
    assert all(not i.is_switching for i in car.inverters)
    assert car.battery.soc == car.battery.initial_soc
    assert car.current_commands_A == [0.0] * 4


def test_cell_bms_uses_existing_car_threshold_configuration():
    bms = BMSModel(create_sr18().bms)
    healthy = bms.update([3.6]*140, [25]*140, 504, 10, 80)
    assert healthy["fault_flags"] == 0
    fault = bms.update([2.7, 4.3], [61], 504, 10, 80)
    assert fault["fault_flags"] == 0x34
