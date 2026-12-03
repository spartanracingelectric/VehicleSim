import pytest

from Vehicle.VehicleConfigs.SR18 import create_sr18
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
    car.reset(speed_mps=10)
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


def test_front_motors_drive_the_front_axle_and_rear_motors_the_rear():
    car = create_sr18()
    car.step(dt_s=0.05, current_request_A=[60, 60, 0, 0])
    forces_N, slips = car.chassis.longitudinal_x_forces_N, car.chassis.slip_ratios
    assert min(forces_N[:2]) > 10 * max(abs(f) for f in forces_N[2:])
    assert min(slips[:2]) > max(slips[2:])


def test_regen_on_one_axle_only_takes_friction_off_that_axle():
    car = create_sr18()
    car.reset(speed_mps=20.0)
    car.battery.reset(initial_soc=0.6)
    car.step(dt_s=0.05, current_request_A=[0, 0, -60, -60], bps_percent=30.0)
    friction_Nm = car.brake.getWheelTorques_Nm()
    assert car.brake.regen_torques_Nm[0] == 0 and car.brake.regen_torques_Nm[2] > 0
    assert friction_Nm[0] == car.brake.getFrontRequestedTorque_Nm()
    assert friction_Nm[2] < car.brake.getRearRequestedTorque_Nm()


def test_one_side_driving_yaws_the_car_the_other_way():
    # rolling start: from a standstill the slip angles are ill-defined (sideways speed / ~0 forward speed), so
    # rounding differences between the two sides grow and the mirror images only agree to ~0.1 %
    left, right = create_sr18(), create_sr18()
    left.reset(speed_mps=10.0)
    right.reset(speed_mps=10.0)
    left.step(dt_s=0.3, current_request_A=[60, 0, 60, 0])
    right.step(dt_s=0.3, current_request_A=[0, 60, 0, 60])
    assert right.chassis.yaw_rate_radps > 0 > left.chassis.yaw_rate_radps     # positive yaw turns left
    assert right.chassis.yaw_rate_radps == pytest.approx(-left.chassis.yaw_rate_radps, rel=1e-9)    # mirror images


def test_equal_corners_drive_straight():
    car = create_sr18()
    car.step(dt_s=0.3, current_request_A=60)
    assert car.chassis.yaw_rate_radps == 0 and car.chassis.lateral_speed_mps == 0
    assert car.chassis.wheel_speeds_radps[0] == car.chassis.wheel_speeds_radps[1]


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
