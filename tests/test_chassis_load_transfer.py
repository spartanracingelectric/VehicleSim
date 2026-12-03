"""load transfer and yaw inertia in Vehicle/Chassis/ChassisConfig.py.
lateral transfer is share * m*ay*h / track on each wheel, it's already per wheel so don't halve it again.
"""
import math
from copy import deepcopy

import pytest

from Functions.constants import G_MPS2
from Vehicle.Chassis.ChassisConfig import ChassisConfig
from Vehicle.Chassis.Configs.chassis1 import chassis1

MASS_KG = 254.9
WEIGHT_N = MASS_KG * G_MPS2
FL, FR, RL, RR = 0, 1, 2, 3


def loaded(ax_mps2=0.0, ay_mps2=0.0, chassis=None):
    chassis = deepcopy(chassis if chassis is not None else chassis1)
    chassis.acceleration_mps2 = ax_mps2
    chassis.lateral_acceleration_mps2 = ay_mps2
    chassis.update_tire_loads(WEIGHT_N, MASS_KG)
    return chassis


class TestStaticLoads:
    def test_static_loads_sum_to_weight(self):
        chassis = loaded()
        assert sum(chassis.tire_load_N) == pytest.approx(WEIGHT_N)

    def test_static_split_follows_weight_distribution(self):
        chassis = loaded()
        front = chassis.tire_load_N[FL] + chassis.tire_load_N[FR]
        assert front == pytest.approx(WEIGHT_N * (1 - chassis.rear_weight_fraction))

    def test_static_is_left_right_symmetric(self):
        chassis = loaded()
        assert chassis.tire_load_N[FL] == pytest.approx(chassis.tire_load_N[FR])
        assert chassis.tire_load_N[RL] == pytest.approx(chassis.tire_load_N[RR])


class TestLongitudinalTransfer:
    @pytest.mark.parametrize("ax", [-10.0, -4.0, 4.0, 10.0])
    def test_axle_transfer_matches_closed_form(self, ax):
        chassis = loaded(ax_mps2=ax)
        expected = MASS_KG * ax * chassis.cg_height_m / chassis.wheelbase_m
        front = chassis.tire_load_N[FL] + chassis.tire_load_N[FR]
        lost = WEIGHT_N * (1 - chassis.rear_weight_fraction) - front
        assert lost == pytest.approx(expected)

    def test_total_is_conserved(self):
        chassis = loaded(ax_mps2=8.0)
        assert sum(chassis.tire_load_N) == pytest.approx(WEIGHT_N)

    def test_accelerating_loads_the_rear(self):
        chassis = loaded(ax_mps2=8.0)
        assert chassis.tire_load_N[RL] > chassis.tire_load_N[FL]

    def test_braking_loads_the_front(self):
        chassis = loaded(ax_mps2=-8.0)
        assert chassis.tire_load_N[FL] > chassis.tire_load_N[RL]


class TestLateralTransfer:
    @pytest.mark.parametrize("ay", [-10.0, -3.0, 3.0, 10.0])
    def test_per_wheel_transfer_matches_closed_form(self, ay):
        chassis = loaded(ay_mps2=ay)
        share = chassis.roll_stiffness_front_fraction
        expected_front = share * MASS_KG * ay * chassis.cg_height_m / chassis.track_front_m
        actual_front = (chassis.tire_load_N[FR] - chassis.tire_load_N[FL]) / 2
        assert actual_front == pytest.approx(expected_front)

        expected_rear = (1 - share) * MASS_KG * ay * chassis.cg_height_m / chassis.track_rear_m
        actual_rear = (chassis.tire_load_N[RR] - chassis.tire_load_N[RL]) / 2
        assert actual_rear == pytest.approx(expected_rear)

    @pytest.mark.parametrize("ay", [3.0, 7.0, 10.0])
    def test_roll_moment_closes(self, ay):
        # the four tire loads have to react all of m*ay*h, not half
        chassis = loaded(ay_mps2=ay)
        reacted = ((chassis.tire_load_N[FR] - chassis.tire_load_N[FL]) * chassis.track_front_m / 2
                   + (chassis.tire_load_N[RR] - chassis.tire_load_N[RL]) * chassis.track_rear_m / 2)
        assert reacted == pytest.approx(MASS_KG * ay * chassis.cg_height_m)

    def test_total_is_conserved(self):
        chassis = loaded(ay_mps2=9.0)
        assert sum(chassis.tire_load_N) == pytest.approx(WEIGHT_N)

    def test_left_turn_loads_the_right(self):
        chassis = loaded(ay_mps2=9.0)
        assert chassis.tire_load_N[FR] > chassis.tire_load_N[FL]
        assert chassis.tire_load_N[RR] > chassis.tire_load_N[RL]

    def test_roll_stiffness_split_shifts_transfer_forward(self):
        stiff_front = deepcopy(chassis1)
        stiff_front.roll_stiffness_front_fraction = 0.8
        front_heavy = loaded(ay_mps2=9.0, chassis=stiff_front)
        balanced = loaded(ay_mps2=9.0)
        front_delta = front_heavy.tire_load_N[FR] - front_heavy.tire_load_N[FL]
        base_delta = balanced.tire_load_N[FR] - balanced.tire_load_N[FL]
        assert front_delta > base_delta


class TestWheelLift:
    def test_inside_wheel_lifts_near_the_rollover_threshold(self):
        # should lift near track/(2h). the rear takes more of the roll couple than its weight share,
        # so on this car the inside rear lifts first
        chassis = deepcopy(chassis1)
        classic_g = chassis.track_front_m / (2 * chassis.cg_height_m)
        lift_g = None
        for i in range(1, 8000):
            ay = i * 0.01
            loads = loaded(ay_mps2=ay).tire_load_N
            if min(loads[FL], loads[RL]) <= 0.0:
                lift_g = ay / G_MPS2
                break
        assert lift_g is not None
        assert 0.7 * classic_g < lift_g < 1.3 * classic_g

    def test_loads_never_go_negative(self):
        for ay in (0.0, 15.0, 30.0, -30.0):
            assert all(load >= 0.0 for load in loaded(ay_mps2=ay).tire_load_N)


class TestCombinedTransfer:
    def test_longitudinal_and_lateral_superpose(self):
        both = loaded(ax_mps2=6.0, ay_mps2=6.0)
        chassis = deepcopy(chassis1)
        longitudinal = MASS_KG * 6.0 * chassis.cg_height_m / chassis.wheelbase_m / 2
        lateral = (chassis.roll_stiffness_front_fraction * MASS_KG * 6.0
                   * chassis.cg_height_m / chassis.track_front_m)
        static_front = WEIGHT_N * (1 - chassis.rear_weight_fraction) / 2
        assert both.tire_load_N[FR] == pytest.approx(static_front - longitudinal + lateral)

    def test_hard_corner_entry_keeps_total_weight(self):
        assert sum(loaded(ax_mps2=-9.0, ay_mps2=9.0).tire_load_N) == pytest.approx(WEIGHT_N)


class TestYawInertia:
    def test_configured_value_is_used(self):
        assert chassis1.yaw_inertia_kgm2 == 115.0
        assert chassis1.getYawInertia_kgm2(MASS_KG) == 115.0

    def test_falls_back_to_the_estimate_when_unset(self):
        chassis = ChassisConfig(drag_area_m2=1.2, rolling_resistance_coeff=0.015,
                                wheelbase_m=1.53924, cg_height_m=0.313,
                                rear_weight_fraction=0.509, wheel_inertia_kgm2=0.225)
        a = chassis.rear_weight_fraction * chassis.wheelbase_m
        b = (1 - chassis.rear_weight_fraction) * chassis.wheelbase_m
        assert chassis.getYawInertia_kgm2(MASS_KG) == pytest.approx(MASS_KG * (a ** 2 + b ** 2))

    def test_configured_value_is_in_the_measured_range(self):
        # fsae cars measure ~90-130 kg m^2
        assert 80.0 < chassis1.yaw_inertia_kgm2 < 140.0

    def test_matches_the_skidpad_car(self):
        from Vehicle.MainConfigs.SR18_skidpad import SR18_skidpad
        assert chassis1.yaw_inertia_kgm2 == SR18_skidpad.yaw_inertia


class TestGeometryMatchesSkidpadCar:
    # chassis1 and SR18_skidpad have to describe the same car

    def test_tracks_match(self):
        from Vehicle.MainConfigs.SR18_skidpad import SR18_skidpad
        assert chassis1.track_front_m == SR18_skidpad.front_track
        assert chassis1.track_rear_m == SR18_skidpad.rear_track

    def test_roll_stiffness_split_matches(self):
        from Vehicle.MainConfigs.SR18_skidpad import SR18_skidpad
        assert chassis1.roll_stiffness_front_fraction == SR18_skidpad.front_lateral_transfer
