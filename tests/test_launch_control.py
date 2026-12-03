"""launch control: Vehicle/VCU/LaunchControlConfig.py on its own, then the whole car via Vehicle/Simulation/launch.py."""
import math
from copy import deepcopy

import pytest

from Vehicle.MainConfigs.SR18 import create_sr18
from Vehicle.Simulation.launch import (
    bestTarget, runLaunch, sweepTargetSlip, tireOptimalSlip, uncontrolledLaunch,
)
from Vehicle.Tire.Configs.tire1 import tire1
from Vehicle.Tire.Configs.tire_r20_burckhardt import tire_r20_burckhardt
from Vehicle.VCU.LaunchControlConfig import LaunchControlConfig

DRIVER_A = 95.0
FAST_MOTOR_DT_S = 3.846153846153846e-05     # one electrical substep per inverter period


def make_controller(**overrides):
    kwargs = dict(target_slip_ratio=0.10, engage_slip_ratio=0.15, release_slip_ratio=0.05,
                  loop_period_s=0.001)
    kwargs.update(overrides)
    return LaunchControlConfig(**kwargs)


def burckhardt_car():
    car = create_sr18()
    car.tire = deepcopy(tire_r20_burckhardt)
    return car


class TestConstructorValidation:
    @pytest.mark.parametrize("bad", [
        dict(target_slip_ratio=0.0), dict(target_slip_ratio=1.0), dict(target_slip_ratio=-0.1),
        dict(release_slip_ratio=0.5),           # release above target
        dict(engage_slip_ratio=0.02),           # engage below target
        dict(loop_period_s=0.0), dict(kp_A_per_slip=-1.0), dict(ki_A_per_slip_s=-1.0),
    ])
    def test_rejects_bad_settings(self, bad):
        with pytest.raises(ValueError):
            make_controller(**bad)

    def test_rejects_wrong_wheel_count(self):
        controller = make_controller()
        with pytest.raises(ValueError):
            controller.runLoop([0.0, 0.0, 0.0, 0.0], [10.0, 10.0], 5.0, 0.001)


class TestAuthorityLimits:
    # launch control can only take torque away, never add it

    def test_never_exceeds_the_driver_request(self):
        controller = make_controller()
        for slip in (-0.5, 0.0, 0.05, 0.1, 0.3, 0.9):
            controller.runLoop([slip] * 4, DRIVER_A, 10.0, 0.001)
            assert all(c <= DRIVER_A + 1e-9 for c in controller.getCommands_A())

    def test_never_commands_negative_current(self):
        controller = make_controller()
        for _ in range(500):
            controller.runLoop([0.9] * 4, DRIVER_A, 10.0, 0.001)
        assert all(c >= 0.0 for c in controller.getCommands_A())

    def test_passes_the_pedal_through_when_not_slipping(self):
        controller = make_controller()
        controller.runLoop([0.01] * 4, DRIVER_A, 10.0, 0.001)
        assert controller.getCommands_A() == pytest.approx([DRIVER_A] * 4)
        assert not controller.isEngaged()

    def test_off_pedal_commands_nothing(self):
        controller = make_controller()
        controller.runLoop([0.5] * 4, 0.0, 10.0, 0.001)
        assert controller.getCommands_A() == pytest.approx([0.0] * 4)
        assert not controller.isEngaged()


class TestEngagementHysteresis:
    def test_engages_above_the_engage_threshold(self):
        controller = make_controller()
        controller.runLoop([0.2] * 4, DRIVER_A, 10.0, 0.001)
        assert controller.isEngaged()
        assert all(c < DRIVER_A for c in controller.getCommands_A())

    def test_does_not_engage_between_target_and_engage(self):
        controller = make_controller(target_slip_ratio=0.10, engage_slip_ratio=0.15)
        controller.runLoop([0.12] * 4, DRIVER_A, 10.0, 0.001)
        assert not controller.isEngaged()

    def test_stays_engaged_above_release(self):
        controller = make_controller()
        controller.runLoop([0.2] * 4, DRIVER_A, 10.0, 0.001)
        for _ in range(100):
            controller.runLoop([0.08] * 4, DRIVER_A, 10.0, 0.001)   # under engage, over release
        assert controller.isEngaged()

    def test_releases_only_after_the_hold_time(self):
        controller = make_controller(release_hold_s=0.05)
        controller.runLoop([0.2] * 4, DRIVER_A, 10.0, 0.001)
        assert controller.isEngaged()
        for _ in range(10):                                         # 0.01 s under release
            controller.runLoop([0.01] * 4, DRIVER_A, 10.0, 0.001)
        assert controller.isEngaged()
        for _ in range(60):                                         # now past 0.05 s
            controller.runLoop([0.01] * 4, DRIVER_A, 10.0, 0.001)
        assert not controller.isEngaged()

    def test_a_brief_dip_does_not_release(self):
        controller = make_controller(release_hold_s=0.25)
        controller.runLoop([0.3] * 4, DRIVER_A, 10.0, 0.001)
        for _ in range(50):
            controller.runLoop([0.01] * 4, DRIVER_A, 10.0, 0.001)   # 0.05 s dip
            controller.runLoop([0.2] * 4, DRIVER_A, 10.0, 0.001)    # back up
        assert controller.isEngaged()


class TestAntiWindup:
    def test_integral_does_not_run_away_while_cut(self):
        controller = make_controller()
        for _ in range(5000):                                       # 5 s pinned at full cut
            controller.runLoop([0.95] * 4, DRIVER_A, 10.0, 0.001)
        assert all(i >= -DRIVER_A - 1e-9 for i in controller.integral_A)
        assert all(i <= 0.0 for i in controller.integral_A)

    def test_recovers_promptly_after_a_long_cut(self):
        # without anti-windup the command stays stuck at zero after the slip is gone
        controller = make_controller()
        for _ in range(3000):
            controller.runLoop([0.95] * 4, DRIVER_A, 10.0, 0.001)
        for _ in range(300):                                        # 0.3 s of good grip
            controller.runLoop([0.02] * 4, DRIVER_A, 10.0, 0.001)
        assert max(controller.getCommands_A()) > 0.5 * DRIVER_A

    def test_integral_only_ever_subtracts(self):
        controller = make_controller()
        for _ in range(2000):
            controller.runLoop([0.0] * 4, DRIVER_A, 10.0, 0.001)
        assert all(i <= 0.0 for i in controller.integral_A)


class TestPerWheelIndependence:
    def test_only_the_spinning_corner_is_cut(self):
        controller = make_controller()
        controller.runLoop([0.01, 0.01, 0.01, 0.4], DRIVER_A, 10.0, 0.001)
        commands = controller.getCommands_A()
        assert commands[0] == pytest.approx(DRIVER_A)
        assert commands[1] == pytest.approx(DRIVER_A)
        assert commands[2] == pytest.approx(DRIVER_A)
        assert commands[3] < DRIVER_A

    def test_a_more_slipping_wheel_is_cut_harder(self):
        controller = make_controller()
        for _ in range(50):
            controller.runLoop([0.16, 0.16, 0.5, 0.9], DRIVER_A, 10.0, 0.001)
        commands = controller.getCommands_A()
        assert commands[3] <= commands[2] <= commands[0]


class TestLowSpeedStandDown:
    def test_stands_down_below_the_speed_floor(self):
        # slip reading means nothing this slow (the chassis floors slip speed at 1 m/s)
        controller = make_controller(min_speed_mps=0.3)
        controller.runLoop([0.9] * 4, DRIVER_A, 0.1, 0.001)
        assert not controller.isEngaged()
        assert controller.getCommands_A() == pytest.approx([DRIVER_A] * 4)


class TestLoopPeriod:
    def test_holds_its_command_between_loops(self):
        controller = make_controller(loop_period_s=0.01)
        tick_s = 3.846153846153846e-05
        controller.update([0.3] * 4, DRIVER_A, 10.0, tick_s)
        first = controller.getCommands_A()
        for _ in range(50):                                         # well inside one 10 ms loop
            held = controller.update([0.0] * 4, DRIVER_A, 10.0, tick_s)
        assert held == pytest.approx(first)

    def test_reset_clears_state(self):
        controller = make_controller()
        for _ in range(100):
            controller.runLoop([0.5] * 4, DRIVER_A, 10.0, 0.001)
        controller.reset()
        assert not controller.isEngaged()
        assert controller.integral_A == [0.0] * 4
        assert not controller.ever_engaged


class TestClosedLoopLaunch:
    # whole car in the loop

    @staticmethod
    @pytest.fixture(scope="class")
    def baseline():
        return uncontrolledLaunch(vehicle=burckhardt_car(), run_time_s=3.0,
                                  stop_at_distance_m=75.0, motor_dt_s=FAST_MOTOR_DT_S)

    @staticmethod
    @pytest.fixture(scope="class")
    def controlled():
        return runLaunch(vehicle=burckhardt_car(), launch_control=make_controller(target_slip_ratio=0.105),
                         run_time_s=3.0, stop_at_distance_m=75.0, motor_dt_s=FAST_MOTOR_DT_S)

    def test_uncontrolled_car_spins_its_wheels(self, baseline):
        assert max(baseline.mean_slip) > 0.3

    def test_launch_control_engages(self, controlled):
        assert controlled.ever_engaged

    def test_launch_control_holds_slip_near_target(self, controlled):
        settled = controlled.mean_slip[controlled.time_s > 1.0]
        assert settled.mean() < 0.25

    def test_launch_control_puts_down_more_force(self, baseline, controlled):
        # the gain is small (~3%), so this only checks the direction
        assert controlled.mean_drive_force_N > baseline.mean_drive_force_N

    def test_launch_control_goes_further(self, baseline, controlled):
        assert controlled.distance_m[-1] > baseline.distance_m[-1]

    def test_launch_control_is_faster_to_speed(self, baseline, controlled):
        assert controlled.time_to_60kph_s is not None
        if baseline.time_to_60kph_s is not None:
            assert controlled.time_to_60kph_s < baseline.time_to_60kph_s

    def test_slip_never_leaves_the_physical_range(self, controlled):
        for channel in (controlled.slip_fl, controlled.slip_rr):
            assert channel.min() >= -1.0
            assert channel.max() <= 1.0

    def test_logged_channels_are_finite(self, controlled):
        for name in ("speed_mps", "distance_m", "total_force_x_N", "mean_slip", "mean_command_A"):
            channel = getattr(controlled, name)
            assert all(math.isfinite(v) for v in channel)


class TestPerMotorSpeed:
    # each motor has to see its own wheel speed, one spinning wheel's back-emf can't eat torque on the others

    def test_motor_speeds_are_per_wheel(self):
        car = burckhardt_car()
        car.chassis.wheel_speed_radps = [10.0, 10.0, 80.0, 80.0]
        speeds = car.getMotorSpeeds_radps()
        assert speeds[0] == pytest.approx(10.0 * car.gear_ratio)
        assert speeds[3] == pytest.approx(80.0 * car.gear_ratio)
        assert speeds[0] != speeds[3]

    def test_scalar_accessor_is_the_average(self):
        car = burckhardt_car()
        car.chassis.wheel_speed_radps = [10.0, 10.0, 80.0, 80.0]
        assert car.getMotorSpeed_radps() == pytest.approx(45.0 * car.gear_ratio)

    def test_a_spinning_wheel_does_not_starve_a_gripping_one(self):
        # corner 0 is slow in both cars, so it should make the same torque whether or not the rears spin
        def corner0_torque_Nm(wheel_speeds_radps):
            car = burckhardt_car()
            car.chassis.speed_mps = 5.0
            for _ in range(200):
                car.chassis.wheel_speed_radps = list(wheel_speeds_radps)
                car.update(current_request_A=[60.0] * 4, dt_s=FAST_MOTOR_DT_S)
            return car.torque_feedback_Nm[0]

        all_slow_Nm = corner0_torque_Nm([25.0, 25.0, 25.0, 25.0])
        rears_spinning_Nm = corner0_torque_Nm([25.0, 25.0, 120.0, 120.0])
        assert all_slow_Nm > 5.0
        assert rears_spinning_Nm == pytest.approx(all_slow_Nm, rel=0.02)


class TestTargetSlipSweep:
    def test_sweep_reports_one_row_per_target(self):
        targets = [0.06, 0.105, 0.30]
        rows = sweepTargetSlip(targets, vehicle=burckhardt_car(), run_time_s=2.0,
                               stop_at_distance_m=75.0)
        assert [r.target_slip_ratio for r in rows] == targets
        assert all(r.mean_drive_force_N > 0 for r in rows)

    def test_a_mid_target_beats_a_far_too_high_one(self):
        # past the peak of the mu-slip curve more slip means less force
        rows = sweepTargetSlip([0.105, 0.60], vehicle=burckhardt_car(), run_time_s=2.0,
                               stop_at_distance_m=75.0)
        near_peak, way_past = rows
        assert near_peak.mean_drive_force_N > way_past.mean_drive_force_N

    def test_best_target_picks_the_most_force(self):
        rows = sweepTargetSlip([0.08, 0.105, 0.45], vehicle=burckhardt_car(), run_time_s=2.0,
                               stop_at_distance_m=75.0)
        best = bestTarget(rows, key="mean_drive_force_N")
        assert best.mean_drive_force_N == max(r.mean_drive_force_N for r in rows)


class TestTireOptimalSlip:
    def test_burckhardt_reports_an_optimum(self):
        best = tireOptimalSlip(tire_r20_burckhardt, 667.0)
        assert best is not None and 0.08 < best < 0.16

    def test_dugoff_has_no_optimum_to_report(self):
        # dugoff just flattens out, there's no peak
        assert tireOptimalSlip(tire1, 667.0) is None
