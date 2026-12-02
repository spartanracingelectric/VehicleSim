"""Three-phase inverter running the VESC FOC current loop (SR-Custom-Inverter-FW).

Follows the firmware's path: mcpwm_foc_set_current -> the limit block in mcpwm_foc.c -> control_current ->
foc_svm. Parameter defaults are what the firmware compiles in (hwconf/other/hw_SRINVERTER.h, then
motor/mcconf_default.h); a config overrides what gets set in VESC Tool. Each parameter's comment gives the
firmware's name for it.
"""
import math

import numpy as np

from Functions.PIDcontroller import PIDController
from Functions.checks import require_finite, require_positive, require_positive_or_none
from Functions.clarkePark import inverseClarke, inversePark

# largest voltage vector svm can make without overmodulation: V_bus / sqrt(3) ~ 0.577 V_bus
MAX_VOLTAGE_RATIO = 1 / math.sqrt(3)

# which speed terms the current controller feeds forward (foc_cc_decoupling)
DECOUPLING_MODES = ("none", "cross", "bemf", "cross_bemf")

# the firmware's filters on last period's output: m_duty_abs_filtered for field weakening, mod_q_filter for the
# battery current limit and the driving direction
DUTY_FILTER_GAIN = 0.01
MOD_Q_FILTER_GAIN = 0.2


class Inverter:
    """Three-phase inverter with the VESC FOC current controller, as an average-value voltage source.

    Models: field weakening, the firmware's current limits in its order (battery current, motor current with
        the speed fade, total current), the dq PI current controller with optional decoupling feedforward and
        anti-windup, d-axis-first voltage limiting, the half-period angle advance, svm-equivalent phase
        voltages, and dc current at a constant efficiency.
        Also an ideal pwm modulator (carrier(), switch()) for looking at switching, not used by the car.
    Not modeled: dead time, switching and conduction losses (beyond the constant efficiency), the
        max_abs_current_A fault, the observer (the rotor angle is read exactly).

    Currents are amplitude-invariant peak values, like the firmware's.

    Parameters:
        efficiency                      ac to dc, constant, both directions (PLACEHOLDER in the SR config)
        max_abs_current_A               l_abs_current_max, the firmware faults above this (fault not modeled)
        max_dc_voltage_V                l_max_vin
        current_max_A, current_min_A    l_current_max / l_current_min, motor current (min is braking, negative)
        in_current_max_A, in_current_min_A   l_in_current_max / l_in_current_min, battery current
        current_kp_V_per_A, current_ki_V_per_As   foc_current_kp / foc_current_ki, one PI for both axes
        zero_vector_frequency_Hz        foc_f_zv. center-aligned pwm switches at half of this
        samples_in_both_zero_vectors    foc_sample_v0_v7: runs the current loop twice per switching period
        max_duty                        l_max_duty, margin under the voltage limit
        vd_max_fraction                 foc_mag_vd_max, how much of the voltage limit the d axis may take
        decoupling                      foc_cc_decoupling, one of DECOUPLING_MODES
        max_erpm, erpm_start_fraction   l_max_erpm / l_erpm_start: the driving current limit fades to 0
                                        from erpm_start_fraction of max_erpm
        field_weakening_current_max_A   foc_fw_current_max (0 = field weakening off)
        field_weakening_duty_start      foc_fw_duty_start, as a fraction of max_duty
        field_weakening_q_current_factor   foc_fw_q_current_factor
        motor_d_inductance_H, motor_q_inductance_H, motor_flux_linkage_Wb, motor_pole_count
                                        the firmware's own copy of the motor's values (foc_motor_l,
                                        foc_motor_ld_lq_diff, foc_motor_flux_linkage, si_motor_poles), for the
                                        decoupling feedforward and torque_command_Nm. None = not set
    Derived:
        switching_frequency_Hz, switching_period_s, control_frequency_Hz, control_period_s
    State (end of the last step):
        is_switching                    False until the first step with a dc bus, and while there's none
        phase_voltages_V                the three leg voltages held for the next period, None when not switching
        duty_cycles                     per leg, 0 to 1
        is_voltage_saturated            the controller asked for more voltage than the bus can make
        d_current_target_A, q_current_target_A   after field weakening and the limits
        torque_command_Nm               the torque the current target makes (nan without the motor values).
                                        VESC has no torque setpoint; this is for the log
    Flows (over the period that ended at the last step):
        ac_power_W, dc_power_W, dc_current_A, loss_W   positive = power out of the battery
    """

    def __init__(self, *, efficiency=0.97, max_abs_current_A=180.0, max_dc_voltage_V=590.0,
                 current_max_A=60.0, current_min_A=-60.0, in_current_max_A=60.0, in_current_min_A=-60.0,
                 current_kp_V_per_A=0.03, current_ki_V_per_As=50.0, zero_vector_frequency_Hz=26000.0,
                 samples_in_both_zero_vectors=True, max_duty=0.95, vd_max_fraction=0.98, decoupling="none",
                 max_erpm=100000.0, erpm_start_fraction=0.8, field_weakening_current_max_A=0.0,
                 field_weakening_duty_start=0.8, field_weakening_q_current_factor=0.05,
                 motor_d_inductance_H=None, motor_q_inductance_H=None, motor_flux_linkage_Wb=None,
                 motor_pole_count=None):
        if not 0 < efficiency <= 1:
            raise ValueError(f"efficiency must be between 0 and 1, got {efficiency}")
        for name, value in (("zero_vector_frequency_Hz", zero_vector_frequency_Hz), ("max_erpm", max_erpm),
                            ("max_abs_current_A", max_abs_current_A), ("max_dc_voltage_V", max_dc_voltage_V)):
            require_positive(name, value)
        if not 0 < max_duty <= 1 or not 0 < vd_max_fraction <= 1:
            raise ValueError(f"max_duty and vd_max_fraction must be between 0 and 1, got {max_duty}, {vd_max_fraction}")
        if decoupling not in DECOUPLING_MODES:
            raise ValueError(f"decoupling must be one of {DECOUPLING_MODES}, got {decoupling!r}")
        if not 0 <= erpm_start_fraction < 1:
            raise ValueError(f"erpm_start_fraction must be between 0 and 1, got {erpm_start_fraction}")
        if current_max_A <= 0 or current_min_A > 0:
            raise ValueError(f"current_max_A must be positive and current_min_A negative (braking), "
                             f"got {current_max_A}, {current_min_A}")
        if in_current_max_A <= 0 or in_current_min_A > 0:
            raise ValueError(f"in_current_max_A must be positive and in_current_min_A negative (regen), "
                             f"got {in_current_max_A}, {in_current_min_A}")
        if field_weakening_current_max_A < 0:
            raise ValueError(f"field_weakening_current_max_A can't be negative, got {field_weakening_current_max_A}")
        for name, value in (("motor_d_inductance_H", motor_d_inductance_H),
                            ("motor_q_inductance_H", motor_q_inductance_H),
                            ("motor_flux_linkage_Wb", motor_flux_linkage_Wb), ("motor_pole_count", motor_pole_count)):
            require_positive_or_none(name, value)
        if decoupling in ("cross", "cross_bemf") and (motor_d_inductance_H is None or motor_q_inductance_H is None):
            raise ValueError(f"decoupling={decoupling!r} needs motor_d_inductance_H and motor_q_inductance_H")
        if decoupling in ("bemf", "cross_bemf") and motor_flux_linkage_Wb is None:
            raise ValueError(f"decoupling={decoupling!r} needs motor_flux_linkage_Wb")

        self.efficiency = efficiency
        self.max_abs_current_A = max_abs_current_A
        self.max_dc_voltage_V = max_dc_voltage_V
        self.current_max_A = current_max_A
        self.current_min_A = current_min_A
        self.in_current_max_A = in_current_max_A
        self.in_current_min_A = in_current_min_A
        self.current_kp_V_per_A = current_kp_V_per_A
        self.current_ki_V_per_As = current_ki_V_per_As
        self.zero_vector_frequency_Hz = zero_vector_frequency_Hz
        self.samples_in_both_zero_vectors = samples_in_both_zero_vectors
        self.max_duty = max_duty
        self.vd_max_fraction = vd_max_fraction
        self.decoupling = decoupling
        self.max_erpm = max_erpm
        self.erpm_start_fraction = erpm_start_fraction
        self.field_weakening_current_max_A = field_weakening_current_max_A
        self.field_weakening_duty_start = field_weakening_duty_start
        self.field_weakening_q_current_factor = field_weakening_q_current_factor
        self.motor_d_inductance_H = motor_d_inductance_H
        self.motor_q_inductance_H = motor_q_inductance_H
        self.motor_flux_linkage_Wb = motor_flux_linkage_Wb
        self.motor_pole_count = motor_pole_count

        self.switching_frequency_Hz = zero_vector_frequency_Hz / 2
        self.switching_period_s = 1 / self.switching_frequency_Hz
        self.control_frequency_Hz = zero_vector_frequency_Hz if samples_in_both_zero_vectors else zero_vector_frequency_Hz / 2
        self.control_period_s = 1 / self.control_frequency_Hz

        self._d_current_controller = PIDController(Kp=current_kp_V_per_A, Ki=current_ki_V_per_As)
        self._q_current_controller = PIDController(Kp=current_kp_V_per_A, Ki=current_ki_V_per_As)
        self.reset()

    def reset(self):
        self._d_current_controller.reset()
        self._q_current_controller.reset()
        self._duty_filtered = 0.0
        self._mod_q_filtered = 0.0

        self.is_switching = False
        self.phase_voltages_V = None
        self.duty_cycles = np.zeros(3)
        self.is_voltage_saturated = False
        self.d_current_target_A = 0.0
        self.q_current_target_A = 0.0
        self.torque_command_Nm = 0.0

        self._clear_flows()

        # the pwm modulator's outputs, see switch()
        self.gate_states = np.zeros(3, dtype=int)
        self.switched_voltages_V = np.zeros(3)
        self.switched_dc_current_A = 0.0

    def step(self, *, current_request_A, d_current_A, q_current_A, electrical_speed_radps, electrical_angle_rad,
             motor_power_W, bus_voltage_V, dt_s):
        """One current-control period, at the sample instant that ends it.

        Turns the motor's electrical power over the period that just ended into the dc flows, then works out
        the phase voltages for the next period from the currents measured over the one that ended
        (d_current_A and q_current_A: the period averages, like oversampled current sensors). Step once per
        control_period_s; a new request reaches the motor one period later, like the firmware writing duty
        cycles for the next pwm period.

        current_request_A: the q current asked for (A peak, the VESC's set-current). The torque is whatever
            that current makes.
        bus_voltage_V: 0 means the contactors are open. With no dc bus the inverter stops switching and
            clears its controllers, so it starts clean if the bus comes back.
        """
        if not math.isclose(dt_s, self.control_period_s, rel_tol=1e-9):
            raise ValueError(f"dt_s must be the control period {self.control_period_s} s, got {dt_s}")
        for name, value in (("current_request_A", current_request_A), ("d_current_A", d_current_A),
                            ("q_current_A", q_current_A), ("electrical_speed_radps", electrical_speed_radps),
                            ("electrical_angle_rad", electrical_angle_rad), ("motor_power_W", motor_power_W),
                            ("bus_voltage_V", bus_voltage_V)):
            require_finite(name, value)
        if bus_voltage_V < 0:
            raise ValueError(f"bus_voltage_V can't be negative, got {bus_voltage_V}")

        if bus_voltage_V == 0:
            self.reset()
            return
        self._convert_power(motor_power_W, bus_voltage_V)
        self._control(current_request_A, d_current_A, q_current_A, electrical_speed_radps, electrical_angle_rad,
                      bus_voltage_V, dt_s)

    # biggest voltage vector the inverter can make from this bus voltage, less the max_duty margin
    def max_voltage_V(self, bus_voltage_V):
        return MAX_VOLTAGE_RATIO * self.max_duty * bus_voltage_V

    def modulate(self, *, d_voltage_V, q_voltage_V, electrical_angle_rad, bus_voltage_V):
        """Average-value voltage source: rotor-frame voltage command -> duty cycles -> phase voltages.

        Scales a command over the limit back onto it, keeping its direction, and sets is_voltage_saturated.
        Called by step(); public so the voltage stage can be used and tested on its own.
        """
        require_positive("bus_voltage_V", bus_voltage_V)
        alpha_voltage_V, beta_voltage_V = inversePark(d_voltage_V, q_voltage_V, electrical_angle_rad)

        magnitude_V = math.hypot(alpha_voltage_V, beta_voltage_V)
        max_voltage_V = self.max_voltage_V(bus_voltage_V)
        self.is_voltage_saturated = magnitude_V > max_voltage_V
        if self.is_voltage_saturated:
            scale = max_voltage_V / magnitude_V
            alpha_voltage_V *= scale
            beta_voltage_V *= scale

        # zero-sequence voltage that sits the phases inside the bus: centring the min and max phase gives the same
        # average voltages as svm. it cancels out in a star-connected motor
        leg_voltages_V = np.array(inverseClarke(alpha_voltage_V, beta_voltage_V))
        zero_sequence_V = bus_voltage_V / 2 - (leg_voltages_V.max() + leg_voltages_V.min()) / 2
        self.duty_cycles = np.clip((leg_voltages_V + zero_sequence_V) / bus_voltage_V, 0.0, 1.0)
        # average voltage of each leg, measured from the negative rail
        self.phase_voltages_V = self.duty_cycles * bus_voltage_V

    # triangle carrier, 0 -> 1 -> 0 once per switching period
    def carrier(self, time_s):
        phase = (time_s * self.switching_frequency_Hz) % 1.0
        return 1 - abs(2 * phase - 1)

    def switch(self, *, time_s, bus_voltage_V, phase_currents_A=None):
        """Ideal pwm: compares the duty cycles from modulate() with the carrier.

        Sets gate_states (1 = that leg's upper switch on, so it's on for duty * T_sw of each period),
        switched_voltages_V, and, given the phase currents, switched_dc_current_A (the battery only sees the
        current of phases tied to dc+). No dead time or losses.
        """
        self.gate_states = (self.duty_cycles > self.carrier(time_s)).astype(int)
        self.switched_voltages_V = self.gate_states * bus_voltage_V
        if phase_currents_A is not None:
            self.switched_dc_current_A = float(np.dot(self.gate_states, phase_currents_A))

    # the complementary lower switch of each leg
    @property
    def lower_gate_states(self):
        return 1 - self.gate_states

    # motoring: the battery also pays for the losses. regen: the losses come out of what reaches the battery
    def _convert_power(self, ac_power_W, bus_voltage_V):
        self.ac_power_W = ac_power_W
        self.dc_power_W = ac_power_W / self.efficiency if ac_power_W >= 0 else ac_power_W * self.efficiency
        self.loss_W = self.dc_power_W - ac_power_W
        self.dc_current_A = self.dc_power_W / bus_voltage_V

    def _clear_flows(self):
        self.ac_power_W = 0.0
        self.dc_power_W = 0.0
        self.dc_current_A = 0.0
        self.loss_W = 0.0

    def _control(self, current_request_A, d_current_A, q_current_A, electrical_speed_radps, electrical_angle_rad,
                 bus_voltage_V, dt_s):
        max_voltage_V = self.max_voltage_V(bus_voltage_V)
        we_radps = electrical_speed_radps

        # field weakening, then the current limits, in the firmware's order
        d_target_A = self._field_weakening_current_A()
        d_target_A, q_target_A = self._limit_currents(d_target_A, current_request_A, we_radps)
        self.d_current_target_A = d_target_A
        self.q_current_target_A = q_target_A
        self.torque_command_Nm = self._torque_for_currents_Nm(d_target_A, q_target_A)

        d_error_A = d_target_A - d_current_A
        q_error_A = q_target_A - q_current_A

        # feedforward cancels the speed terms in the motor's voltage equations (whichever decoupling says).
        # vd has -we*Lq*iq, so it needs a minus to cancel
        d_feedforward_V = 0.0
        q_feedforward_V = 0.0
        if self.decoupling in ("cross", "cross_bemf"):
            d_feedforward_V -= we_radps * self.motor_q_inductance_H * q_current_A
            q_feedforward_V += we_radps * self.motor_d_inductance_H * d_current_A
        if self.decoupling in ("bemf", "cross_bemf"):
            q_feedforward_V += we_radps * self.motor_flux_linkage_Wb

        d_voltage_V = self._d_current_controller.getOutput(d_error_A, dt_s, d_feedforward_V)
        q_voltage_V = self._q_current_controller.getOutput(q_error_A, dt_s, q_feedforward_V)

        # the d axis gets its voltage first (field weakening works through it), capped at vd_max_fraction of the
        # limit, and the q axis gets what's left, instead of shrinking both and losing control of the d current
        d_max_V = self.vd_max_fraction * max_voltage_V
        q_max_V = math.sqrt(max_voltage_V ** 2 - min(abs(d_voltage_V), d_max_V) ** 2)
        saturated = abs(d_voltage_V) > d_max_V or abs(q_voltage_V) > q_max_V
        d_voltage_V = max(-d_max_V, min(d_voltage_V, d_max_V))
        q_voltage_V = max(-q_max_V, min(q_voltage_V, q_max_V))

        # the voltage is held for a whole period while the rotor keeps turning, so aim it at where the rotor will
        # be halfway through (the firmware moves its observer angle ahead by speed * dt * 0.5)
        self.modulate(d_voltage_V=d_voltage_V, q_voltage_V=q_voltage_V,
                      electrical_angle_rad=electrical_angle_rad + we_radps * dt_s / 2, bus_voltage_V=bus_voltage_V)
        self.is_voltage_saturated = saturated
        self.is_switching = True

        # anti-windup: only integrate when the inverter could make the voltage it was asked for
        self._d_current_controller.updateState(d_error_A, dt_s, integrate=not saturated)
        self._q_current_controller.updateState(q_error_A, dt_s, integrate=not saturated)

        # what the output actually was, filtered, for next period.
        # duty: 1 = the biggest vector the bus can make. mod_q: vq / (2/3 V_bus)
        duty = math.hypot(d_voltage_V, q_voltage_V) / (MAX_VOLTAGE_RATIO * bus_voltage_V)
        mod_q = q_voltage_V * 1.5 / bus_voltage_V
        self._duty_filtered += DUTY_FILTER_GAIN * (duty - self._duty_filtered)
        self._mod_q_filtered += MOD_Q_FILTER_GAIN * (mod_q - self._mod_q_filtered)

    # field weakening (foc_run_fw): 0 below field_weakening_duty_start of max_duty, then a straight line on the
    # filtered duty up to field_weakening_current_max_A at max_duty. negative d current
    def _field_weakening_current_A(self):
        duty_start = self.field_weakening_duty_start * self.max_duty
        if self.field_weakening_current_max_A <= 0 or self._duty_filtered <= duty_start:
            return 0.0
        fraction = (self._duty_filtered - duty_start) / (self.max_duty - duty_start)
        return -self.field_weakening_current_max_A * min(fraction, 1.0)

    # current limits in the firmware's order (mcpwm_foc.c, after field weakening): field weakening takes a bit off
    # iq, then the battery current limit, then the motor current limits (the driving one faded near max speed),
    # then the total current under the biggest limit. mod_q's sign says which way the inverter is driving:
    # driving current is iq with the same sign
    def _limit_currents(self, d_current_A, q_current_A, electrical_speed_radps):
        mod_q = self._mod_q_filtered
        q_current_A -= math.copysign(1.0, mod_q) * -d_current_A * self.field_weakening_q_current_factor

        # battery current ~ mod_q * iq, so the battery limit is a limit on iq
        if mod_q > 0.001:
            q_current_A = max(self.in_current_min_A / mod_q, min(q_current_A, self.in_current_max_A / mod_q))
        elif mod_q < -0.001:
            q_current_A = max(self.in_current_max_A / mod_q, min(q_current_A, self.in_current_min_A / mod_q))

        # the speed limit fades only the driving limit; braking isn't faded
        driving_max_A = self.current_max_A * self._speed_fade(electrical_speed_radps)
        if mod_q > 0:
            q_current_A = max(self.current_min_A, min(q_current_A, driving_max_A))
        else:
            q_current_A = max(-driving_max_A, min(q_current_A, -self.current_min_A))

        # keep the total current under the biggest limit, d current first
        current_max_abs_A = max(self.current_max_A, -self.current_min_A)
        d_current_A = max(-current_max_abs_A, min(d_current_A, current_max_abs_A))
        q_max_A = math.sqrt(max(current_max_abs_A ** 2 - d_current_A ** 2, 0.0))
        q_current_A = max(-q_max_A, min(q_current_A, q_max_A))
        return d_current_A, q_current_A

    # speed limit: 1 normally, a straight line down to 0 from erpm_start_fraction of max_erpm.
    # erpm = electrical rpm = mechanical rpm * pole pairs
    def _speed_fade(self, electrical_speed_radps):
        erpm = abs(electrical_speed_radps) * 60 / (2 * math.pi)
        fade = (self.max_erpm - erpm) / ((1 - self.erpm_start_fraction) * self.max_erpm)
        return max(0.0, min(fade, 1.0))

    # Te = 1.5 p (lambda_f iq + (Ld - Lq) id iq) with the firmware's motor values
    def _torque_for_currents_Nm(self, d_current_A, q_current_A):
        if self.motor_flux_linkage_Wb is None or self.motor_pole_count is None:
            return math.nan
        reluctance_H = 0.0
        if self.motor_d_inductance_H is not None and self.motor_q_inductance_H is not None:
            reluctance_H = self.motor_d_inductance_H - self.motor_q_inductance_H
        pole_pairs = self.motor_pole_count / 2
        return 1.5 * pole_pairs * (self.motor_flux_linkage_Wb + reluctance_H * d_current_A) * q_current_A
