"""Permanent-magnet synchronous motor in the rotor (dq) frame, with a one-node winding temperature."""
import math

from Functions.checks import require_finite, require_positive, require_positive_or_none
from Functions.clarkePark import clarke, park

TWO_PI = 2 * math.pi


class WindingThermal:
    """One-node winding temperature: heat_capacity * dT/dt = heat - (T - coolant) / thermal_resistance.

    Solved exactly over each step, so any dt_s works, from a motor substep to a cool-down between runs.
    temp_C is the average winding temperature; the hotspot runs hotter.

    Parameters:
        thermal_resistance_KpW  windings to coolant (K/W), sets where it settles. None = not modeled
        heat_capacity_JpK       energy to heat the windings by 1 K (J/K), sets how fast. None = not modeled
        coolant_temp_C          coolant going into the motor, fixed
    State (end of the last step):
        temp_C                  average winding temperature. Stays at its reset value when not modeled
    """

    def __init__(self, *, thermal_resistance_KpW=None, heat_capacity_JpK=None, coolant_temp_C=25.0):
        require_positive_or_none("thermal_resistance_KpW", thermal_resistance_KpW)
        require_positive_or_none("heat_capacity_JpK", heat_capacity_JpK)
        require_finite("coolant_temp_C", coolant_temp_C)
        self.thermal_resistance_KpW = thermal_resistance_KpW
        self.heat_capacity_JpK = heat_capacity_JpK
        self.coolant_temp_C = float(coolant_temp_C)
        self.is_modeled = thermal_resistance_KpW is not None and heat_capacity_JpK is not None
        self.time_constant_s = thermal_resistance_KpW * heat_capacity_JpK if self.is_modeled else None
        self.reset()

    def reset(self, *, temp_C=None):
        self.temp_C = self.coolant_temp_C if temp_C is None else float(temp_C)

    def step(self, *, heat_W, dt_s):
        require_finite("heat_W", heat_W)
        require_positive("dt_s", dt_s)
        self._advance(heat_W, dt_s)

    # step() without the argument checks, for the motor's own substeps
    def _advance(self, heat_W, dt_s):
        if not self.is_modeled:
            return
        steady_temp_C = self.coolant_temp_C + heat_W * self.thermal_resistance_KpW
        self.temp_C = steady_temp_C + (self.temp_C - steady_temp_C) * math.exp(-dt_s / self.time_constant_s)


class Motor:
    """Permanent-magnet synchronous motor in the rotor (dq) frame.

    Models: the dq voltage equations (resistance, inductance, cross-coupling, back-emf), torque including the
        reluctance term from Ld != Lq, copper loss, rotor speed and angle, and the winding temperature.
    Not modeled: core loss, magnetic saturation, resistance rising with temperature, cogging.

    Currents and voltages are amplitude-invariant peak values, like the VESC firmware. Datasheet currents are
    rms; the *_Arms parameters are converted with sqrt(2).

    Parameters:
        phase_resistance_ohm            stator resistance per phase
        d_inductance_H, q_inductance_H  rotor-frame inductances
        flux_linkage_Wb                 permanent-magnet flux linkage
        pole_count                      poles, not pole pairs
        rotor_inertia_kgm2
        peak_torque_Nm                  datasheet maximum shaft torque, before any gearbox
        torque_constant_Nm_per_Arms     datasheet Kt, for reference only (the model uses flux_linkage_Wb)
        max_current_Arms                datasheet maximum current, for reference (None = not given)
        max_speed_rpm                   datasheet speed limit, for reference (None = not given)
        field_weakening_current_Arms    how far the d current may go negative for field weakening
        thermal_resistance_KpW, heat_capacity_JpK, coolant_temp_C   see WindingThermal
        max_substep_s                   longest internal electrical step. step() splits dt_s into equal
                                        substeps no longer than this
    State (end of the last step):
        d_current_A, q_current_A
        speed_radps                     mechanical rotor speed
        angle_rad                       mechanical rotor angle, 0 to 2 pi
        winding_temp_C                  (read-only, from the WindingThermal in self.thermal)
    Flows (average over the last step):
        torque_Nm                       electromagnetic torque
        electrical_power_W              power into the terminals = shaft power + copper loss
                                        (+ the energy going into or out of the inductances)
        copper_loss_W
        average_d_current_A, average_q_current_A   what the inverter's oversampled current sensors read
        average_d_voltage_V, average_q_voltage_V   rotor-frame terminal voltage
    """

    def __init__(self, *, phase_resistance_ohm, d_inductance_H, q_inductance_H, flux_linkage_Wb, pole_count,
                 rotor_inertia_kgm2, peak_torque_Nm, torque_constant_Nm_per_Arms=None, max_current_Arms=None,
                 max_speed_rpm=None, field_weakening_current_Arms=0.0, thermal_resistance_KpW=None,
                 heat_capacity_JpK=None, coolant_temp_C=25.0, max_substep_s=5e-6):
        for name, value in (("phase_resistance_ohm", phase_resistance_ohm), ("d_inductance_H", d_inductance_H),
                            ("q_inductance_H", q_inductance_H), ("flux_linkage_Wb", flux_linkage_Wb),
                            ("pole_count", pole_count), ("rotor_inertia_kgm2", rotor_inertia_kgm2),
                            ("peak_torque_Nm", peak_torque_Nm), ("max_substep_s", max_substep_s)):
            require_positive(name, value)
        for name, value in (("torque_constant_Nm_per_Arms", torque_constant_Nm_per_Arms),
                            ("max_current_Arms", max_current_Arms), ("max_speed_rpm", max_speed_rpm)):
            require_positive_or_none(name, value)
        if field_weakening_current_Arms < 0:
            raise ValueError(f"field_weakening_current_Arms can't be negative, got {field_weakening_current_Arms}")

        self.phase_resistance_ohm = phase_resistance_ohm
        self.d_inductance_H = d_inductance_H
        self.q_inductance_H = q_inductance_H
        self.flux_linkage_Wb = flux_linkage_Wb
        self.pole_count = pole_count
        self.pole_pairs = pole_count / 2
        self.rotor_inertia_kgm2 = rotor_inertia_kgm2
        self.peak_torque_Nm = peak_torque_Nm
        self.torque_constant_Nm_per_Arms = torque_constant_Nm_per_Arms
        self.max_current_Arms = max_current_Arms
        self.max_current_A = None if max_current_Arms is None else max_current_Arms * math.sqrt(2)
        self.max_speed_rpm = max_speed_rpm
        self.field_weakening_current_Arms = field_weakening_current_Arms
        self.field_weakening_current_A = field_weakening_current_Arms * math.sqrt(2)
        self.max_substep_s = max_substep_s
        self.thermal = WindingThermal(thermal_resistance_KpW=thermal_resistance_KpW,
                                      heat_capacity_JpK=heat_capacity_JpK, coolant_temp_C=coolant_temp_C)
        self.reset()

    def reset(self, *, speed_radps=0.0, angle_rad=0.0, winding_temp_C=None):
        require_finite("speed_radps", speed_radps)
        require_finite("angle_rad", angle_rad)
        self.d_current_A = 0.0
        self.q_current_A = 0.0
        self.speed_radps = float(speed_radps)
        self.angle_rad = float(angle_rad) % TWO_PI
        self.thermal.reset(temp_C=winding_temp_C)

        self.torque_Nm = 0.0
        self.electrical_power_W = 0.0
        self.copper_loss_W = 0.0
        self.average_d_current_A = 0.0
        self.average_q_current_A = 0.0
        self.average_d_voltage_V = 0.0
        self.average_q_voltage_V = 0.0

    @property
    def winding_temp_C(self):
        return self.thermal.temp_C

    @property
    def electrical_speed_radps(self):
        return self.pole_pairs * self.speed_radps

    # the angle the inverter's park transform needs
    @property
    def electrical_angle_rad(self):
        return (self.pole_pairs * self.angle_rad) % TWO_PI

    def step(self, *, phase_voltages_V, dt_s, speed_radps=None, load_torque_Nm=0.0, damping_Nm_per_radps=0.0,
             friction_torque_Nm=0.0):
        """Advance dt_s with the inverter's three leg voltages held across the terminals.

        phase_voltages_V: the three leg voltages (V), or None when the inverter isn't switching. Open terminals
            carry no current, so there's no torque or power and the windings only cool.
        speed_radps: rotor speed set from outside (the car through the gearbox, or a dyno), held for the step.
            None = the rotor speeds up or slows down from its own torque against load_torque_Nm, damping and
            friction, through its inertia.
        """
        require_positive("dt_s", dt_s)
        for name, value in (("load_torque_Nm", load_torque_Nm), ("damping_Nm_per_radps", damping_Nm_per_radps),
                            ("friction_torque_Nm", friction_torque_Nm)):
            require_finite(name, value)
        speed_is_set = speed_radps is not None
        if speed_is_set:
            require_finite("speed_radps", speed_radps)
            self.speed_radps = float(speed_radps)

        if phase_voltages_V is None:
            self._step_open_circuit(dt_s, speed_is_set, load_torque_Nm, damping_Nm_per_radps, friction_torque_Nm)
            return

        for value in phase_voltages_V:
            require_finite("phase_voltages_V", value)
        substeps = max(1, round(dt_s / self.max_substep_s))
        substep_s = dt_s / substeps
        # the leg voltages are held, so their stationary-frame vector is too; only the rotor angle moves
        alpha_voltage_V, beta_voltage_V, _ = clarke(*phase_voltages_V)

        torque_sum_Nm = power_sum_W = copper_sum_W = 0.0
        d_current_sum_A = q_current_sum_A = d_voltage_sum_V = q_voltage_sum_V = 0.0
        for _ in range(substeps):
            d_voltage_V, q_voltage_V = park(alpha_voltage_V, beta_voltage_V, self.electrical_angle_rad)
            self._update_currents(d_voltage_V, q_voltage_V, substep_s)
            torque_Nm = self._torque_Nm(self.d_current_A, self.q_current_A)
            self.angle_rad = (self.angle_rad + self.speed_radps * substep_s) % TWO_PI
            if not speed_is_set:
                self._update_speed(torque_Nm, load_torque_Nm, damping_Nm_per_radps, friction_torque_Nm, substep_s)
            power_W = 1.5 * (d_voltage_V * self.d_current_A + q_voltage_V * self.q_current_A)
            copper_W = 1.5 * self.phase_resistance_ohm * (self.d_current_A ** 2 + self.q_current_A ** 2)
            self.thermal._advance(copper_W, substep_s)

            torque_sum_Nm += torque_Nm
            power_sum_W += power_W
            copper_sum_W += copper_W
            d_current_sum_A += self.d_current_A
            q_current_sum_A += self.q_current_A
            d_voltage_sum_V += d_voltage_V
            q_voltage_sum_V += q_voltage_V

        self.torque_Nm = torque_sum_Nm / substeps
        self.electrical_power_W = power_sum_W / substeps
        self.copper_loss_W = copper_sum_W / substeps
        self.average_d_current_A = d_current_sum_A / substeps
        self.average_q_current_A = q_current_sum_A / substeps
        self.average_d_voltage_V = d_voltage_sum_V / substeps
        self.average_q_voltage_V = q_voltage_sum_V / substeps

    # q current that makes torque_Nm at this d current, from the model's own torque equation
    # (not the datasheet Kt, which is per A rms)
    def q_current_for_torque_A(self, torque_Nm, d_current_A=0.0):
        return torque_Nm / (1.5 * self.pole_pairs * (self.flux_linkage_Wb
                                                     + (self.d_inductance_H - self.q_inductance_H) * d_current_A))

    # Te = 1.5 p (lambda_f iq + (Ld - Lq) id iq)
    def _torque_Nm(self, d_current_A, q_current_A):
        return 1.5 * self.pole_pairs * (self.flux_linkage_Wb * q_current_A
                                        + (self.d_inductance_H - self.q_inductance_H) * d_current_A * q_current_A)

    # PMSM voltage equations in the rotor frame, explicit Euler: both derivatives use the old currents
    def _update_currents(self, vd_V, vq_V, dt_s):
        Rs, Ld, Lq, flux_Wb = self.phase_resistance_ohm, self.d_inductance_H, self.q_inductance_H, self.flux_linkage_Wb
        we_radps = self.electrical_speed_radps
        id_A, iq_A = self.d_current_A, self.q_current_A
        did_dt = (vd_V - Rs * id_A + we_radps * Lq * iq_A) / Ld
        diq_dt = (vq_V - Rs * iq_A - we_radps * (Ld * id_A + flux_Wb)) / Lq
        self.d_current_A = id_A + did_dt * dt_s
        self.q_current_A = iq_A + diq_dt * dt_s

    def _update_speed(self, torque_Nm, load_torque_Nm, damping_Nm_per_radps, friction_torque_Nm, dt_s):
        net_torque_Nm = torque_Nm - load_torque_Nm - damping_Nm_per_radps * self.speed_radps - friction_torque_Nm
        self.speed_radps += net_torque_Nm / self.rotor_inertia_kgm2 * dt_s

    # no current through open terminals (holds while the back-emf stays under what's left on the dc link).
    # the rotor keeps turning and the coolant keeps cooling the windings
    def _step_open_circuit(self, dt_s, speed_is_set, load_torque_Nm, damping_Nm_per_radps, friction_torque_Nm):
        self.d_current_A = 0.0
        self.q_current_A = 0.0
        self.angle_rad = (self.angle_rad + self.speed_radps * dt_s) % TWO_PI
        if not speed_is_set:
            self._update_speed(0.0, load_torque_Nm, damping_Nm_per_radps, friction_torque_Nm, dt_s)
        self.thermal._advance(0.0, dt_s)

        self.torque_Nm = 0.0
        self.electrical_power_W = 0.0
        self.copper_loss_W = 0.0
        self.average_d_current_A = 0.0
        self.average_q_current_A = 0.0
        self.average_d_voltage_V = 0.0
        self.average_q_voltage_V = 0.0
