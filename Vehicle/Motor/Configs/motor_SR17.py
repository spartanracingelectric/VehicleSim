"""AMK DD5-14-10-POW (Formula Student). Values from amk_motor_datasheet.pdf in this folder."""
from Vehicle.Motor.motorFunctions import Motor


def motor_SR17(**overrides) -> Motor:
    """A new AMK DD5. Keyword arguments replace parameters below, e.g. amk_dd5(max_substep_s=2e-6)."""
    parameters = dict(
        # the datasheet gives terminal-to-terminal Rtt = 0.135 ohm, per phase is half
        phase_resistance_ohm=0.00695,
        # the datasheet lists Lq 0.12 / Ld 0.24 mH, but its torque-speed curves only fit the other way round
        # (Lq 0.24: ~1 Nm rms off the curves, Lq 0.12: 4.4 Nm off), and Lq > Ld is normal for this kind of motor
        d_inductance_H=0.0000751,
        q_inductance_H=0.0000773,
        # from ke = 18.8 V/1000 rpm (line rms): gives the datasheet's 19000 rpm zero-torque speed at 500 V
        # (Kt would give 0.0245 Wb, but that back-emf is 16% too low)
        flux_linkage_Wb=0.042, 
        pole_count=10,  # 10 pairs
        rotor_inertia_kgm2=1.0493,
        peak_torque_Nm=220.0,
        torque_constant_Nm_per_Arms=0.64,
        max_current_Arms=360.0,         
        max_speed_rpm=5500.0,
        field_weakening_current_Arms=35.0,    # PLACEHOLDER - STILL NEED
        # datasheet duty "S1 dT=100K": at the continuous stall current (53.1 Arms) the windings settle 100 K over
        # the coolant. Copper loss there = 3 * Rs * I^2 = 3 * 0.0675 * 53.1^2 = 571 W (at stall, so no core loss
        # in that rating), so Rth = 100 / 571. Rs is fixed in this model: if Rs ever rises with temperature, this
        # has to drop to ~0.126 (the same 53.1 A makes ~794 W once the copper is at 125 C)
        thermal_resistance_KpW=0.175,      # PLACEHOLDER - STILL NEED
        # PLACEHOLDER: not on the datasheet. A guess from the copper and stator iron in a 3.55 kg motor
        # (somewhere in 200-800 J/K), giving a 70 s time constant. Fit it from a dyno heat-up or a log with the
        # inverter's motor temperature (KTY84): time to 63% of the rise = Rth * Cth
        heat_capacity_JpK=400.0, # PLACEHOLDER - STILL NEED
        coolant_temp_C=50.0,
    )
    parameters.update(overrides)
    return Motor(**parameters)
