"""SR custom inverter running VESC firmware (SR-Custom-Inverter-FW), one per AMK motor."""
from Vehicle.Inverter.inverterFunctions import Inverter


def vesc_sr_inverter(motor, **overrides) -> Inverter:
    """A new SR inverter set up for `motor`. Keyword arguments replace parameters below.

    Copies the motor's inductances, flux linkage and pole count into the inverter, the way VESC Tool's motor
    detection fills in the firmware's motor config. Only the motor's parameters are read.

    Anything not set here is the firmware's compiled-in default (see Inverter): 26 kHz zero-vector frequency
    sampled in both zero vectors (13 kHz switching, 26 kHz current loop), 590 V max, 180 A absolute fault,
    max duty 0.95, 100k erpm (= 20 000 rpm with 5 pole pairs) fading from 80 %, 60 A battery current per
    inverter (hw_SRINVERTER.h). What's set below is what VESC Tool would need for the AMK, with the firmware
    default in each comment.
    TODO: swap in what actually gets flashed
    """
    parameters = dict(
        efficiency=0.97,    # PLACEHOLDER: replace with the real inverter's efficiency

        # default 60 A. The AMK takes 105 A rms = 148.5 A peak (for up to 1.24 s)
        current_max_A=148.5,
        current_min_A=-148.5,

        # default Kp 0.03, Ki 50. Motor detection sets Kp = L * bw and Ki = R * bw (default time constant
        # 1000 us), with L = (Ld + Lq) / 2 = 0.18 mH and R = 0.0675 ohm for the AMK
        current_kp_V_per_A=0.18,
        current_ki_V_per_As=67.5,

        # default off. Without it the integrator has to build up the back-emf itself and the cross terms
        # (we * L = 0.75 ohm at 6000 rpm) are 4x Kp, so iq rings far past the request
        # (tests/test_vesc_inverter.py)
        decoupling="cross_bemf",

        # default 0 A = no field weakening. The AMK allows 35 A rms "magn. current Im" = 49.5 A peak
        field_weakening_current_max_A=49.5,

        motor_d_inductance_H=motor.d_inductance_H,
        motor_q_inductance_H=motor.q_inductance_H,
        motor_flux_linkage_Wb=motor.flux_linkage_Wb,
        motor_pole_count=motor.pole_count,
    )
    parameters.update(overrides)
    return Inverter(**parameters)
