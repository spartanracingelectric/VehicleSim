"""SR custom inverter running VESC firmware (SR-Custom-Inverter-FW), one per AMK motor."""
from Vehicle.Inverter.inverterFunctions import Inverter


def vesc_sr_inverter_SR17(motor, **overrides) -> Inverter:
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
        efficiency=0.975,    # middle of effiency

        current_max_A=200, # continuous
        current_min_A=-40,

        current_kp_V_per_A=0.18, # PLACEHOLDER - using SR18 model's values
        current_ki_V_per_As=67.5, # PLACEHOLDER - using SR18 model's values

        decoupling="cross_bemf", # check this

        field_weakening_current_max_A=49.5, # PLACEHOLDER - using SR18 model's values

        motor_d_inductance_H=motor.d_inductance_H,
        motor_q_inductance_H=motor.q_inductance_H,
        motor_flux_linkage_Wb=motor.flux_linkage_Wb,
        motor_pole_count=motor.pole_count,
    )
    parameters.update(overrides)
    return Inverter(**parameters)
