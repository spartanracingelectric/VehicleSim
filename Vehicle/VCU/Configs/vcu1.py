from Vehicle.VCU.VCUConfig import VCUConfig
from Vehicle.Motor.Configs.amkDd5 import amk_dd5


def vcu1(**overrides):
    """A new stand-in VCU. Keyword arguments replace parameters below."""
    motor = amk_dd5()
    parameters = dict(
        loop_period_s=0.01,             # VCU loop runs every 10 ms
        # 100% pedal = the current that makes the AMK's max torque (21 Nm -> 95.6 A with id = 0)
        # TODO: the real firmware's full-pedal current (76.3 A in the SIL tests)
        max_current_request_A=motor.q_current_for_torque_A(motor.peak_torque_Nm),
    )
    parameters.update(overrides)
    return VCUConfig(**parameters)
