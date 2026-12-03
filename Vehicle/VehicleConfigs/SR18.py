"""Supported longitudinal electrical car. Every factory call owns its state."""
from copy import deepcopy
from Vehicle.VehicleConfig import VehicleConfig
from Vehicle.Battery.Configs.sr17 import sr17
from Vehicle.BMS.Configs.bms1 import bms1
from Vehicle.Brake.Configs.brake1 import brake1
from Vehicle.Chassis.Configs.chassis1 import chassis1
from Vehicle.Inverter.Configs.vescSrInverter import vesc_sr_inverter
from Vehicle.Motor.Configs.amkDd5 import amk_dd5
from Vehicle.Tire.Configs.tire1 import tire1
from Vehicle.VCU.Configs.vcu1 import vcu1


def create_sr18():
    """Create a fresh four-drive electrical car with the longitudinal chassis."""
    motors = [amk_dd5() for _ in range(4)]
    return VehicleConfig(
        mass_without_battery_kg=204.1, gear_ratio=11.81,
        battery=deepcopy(sr17), bms=deepcopy(bms1), brake=deepcopy(brake1), chassis=deepcopy(chassis1),
        tire=deepcopy(tire1), vcu=deepcopy(vcu1),
        motors=motors, inverters=[vesc_sr_inverter(motor) for motor in motors],
    )
