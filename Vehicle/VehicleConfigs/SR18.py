"""Supported electrical car. Every factory call owns its state."""
from Vehicle.VehicleFunctions import VehicleConfig
from Vehicle.Battery.Configs.sr17 import sr17
from Vehicle.BMS.Configs.bms1 import bms1
from Vehicle.Brake.Configs.brake1 import brake1
from Vehicle.Chassis.Configs.sr18Chassis import sr18_chassis
from Vehicle.Driver.Configs.driver1 import driver1
from Vehicle.Inverter.Configs.vescSrInverter import vesc_sr_inverter
from Vehicle.Motor.Configs.amkDd5 import amk_dd5
from Vehicle.VCU.Configs.vcu1 import vcu1

GEAR_RATIO = 11.81    # motor turns per wheel turn. The only place SR18's ratio is written
MASS_WITHOUT_BATTERY = 204.1    # the car alone; the pack and the driver are added below

def create_sr18():
    """Create a fresh four-drive electrical car on the four-wheel chassis."""
    motors = [amk_dd5() for _ in range(4)]
    inverters = [vesc_sr_inverter(motor) for motor in motors]    # each copies its own motor's values
    battery = sr17()
    driver = driver1()
    # each motor's rotor turns GEAR_RATIO times faster than its wheel, so the wheel feels it as J * ratio^2
    chassis = sr18_chassis(mass_kg=MASS_WITHOUT_BATTERY + battery.mass_kg + driver.mass_kg,
                           driveline_inertia_kgm2=motors[0].rotor_inertia_kgm2 * GEAR_RATIO ** 2)
    return VehicleConfig(
        gear_ratio=GEAR_RATIO,
        battery=battery,
        bms=bms1(),
        brake=brake1(),
        chassis=chassis,
        driver=driver,
        vcu=vcu1(),
        motors=motors,
        inverters=inverters
    )
