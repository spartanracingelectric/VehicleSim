"""Supported electrical car. Every factory call owns its state."""
from Vehicle.VehicleFunctions import VehicleConfig
from Vehicle.Battery.Configs.sr17 import sr17
from Vehicle.BMS.Configs.bms1 import bms1, bms_SR17
from Vehicle.Brake.Configs.brake1 import brake1, brake_SR17
from Vehicle.Motor.Configs.motor_SR17 import motor_SR17
from Vehicle.Chassis.Configs.sr18Chassis import sr17_chassis
from Vehicle.Driver.Configs.driver1 import driver1
from Vehicle.Inverter.Configs.vescSrInverter import vesc_sr_inverter_SR17
from Vehicle.VCU.Configs.vcu1 import vcu1

GEAR_RATIO = 3.2    # for accel
MASS_WITHOUT_BATTERY = 333.7    # the car alone; the pack and the driver are added below

def create_sr17():
    """Create a fresh four-drive electrical car on the four-wheel chassis."""
    motors = [motor_SR17() for _ in range(4)]
    inverters = [vesc_sr_inverter_SR17(motor) for motor in motors]    # each copies its own motor's values
    battery = sr17()
    driver = driver1()
    # each motor's rotor turns GEAR_RATIO times faster than its wheel, so the wheel feels it as J * ratio^2
    chassis = sr17_chassis(mass_kg=MASS_WITHOUT_BATTERY + battery.mass_kg + driver.mass_kg,
                           driveline_inertia_kgm2=motors[0].rotor_inertia_kgm2 * GEAR_RATIO ** 2)
    return VehicleConfig(
        gear_ratio=GEAR_RATIO,
        battery=battery,
        bms=bms_SR17(),
        brake=brake_SR17(),
        chassis=chassis,
        driver=driver,
        vcu=vcu1(),
        motors=motors,
        inverters=inverters
    )
