"""SR18 four-wheel chassis for the electrical car. Values are the electrical car's earlier chassis1 where it had them,
the planar car's (VehicleConfigs/SR18_skidpad.py) for what chassis1 didn't model (tracks, yaw, left/right load split)."""
from copy import deepcopy

from Vehicle.Aero.AeroConfig import AeroConfig
from Vehicle.Chassis.chassisFunctions import Chassis
from Vehicle.Steering.SteeringConfig import SteeringConfig
from VehicleSim.Vehicle.Tire.Configs import tire_SR17


def sr17_chassis(*, mass_kg, driveline_inertia_kgm2, **overrides):
    """SR17 chassis configuration. mass_kg is the whole car (battery included); driveline_inertia_kgm2 is a drive motor's
    rotor as felt at its wheel (rotor inertia * gear ratio^2), so each wheel spins up with its motor on it.
    Keyword arguments replace parameters below."""
    parameters = dict(
        mass=mass_kg,
        rear_weight_distribution=0.577,     # taken from SR17 DDR
        cg_height=0.2618,                   # TODO: same as above
        wheelbase=1.5304,                   # TODO: same as above
        front_track=1.2192,                 # from the planar car
        rear_track=1.1938,                  # from the planar car
        front_lateral_transfer=0.44,        # from the planar car: front share of the left/right load transfer
        yaw_inertia=90.10,                  # CHECK
        wheel_radius=0.2032,
        wheel_inertia=0.225,                # PLACEHOLDER - STILL NEED
        driveline_inertia=driveline_inertia_kgm2,
        rolling_resistance=0.015,           # PLACEHOLDER - STILL NEED
        min_slip_speed=1.0,                 # PLACEHOLDER - STILL NEED
        tire=deepcopy(tire_SR17),
        # no downforce, as the electrical car had none. PLACEHOLDER: drag Cd * frontal area
        aero=AeroConfig(lift_area_m2=0.0, 
                        drag_area_m2=1.2, 
                        rear_downforce_fraction=0.5
                        ),
        steering=SteeringConfig(wheelbase_m=1.53924, 
                                track_m=1.219, 
                                ackerman_fraction=0.52
                                ),    # Ackermann as SR-17
    )
    parameters.update(overrides)
    return Chassis(**parameters)
