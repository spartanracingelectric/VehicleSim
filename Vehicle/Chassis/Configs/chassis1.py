from Vehicle.Chassis.ChassisConfig import ChassisConfig

# track, roll split and yaw inertia are from SR18_skidpad.py (measured)
# TODO: mass is 254.9 kg here vs 277.6 in SR18_skidpad, neither has the driver. team decision
# TODO: no downforce on this path yet
chassis1 = ChassisConfig(
    drag_area_m2=1.2,                   # TODO: placeholder, aero1 says Cd*A = 1.7632
    rolling_resistance_coeff=0.015,     # matches SR18_skidpad
    wheelbase_m=1.53924,                # TODO: from tejas's SR_17, SR18_skidpad says 1.530
    cg_height_m=0.312941529,            # TODO: same as above, SR18_skidpad says 0.303
    rear_weight_fraction=0.509,         # TODO: same as above, SR18_skidpad says 0.477
    wheel_inertia_kgm2=0.225,           # matches SR18_skidpad
    track_front_m=1.219,                # SR18_skidpad
    track_rear_m=1.194,                 # SR18_skidpad
    roll_stiffness_front_fraction=0.413,  # SR18_skidpad front_lateral_transfer
    yaw_inertia_kgm2=115.0,             # SR18_skidpad, still marked verify there
)
