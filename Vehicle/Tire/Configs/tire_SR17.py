from Vehicle.Tire.TireConfig import TireConfig

# dugoff tire config, values from nelson's TTC data (Configs/tiretesting2.py on VehSim-1)
# 16" R20, 4 deg static camber, 8 psi, fit at Fz = 667 N, no load sensitivity in mu yet
tire_SR17 = TireConfig(
    radius_m=0.19812,
    longitudinal_stiffness_per_load=41.4, #from Tejas calcs
    lateral_stiffness_per_load=43.3, #from Tejas calcs
    tireroadfriction=1.59, #from Tejas calcs
)
