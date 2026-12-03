from Vehicle.Tire.BurckhardtR20TireConfig import BurckhardtR20TireConfig

# R20 with the burckhardt drop-off, use this one for launch / traction control
# TODO: grip scale 0.6 matches tire_r20.py, the class default is 0.65 (calibrated). team needs to pick one
tire_r20_burckhardt = BurckhardtR20TireConfig(
    radius_m=0.2032,
    psi=12.0,
    track_grip_scale=0.6,
    surface="dry_asphalt",
    align_peak_slip=False,   # True = drop-off starts at the R20's own peak
)
