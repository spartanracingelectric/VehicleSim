from Vehicle.Brake.BrakeConfig import BrakeConfig

# TODO: every number here is a placeholder (typical FSAE hardware), replace with SR17's real brake parts
# picked so the fronts lock before the rears (~50% vs ~65% pedal on tire1), rears locking first spins the car
def brake_SR17(**overrides):
    """SR17 brake configuration. Keyword arguments replace parameters below."""
    parameters = dict(
        mass_kg=10,   # STILL NEED
        max_pedal_force_N=600.0,                  
        pedal_ratio=5.2,                    
        front_bias=0.6587,                        
        front_master_cylinder_bore_m=0.0158,   
        rear_master_cylinder_bore_m=0.0254,    
        front_caliper_piston_diameter_m=0.03175,
        front_caliper_pistons_per_side=1,   # CHECK     
        rear_caliper_piston_diameter_m=0.03175,
        rear_caliper_pistons_per_side=1,    # CHECK  
        pad_mu=0.5,
        front_rotor_radius_m=0.081788,          
        rear_rotor_radius_m=0.081788,
    )
    parameters.update(overrides)
    return BrakeConfig(**parameters)
