from Vehicle.Driver.DriverConfig import DriverConfig


def driver1(**overrides):
    """A new driver. Keyword arguments replace parameters below."""
    parameters = dict(
        mass_kg=70,    # PLACEHOLDER: with suit and helmet
    )
    parameters.update(overrides)
    return DriverConfig(**parameters)
