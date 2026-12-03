"""One classic Runge-Kutta (RK4) step, for the planar chassis equations."""
from Vehicle.Chassis.chassisFunctions import derivatives


def rk4_step(state, car, dt_s, derivatives_function=derivatives, **inputs):
    """Advance state by dt_s, holding the inputs (derivatives()'s keyword arguments) over the step.

    Evaluates the rates four times: at the start, twice halfway (from each previous estimate) and at the end,
    then moves by their weighted average. Returns the new state and the outputs from the start of the step.
    """
    def moved(rates, fraction):
        return [value + fraction * dt_s * rate for value, rate in zip(state, rates)]

    rates_start, outputs = derivatives_function(state, car, **inputs)
    rates_half_1, _ = derivatives_function(moved(rates_start, 0.5), car, **inputs)
    rates_half_2, _ = derivatives_function(moved(rates_half_1, 0.5), car, **inputs)
    rates_end, _ = derivatives_function(moved(rates_half_2, 1.0), car, **inputs)

    new_state = [value + (dt_s / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4)
                 for value, k1, k2, k3, k4 in zip(state, rates_start, rates_half_1, rates_half_2, rates_end)]
    return new_state, outputs
