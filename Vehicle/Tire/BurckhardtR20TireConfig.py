# R20 Pacejka with a Burckhardt grip drop-off past the peak (dugoff never peaks, plain R20 goes flat,
# so launch control had nothing to aim at). ported from Long Nguyen's VehSim-1 model (9b302f9),
# defaults reproduce his slide table.
#
#   burckhardt: mu(s) = c1 * (1 - exp(-c2 * s)) - c3 * s
#
# only the SHAPE of the drop-off comes from burckhardt (fade() = 1.0 at the peak), the grip level is
# still the R20 fit.
# align_peak_slip=False (Long's version): drop-off starts at burckhardt's 0.170, so it's flat from ~0.105
# align_peak_slip=True: drop-off starts at the R20's own peak
import math

import numpy as np

from Vehicle.Tire.PacejkaR20TireConfig import PacejkaR20TireConfig

# (c1, c2, c3) from the standard burckhardt table
SURFACES = {
    "dry_asphalt": (1.2801, 23.99, 0.52),      # peak mu 1.170 at s = 0.170
    "wet_asphalt": (0.857, 33.822, 0.347),     # peak mu 0.801 at s = 0.131
    "dry_concrete": (1.1973, 25.168, 0.5373),  # peak mu 1.090 at s = 0.160
    "wet_cobblestone": (0.4004, 33.708, 0.1204),
    "snow": (0.1946, 94.129, 0.0646),
    # TODO: gravel / PNR, no published row
}


def burckhardt_mu(slip, c1, c2, c3):
    return c1 * (1 - math.exp(-c2 * slip)) - c3 * slip


def burckhardt_peak(c1, c2, c3):
    # (slip at peak, mu at peak), from d(mu)/ds = 0
    slip_peak = math.log(c1 * c2 / c3) / c2
    return slip_peak, burckhardt_mu(slip_peak, c1, c2, c3)


class BurckhardtR20TireConfig(PacejkaR20TireConfig):
    model_name = "pacejka_r20_burckhardt"

    # past full sliding the curve keeps falling through zero, so hold it at slip 1.0
    MAX_FADE_SLIP = 1.0

    def __init__(self, radius_m=0.2032, psi=12.0, track_grip_scale=0.65,
                 surface="dry_asphalt", align_peak_slip=False):
        super().__init__(radius_m=radius_m, psi=psi, track_grip_scale=track_grip_scale)
        if surface not in SURFACES:
            raise ValueError(f"unknown surface {surface!r}, have {sorted(SURFACES)}")
        self.surface = surface
        self.align_peak_slip = bool(align_peak_slip)
        self.c1, self.c2, self.c3 = SURFACES[surface]
        self.fade_start_slip, self.peak_mu = burckhardt_peak(self.c1, self.c2, self.c3)
        self._past_peak = False

    def getPacejkaPeakSlip(self, fz):
        # slip ratio where the pacejka Fx curve peaks at this load (B changes with Fz, so not cached)
        C, c1, c2, c3, c4, _E = self.long_params
        D = c1 * fz + c2 * fz * fz
        K = c3 * fz + c4 * fz * fz
        D_safe = np.sign(D) * max(abs(D), 1.0) if D != 0 else 1.0
        B = K / (C * D_safe)
        return abs(self._x_peak_long / B) if B != 0 else float("inf")

    def fade(self, slip, fz=None):
        # fraction of peak force left at this slip, 1.0 = none lost. align_peak_slip needs fz
        s = min(abs(slip), self.MAX_FADE_SLIP)
        if self.align_peak_slip:
            if fz is None:
                raise ValueError("fz is required when align_peak_slip is on")
            pacejka_peak = self.getPacejkaPeakSlip(fz)
            if not math.isfinite(pacejka_peak) or pacejka_peak <= 0:
                return 1.0
            s = min(s * self.fade_start_slip / pacejka_peak, self.MAX_FADE_SLIP)
        if s <= self.fade_start_slip:
            return 1.0
        return burckhardt_mu(s, self.c1, self.c2, self.c3) / self.peak_mu

    def _pure(self, slip, fz, params, x_peak):
        # longitudinal only, lateral stays the R20 fit
        if params is not self.long_params:
            return super()._pure(slip, fz, params, x_peak)

        C, c1, c2, c3, c4, E = params
        D = c1 * fz + c2 * fz * fz
        K = c3 * fz + c4 * fz * fz
        D_safe = np.sign(D) * max(abs(D), 1.0) if D != 0 else 1.0
        B = K / (C * D_safe)
        x = B * slip
        if abs(x) <= x_peak:
            return D * self._shape(x, C, E)
        # past the peak: hold peak force and apply the drop-off
        self._past_peak = True
        return np.sign(x) * D * self._shape(x_peak, C, E) * self.fade(slip, fz)

    def calculateForces(self, Fz_N, slip_ratio, slip_angle_rad, dt_s=None):
        self._past_peak = False
        return super().calculateForces(Fz_N, slip_ratio, slip_angle_rad, dt_s=dt_s)

    def isAtGripLimit(self):
        return bool(self._past_peak or super().isAtGripLimit())

    def getOptimalSlipRatio(self, fz, search_max=1.0, points=4000):
        # slip ratio with the most |Fx| at this load, found by scanning the curve
        if fz <= 0:
            return 0.0
        slips = np.linspace(1e-4, search_max, points)
        forces = [abs(self._pure(float(s), fz, self.long_params, self._x_peak_long)) for s in slips]
        return float(slips[int(np.argmax(forces))])

    def getLongitudinalCurve_N(self, fz, slips):
        # |Fx| over a list of slip ratios at one load, for plotting
        return [abs(self._pure(float(s), fz, self.long_params, self._x_peak_long)) for s in slips]
