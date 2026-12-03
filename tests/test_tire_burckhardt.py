"""burckhardt falloff tire in Vehicle/Tire/BurckhardtR20TireConfig.py.
mu(s) = c1 (1 - exp(-c2 s)) - c3 s, peaks where c1 c2 exp(-c2 s) = c3
"""
import math

import pytest

from Vehicle.Tire.BurckhardtR20TireConfig import (
    SURFACES, BurckhardtR20TireConfig, burckhardt_mu, burckhardt_peak,
)
from Vehicle.Tire.PacejkaR20TireConfig import PacejkaR20TireConfig

FZ = 667.0


def reference_mu(s, c1, c2, c3):
    return c1 * (1 - math.exp(-c2 * s)) - c3 * s


class TestPublishedCoefficients:
    @pytest.mark.parametrize("surface, expected_slip, expected_mu", [
        ("dry_asphalt", 0.170, 1.170),
        ("dry_concrete", 0.160, 1.090),
    ])
    def test_peak_matches_published_values(self, surface, expected_slip, expected_mu):
        slip, mu = burckhardt_peak(*SURFACES[surface])
        assert slip == pytest.approx(expected_slip, abs=5e-4)
        assert mu == pytest.approx(expected_mu, abs=5e-4)

    def test_mu_matches_closed_form(self):
        for surface, (c1, c2, c3) in SURFACES.items():
            for s in (0.0, 0.02, 0.1, 0.17, 0.4, 1.0):
                assert burckhardt_mu(s, c1, c2, c3) == pytest.approx(reference_mu(s, c1, c2, c3))

    def test_peak_is_a_real_maximum(self):
        for surface, coeffs in SURFACES.items():
            slip_peak, mu_peak = burckhardt_peak(*coeffs)
            for offset in (-0.02, -0.005, 0.005, 0.02):
                assert burckhardt_mu(slip_peak + offset, *coeffs) <= mu_peak


class TestSlideTable:
    # the spin penalty table from the launch control slide, only matches with the default align_peak_slip=False

    SLIDE = {
        # slip: (asphalt % of peak force, concrete % of peak force)
        0.105: (100.0, 100.0),
        0.14: (100.0, 100.0),
        0.2: (99.6, 99.3),
        0.3: (96.0, 95.0),
        0.5: (87.2, 85.2),
        0.75: (76.1, 72.9),
        1.0: (65.0, 60.6),
        5.0: (65.0, 60.6),
    }

    @pytest.mark.parametrize("slip, expected", sorted(SLIDE.items()))
    def test_fade_matches_slide(self, slip, expected):
        asphalt = BurckhardtR20TireConfig(surface="dry_asphalt")
        concrete = BurckhardtR20TireConfig(surface="dry_concrete")
        assert 100 * asphalt.fade(slip) == pytest.approx(expected[0], abs=0.05)
        assert 100 * concrete.fade(slip) == pytest.approx(expected[1], abs=0.05)

    def test_penalty_holds_below_the_burckhardt_peak(self):
        tire = BurckhardtR20TireConfig(surface="dry_asphalt")
        for slip in (0.0, 0.05, 0.105, 0.14, 0.169):
            assert tire.fade(slip) == 1.0

    def test_penalty_applies_above_the_peak(self):
        tire = BurckhardtR20TireConfig(surface="dry_asphalt")
        previous = 1.0
        for slip in (0.18, 0.2, 0.3, 0.5, 0.75, 1.0):
            current = tire.fade(slip)
            assert current < previous
            previous = current

    def test_fade_frozen_past_full_slide(self):
        tire = BurckhardtR20TireConfig(surface="dry_asphalt")
        assert tire.fade(5.0) == pytest.approx(tire.fade(1.0))
        assert tire.fade(50.0) == pytest.approx(tire.fade(1.0))

    def test_fade_is_symmetric_in_sign(self):
        tire = BurckhardtR20TireConfig(surface="dry_asphalt")
        for slip in (0.2, 0.5, 1.0):
            assert tire.fade(-slip) == pytest.approx(tire.fade(slip))


class TestGripLevelIsNotOverwritten:
    # burckhardt only gives the falloff shape, the grip level stays the TTC-fitted R20's

    def test_force_below_peak_is_identical_to_plain_pacejka(self):
        plain = PacejkaR20TireConfig(psi=12.0, track_grip_scale=0.6)
        faded = BurckhardtR20TireConfig(psi=12.0, track_grip_scale=0.6)
        for slip in (0.0, 0.02, 0.05, 0.08, 0.1):
            assert faded.calculateForces(FZ, slip, 0.0)[0] == pytest.approx(
                plain.calculateForces(FZ, slip, 0.0)[0])

    def test_peak_force_is_the_r20s_not_burckhardts(self):
        faded = BurckhardtR20TireConfig(psi=12.0, track_grip_scale=0.6)
        peak_N = max(faded.getLongitudinalCurve_N(FZ, [i / 1000 for i in range(1, 1000)]))
        mu_effective = peak_N / FZ
        # the R20 fit at this psi/scale, nowhere near dry asphalt's 1.17
        assert mu_effective == pytest.approx(1.354, abs=0.02)
        assert mu_effective > 1.25

    def test_lateral_is_untouched(self):
        plain = PacejkaR20TireConfig(psi=12.0, track_grip_scale=0.6)
        faded = BurckhardtR20TireConfig(psi=12.0, track_grip_scale=0.6)
        for angle_deg in (1.0, 5.0, 10.0, 20.0, 40.0):
            angle = math.radians(angle_deg)
            assert faded.calculateForces(FZ, 0.0, angle)[1] == pytest.approx(
                plain.calculateForces(FZ, 0.0, angle)[1])


class TestPeakSlipAlignment:
    def test_unaligned_has_a_plateau_between_the_two_peaks(self):
        tire = BurckhardtR20TireConfig(psi=12.0, track_grip_scale=0.6, align_peak_slip=False)
        pacejka_peak = tire.getPacejkaPeakSlip(FZ)
        assert 0.10 < pacejka_peak < 0.14           # the slide's quoted peak slip range
        assert pacejka_peak < tire.fade_start_slip  # ... and it sits below Burckhardt's 0.17
        at_peak = tire.calculateForces(FZ, pacejka_peak, 0.0)[0]
        at_burckhardt_peak = tire.calculateForces(FZ, tire.fade_start_slip, 0.0)[0]
        assert at_burckhardt_peak == pytest.approx(at_peak, rel=1e-6)

    def test_aligned_starts_falling_at_the_pacejka_peak(self):
        tire = BurckhardtR20TireConfig(psi=12.0, track_grip_scale=0.6, align_peak_slip=True)
        pacejka_peak = tire.getPacejkaPeakSlip(FZ)
        at_peak = tire.calculateForces(FZ, pacejka_peak, 0.0)[0]
        beyond = tire.calculateForces(FZ, pacejka_peak + 0.03, 0.0)[0]
        assert beyond < at_peak

    def test_aligned_requires_a_load(self):
        tire = BurckhardtR20TireConfig(align_peak_slip=True)
        with pytest.raises(ValueError):
            tire.fade(0.5)


class TestOptimalSlip:
    def test_optimum_sits_at_the_pacejka_peak(self):
        tire = BurckhardtR20TireConfig(psi=12.0, track_grip_scale=0.6)
        assert tire.getOptimalSlipRatio(FZ) == pytest.approx(tire.getPacejkaPeakSlip(FZ), abs=0.01)

    def test_optimum_is_in_the_published_range(self):
        tire = BurckhardtR20TireConfig(psi=12.0, track_grip_scale=0.6)
        for fz in (300.0, 500.0, 667.0, 900.0, 1200.0):
            assert 0.08 < tire.getOptimalSlipRatio(fz) < 0.16

    def test_no_load_no_optimum(self):
        tire = BurckhardtR20TireConfig()
        assert tire.getOptimalSlipRatio(0.0) == 0.0

    def test_force_actually_falls_off_past_the_optimum(self):
        # unlike dugoff / plain pacejka there's a real peak to aim at
        tire = BurckhardtR20TireConfig(psi=12.0, track_grip_scale=0.6)
        best = tire.getOptimalSlipRatio(FZ)
        peak_N = abs(tire.calculateForces(FZ, best, 0.0)[0])
        assert abs(tire.calculateForces(FZ, 0.5, 0.0)[0]) < 0.92 * peak_N
        assert abs(tire.calculateForces(FZ, 0.99, 0.0)[0]) < 0.70 * peak_N


class TestConstructorValidation:
    def test_rejects_unknown_surface(self):
        with pytest.raises(ValueError):
            BurckhardtR20TireConfig(surface="lava")

    def test_model_name_is_distinct(self):
        assert BurckhardtR20TireConfig().model_name == "pacejka_r20_burckhardt"

    def test_still_satisfies_the_tire_interface(self):
        tire = BurckhardtR20TireConfig()
        fx, fy = tire.calculateForces(FZ, 0.1, 0.05)
        assert math.isfinite(fx) and math.isfinite(fy)
        assert isinstance(tire.isAtGripLimit(), bool)
        assert tire.radius_m > 0

    def test_grip_limit_flags_past_the_peak(self):
        tire = BurckhardtR20TireConfig(psi=12.0, track_grip_scale=0.6)
        tire.calculateForces(FZ, 0.01, 0.0)
        assert not tire.isAtGripLimit()
        tire.calculateForces(FZ, 0.6, 0.0)
        assert tire.isAtGripLimit()
