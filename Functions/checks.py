"""Argument checks shared by every part (docs/conventions.md, section 6)."""
import math


def require_finite(name, value):
    if not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number, got {value}")


def require_positive(name, value):
    if not value > 0:
        raise ValueError(f"{name} must be > 0, got {value}")


def require_positive_or_none(name, value):
    if value is not None and not value > 0:
        raise ValueError(f"{name} must be > 0 or None, got {value}")
