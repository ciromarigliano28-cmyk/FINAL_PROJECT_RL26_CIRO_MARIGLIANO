"""Outer geometric velocity law for the simulated return-bay descent.

Inputs use metres except margins_mm. The caller verifies measurement freshness
and the hard 2 mm margin before publishing these arm-frame velocities.
"""
import math


def descent_velocity(low, margins_mm, shift):
    values = [low, *margins_mm, *shift]
    if not all(math.isfinite(value) for value in values):
        raise ValueError('Nonfinite continuous descent geometry')
    if min(margins_mm) < 2.0:
        raise ValueError('Continuous descent requires at least 2 mm margin')
    vx, vy = 0.8 * shift[0], 0.8 * shift[1]
    scale = min(1.0, 0.004 / max(math.hypot(vx, vy), 1e-9))
    margin_scale = max(0.0, min(1.0, (min(margins_mm) - 2.0) / 0.8))
    vz = -min(0.015, max(0.0, 0.8 * (low - 0.003))) * margin_scale
    return vx * scale, vy * scale, vz
