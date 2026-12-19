"""Invert the OpenCV equidistant polynomial only on its central branch.

This module also runs in readers without NumPy or OpenCV. Isolate all extrema
of the derivative in theta squared, so a short fold cannot hide between samples.
"""

from __future__ import annotations

import math
from collections.abc import Iterable
from functools import lru_cache


def distorted_radius(coefficients: Iterable[float], theta: float) -> float:
    a, b, c, d = coefficients
    x = theta * theta
    return theta * (1 + x * (a + x * (b + x * (c + x * d))))


def _value(poly: tuple[float, ...], x: float) -> float:
    result = 0.0
    for a in reversed(poly):
        result = result * x + a
    return result


def _roots(poly: tuple[float, ...], end: float) -> list[float]:
    """Real roots on (0, end], bisecting each monotone interval."""
    while len(poly) > 1 and poly[-1] == 0:
        poly = poly[:-1]
    if len(poly) <= 1:
        return []
    derivative = tuple(i * c for i, c in enumerate(poly) if i)
    roots: list[float] = []
    left = 0.0
    for right in [*_roots(derivative, end), end]:
        start, stop = _value(poly, left), _value(poly, right)
        if not math.isfinite(start) or not math.isfinite(stop):
            return [0.0]
        if start * stop < 0:
            lo, hi = left, right
            for _ in range(60):
                mid = (lo + hi) / 2
                if _value(poly, mid) * start > 0:
                    lo = mid
                else:
                    hi = mid
            roots.append(hi)
        elif abs(stop) <= 1e-12:
            roots.append(right)
        left = right
    return roots


@lru_cache(maxsize=256)
def branch_end(coefficients: tuple[float, ...]) -> float:
    """First stationary incidence in radians, capped at the rear optical axis."""
    if len(coefficients) != 4 or not all(map(math.isfinite, coefficients)):
        raise ValueError("equidistant distortion needs four finite coefficients")
    a, b, c, d = coefficients
    roots = _roots((1.0, 3 * a, 5 * b, 7 * c, 9 * d), math.pi**2)
    return math.sqrt(roots[0]) if roots else math.pi


def incidence_angle(coefficients: Iterable[float], radius: float) -> float | None:
    """A normalized pixel radius has no stable inverse at or beyond the fold."""
    if not math.isfinite(radius) or radius < 0:
        return None
    d = tuple(float(c) for c in coefficients)
    hi = branch_end(d)
    bound = distorted_radius(d, hi)
    if not math.isfinite(bound) or radius >= bound:
        return None
    if radius == 0:
        return 0.0
    lo = 0.0
    for _ in range(50):
        mid = (lo + hi) / 2
        if distorted_radius(d, mid) < radius:
            lo = mid
        else:
            hi = mid
    return hi
