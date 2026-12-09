"""Zero-inflated area likelihood: an object's mask area is 0 or a real number."""

from __future__ import annotations

import math


def _sigmoid(x: float) -> float:
    if x > 30:
        return 1.0
    if x < -30:
        return 0.0
    return 1.0 / (1.0 + math.exp(-x))


def presence_probability(
    area_px: float,
    ref_area_px: float,
    frame_area: float,
    prev: float | None = None,
) -> float:
    """P(object present | observed mask area).

    absent:  A ~ Exponential(noise_floor)
    present: A ~ LogNormal(log(ref_area), sigma=1.4)
    """
    area = max(0.0, float(area_px))
    ref = max(1.0, float(ref_area_px))
    noise = max(64.0, 0.001 * float(frame_area))

    if area < 1.0:
        llr = -25.0
    else:
        ll_absent = -area / noise - math.log(noise)
        sigma = 1.4
        mu = math.log(ref)
        ll_present = -0.5 * ((math.log(area) - mu) / sigma) ** 2 - math.log(
            area * sigma * math.sqrt(2.0 * math.pi)
        )
        llr = ll_present - ll_absent

    if prev is not None:
        p = min(max(float(prev), 1e-4), 1.0 - 1e-4)
        llr = 0.65 * math.log(p / (1.0 - p)) + 0.7 * llr

    prob = _sigmoid(llr)
    if area < noise * 0.5:
        prob = min(prob, 0.02)
    return float(min(max(prob, 0.0), 1.0))
