"""Plan half-width used when a path is a kerb or body edge."""

from __future__ import annotations


def lateral_half_extent_m(vehicle) -> float:
    """Half-width of the body or the wheels, whichever sticks out further."""
    if vehicle is None:
        return 0.0
    segments = getattr(vehicle, "segments", None)
    if segments:
        bodies = [seg.body for seg in segments if getattr(seg, "body", None)]
    else:
        bodies = [
            body
            for body in (
                getattr(vehicle, "body", None),
                getattr(vehicle, "front_body", None),
                getattr(vehicle, "rear_body", None),
                *(getattr(vehicle, "body_segments", None) or []),
            )
            if body is not None
        ]
    half = 0.0
    for body in bodies:
        half = max(half, abs(float(getattr(body, "width", 0.0) or 0.0)) / 2.0)
        for _x, y in getattr(body, "polygon", None) or []:
            half = max(half, abs(float(y)))
    for axle in getattr(vehicle, "axles", None) or []:
        tyre = float(getattr(axle, "tyre_width", 0.0) or 0.0)
        half = max(half, 0.5 * float(axle.track_width) + 0.5 * tyre)
    return half
