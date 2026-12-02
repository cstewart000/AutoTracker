"""Join offset pieces and warn when the parallel curve is uneven."""

from __future__ import annotations

from shapely.geometry import LineString


def join_offset_spans(spans, source: LineString, distance: float, warns: list[str], warn) -> list:
    """Stitch chainage-ordered pieces. ``warn(msg)`` records a user warning."""
    spans.sort(key=lambda item: (item[0], -item[1]))
    chosen: list = []
    covered = -1.0
    for _s0, s1, coords in spans:
        if s1 <= covered + 0.05:
            continue
        chosen.append(coords)
        covered = max(covered, s1)
    merged: list = []
    joined = False
    for coords in chosen:
        if not merged:
            merged = list(coords)
            continue
        gap = (coords[0][0] - merged[-1][0]) ** 2 + (coords[0][1] - merged[-1][1]) ** 2
        merged.extend(coords if gap > 1e-8 else coords[1:])
        joined = joined or gap > 1e-8
    if joined:
        warn(warns, "The offset curve broke into separate pieces and was joined in the direction of travel.")
    out = LineString(merged)
    samples = [source.distance(out.interpolate(i / 8, normalized=True)) for i in range(9)]
    median = sorted(samples)[4]
    target = abs(float(distance))
    if abs(median - target) > max(0.05, 0.15 * target):
        warn(
            warns,
            f"Parallel offset is uneven (median {median:.2f} m, requested {target:.2f} m), "
            "usually where a bend collapsed or the path crosses itself.",
        )
    if covered < 0.5 * source.length:
        warn(warns, "The offset only covers part of the path. Check the result before relying on it.")
    if not out.is_simple:
        warn(warns, "The offset curve still crosses itself. Review it before relying on it.")
    return merged
