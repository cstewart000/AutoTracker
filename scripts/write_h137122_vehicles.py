"""Generate Powerlink A1-H-137122 typical transformer-transport vehicles.

Dimensions from Powerlink substation standard A1-H-137122 sheets 103, 106, 108
(sheet 102 is superseded). Values are millimetres on the drawings; stored in metres.
Prime-mover geometry is typical Australian heavy-haul (drawing: typical only).
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

OUT = Path(__file__).resolve().parent.parent / "vehicles"

AXLE_SP = 1.830  # 10/13/16-line groups @ 1830 mm
PM_FO = 1.40
PM_STEER = 0.0
PM_DRIVE = (-3.80, -5.30)
PM_FIFTH = -4.50
PM_REAR = -6.20
PM_W = 2.50
PM_TRACK = 2.05
PM_TYRE = 0.35
PM_STEER_DEG = 42.0
TRAILER_TYRE = 0.40
TRAILER_STEER_DEG = 35.0


def _el(parent, tag, text=None, **attrs):
    e = ET.SubElement(parent, tag, **{k: str(v) for k, v in attrs.items()})
    if text is not None:
        e.text = str(text)
    return e


def _axle(axles_el, index, pos, *, steer=False, track=2.05, tyre=0.35, max_steer=None, group=None):
    ax = _el(axles_el, "axle", index=str(index))
    _el(ax, "longitudinal_pos", f"{pos:.3f}")
    _el(ax, "is_steering", "true" if steer else "false")
    _el(ax, "track_width", f"{track:.3f}")
    _el(ax, "tyre_width", f"{tyre:.3f}")
    if max_steer is not None:
        _el(ax, "max_steer_angle_deg", f"{max_steer:.1f}")
    if group is not None:
        _el(ax, "steering_group", str(group))
    return ax


def _pm_axles(axles_el, index0=0):
    _axle(
        axles_el,
        index0,
        PM_STEER,
        steer=True,
        track=PM_TRACK,
        tyre=PM_TYRE,
        max_steer=PM_STEER_DEG,
        group=0,
    )
    i = index0 + 1
    for pos in PM_DRIVE:
        _axle(axles_el, i, pos, track=PM_TRACK, tyre=PM_TYRE, group=0)
        i += 1
    return i


def _group_axles(n: int, first: float, spacing: float = AXLE_SP) -> list[float]:
    return [first - i * spacing for i in range(n)]


def write_vehicle(
    filename: str,
    *,
    name: str,
    comment: str,
    sheet: str,
    arts: list[float],
    segments: list[tuple[float, float, float]],  # width, front_long, rear_long
    extra_axles: list[dict],
    inverse_rear: bool,
    vertical: dict,
    notes: str,
):
    root = ET.Element("vehicle", name=name, version="1.0")
    root.append(ET.Comment(f" {comment} "))
    meta = _el(root, "metadata")
    _el(meta, "source", "Powerlink Queensland A1-H-137122")
    _el(meta, "units", "metres")
    _el(meta, "reference", f"A1-H-137122-{sheet}")
    _el(meta, "notes", notes)

    if inverse_rear:
        sg = _el(root, "steering_groups")
        _el(sg, "group", id="0", role="primary")
        g1 = _el(sg, "group", id="1", role="subordinate")
        g1.set("ref", "0")
        g1.set("inverse", "true")

    if arts:
        arts_el = _el(root, "articulations")
        for p in arts:
            _el(arts_el, "longitudinal_pos", f"{p:.3f}")

    segs_el = _el(root, "body_segments")
    for i, (w, fl, rl) in enumerate(segments):
        seg = _el(segs_el, "segment", index=str(i))
        _el(seg, "width", f"{w:.3f}")
        _el(seg, "front_longitudinal", f"{fl:.3f}")
        _el(seg, "rear_longitudinal", f"{rl:.3f}")

    axles_el = _el(root, "axles")
    nxt = _pm_axles(axles_el)
    for spec in extra_axles:
        _axle(axles_el, nxt, **spec)
        nxt += 1

    vp = _el(root, "vertical_profile")
    _el(vp, "wheel_radius_m", f"{vertical['wheel']:.2f}")
    _el(vp, "ground_clearance_m", f"{vertical['gc']:.2f}")
    _el(vp, "body_depth_m", f"{vertical['depth']:.2f}")
    _el(vp, "trailer_tangent_window_m", f"{vertical['window']:.1f}")

    ET.indent(root, space="  ")
    tree = ET.ElementTree(root)
    path = OUT / filename
    tree.write(path, encoding="utf-8", xml_declaration=True)
    print("wrote", path.name)


def main():
    # --- Type 1: two 10x8 bogies + beamset, 64.20 m typical, width 5.80 m beam ---
    t1_front = _group_axles(10, -8.00)
    t1_rear = _group_axles(10, -45.33)
    write_vehicle(
        "h137122_type1_10x8_beamset.xml",
        name="Powerlink Type 1 — 2×10×8 beamset (64.2 m)",
        comment="H-137122-103 TYPE 1: two 10×8 wheel trailers and beamset, 275/132 kV transformer",
        sheet="103",
        arts=[PM_FIFTH, t1_rear[0]],
        segments=[
            (PM_W, PM_FO, PM_FIFTH),
            (5.80, PM_FIFTH, t1_rear[0]),
            (4.90, t1_rear[0], t1_rear[-1] - 1.00),
        ],
        extra_axles=[
            {
                "pos": p,
                "steer": False,
                "track": 4.50,
                "tyre": TRAILER_TYRE,
                "max_steer": None,
                "group": 0,
            }
            for p in t1_front
        ]
        + [
            {
                "pos": p,
                "steer": True,
                "track": 4.50,
                "tyre": TRAILER_TYRE,
                "max_steer": TRAILER_STEER_DEG,
                "group": 1,
            }
            for p in t1_rear
        ],
        inverse_rear=True,
        vertical={"wheel": 0.55, "gc": 0.15, "depth": 0.40, "window": 10.0},
        notes=(
            "Overall 64200 mm typical. 10 axles @ 1830 mm each bogie. "
            "Beam width 5800 mm, bogie plan 4900 mm. Dual prime movers as required "
            "(front unit modelled; rear push optional). Min turning ~R13500/R20500/R27600. "
            "Min vertical curve beamset R400 m. Hydraulic lift +350/-250 mm."
        ),
    )

    # --- Type 2: 16x8 platform, 43.32 m overall, deck 29.25 m, width 4.90 m ---
    t2_ax = _group_axles(16, -8.00)  # last = -8 - 15*1.83 = -35.45
    t2_rear = t2_ax[-1] - 1.50  # 1.5 m rear overhang → overall 1.4+36.95=38.35; bump to 43.32
    # 43.32 overall, FO 1.40 → rear = 1.40-43.32 = -41.92
    t2_ax = _group_axles(16, -10.50)  # last = -10.50-27.45 = -37.95, OH 4.0 → -41.95
    write_vehicle(
        "h137122_type2_16x8_platform.xml",
        name="Powerlink Type 2 — 16×8 platform (43.3 m)",
        comment="H-137122-103 TYPE 2: 16×8 wheel platform trailer, 275/132 kV transformer",
        sheet="103",
        arts=[PM_FIFTH],
        segments=[
            (PM_W, PM_FO, PM_FIFTH),
            (4.90, PM_FIFTH, -41.92),
        ],
        extra_axles=[
            {
                "pos": p,
                "steer": i >= 12,
                "track": 4.00,
                "tyre": TRAILER_TYRE,
                "max_steer": TRAILER_STEER_DEG if i >= 12 else None,
                "group": 1 if i >= 12 else 0,
            }
            for i, p in enumerate(t2_ax)
        ],
        inverse_rear=True,
        vertical={"wheel": 0.55, "gc": 0.20, "depth": 0.45, "window": 12.0},
        notes=(
            "Overall 43320 mm typical, transformer/deck 29250 mm. 16 axles @ 1830 mm. "
            "Wheel track 4300 mm, body 4900 mm. Dual prime movers as required to pull/push. "
            "Min turning ~R15750/R26000. Deck height 1070 mm +325/-325. "
            "Min vertical crest R185 m, dip R236 m."
        ),
    )

    # --- Type 3: 10x8 platform, transformer 18.0 m, width 4.20 m ---
    t3_ax = _group_axles(10, -8.00)  # last -24.47
    write_vehicle(
        "h137122_type3_10x8_platform.xml",
        name="Powerlink Type 3 — 10×8 platform (18 m transformer)",
        comment="H-137122-106 TYPE 3: 10×8 wheel platform trailer, 132/66 or 33 kV transformer",
        sheet="106",
        arts=[PM_FIFTH],
        segments=[
            (PM_W, PM_FO, PM_FIFTH),
            (4.20, PM_FIFTH, t3_ax[-1] - 1.20),
        ],
        extra_axles=[
            {
                "pos": p,
                "steer": i >= 7,
                "track": 3.80,
                "tyre": TRAILER_TYRE,
                "max_steer": TRAILER_STEER_DEG if i >= 7 else None,
                "group": 1 if i >= 7 else 0,
            }
            for i, p in enumerate(t3_ax)
        ],
        inverse_rear=True,
        vertical={"wheel": 0.55, "gc": 0.20, "depth": 0.45, "window": 8.0},
        notes=(
            "Transformer 18000 mm on 10 axles @ 1830 mm. Body width 4200 mm. "
            "Min turning ~R7400/R15000/R18500. Min vertical ~R14–80 m (see sheet 106)."
        ),
    )

    # --- Type 4: 10x8 low loader + dolly, overall 31.20 m, transformer 18.30 m ---
    # 1250 mm fifth-to-dolly, 2310 mm dolly spread, then 10-line low loader
    dolly0 = PM_FIFTH - 1.250  # -5.75
    dolly1 = dolly0 - 2.310  # -8.06
    art_loader = dolly1 - 0.40  # -8.46 turntable
    t4_ax = _group_axles(10, art_loader - 1.50)  # first -9.96, last -26.43
    # overall 31.20, FO 1.40 → rear -29.80
    write_vehicle(
        "h137122_type4_10x8_lowloader.xml",
        name="Powerlink Type 4 — 10×8 low loader + dolly (31.2 m)",
        comment="H-137122-106 TYPE 4: 10×8 wheel low loader trailer with dolly, 132/66 or 33 kV transformer",
        sheet="106",
        arts=[PM_FIFTH, art_loader],
        segments=[
            (PM_W, PM_FO, PM_FIFTH),
            (2.50, PM_FIFTH, art_loader),
            (4.20, art_loader, -29.80),
        ],
        extra_axles=[
            {"pos": dolly0, "steer": False, "track": 2.05, "tyre": TRAILER_TYRE, "max_steer": None, "group": 0},
            {"pos": dolly1, "steer": False, "track": 2.05, "tyre": TRAILER_TYRE, "max_steer": None, "group": 0},
        ]
        + [
            {
                "pos": p,
                "steer": i >= 7,
                "track": 3.80,
                "tyre": TRAILER_TYRE,
                "max_steer": TRAILER_STEER_DEG if i >= 7 else None,
                "group": 1 if i >= 7 else 0,
            }
            for i, p in enumerate(t4_ax)
        ],
        inverse_rear=True,
        vertical={"wheel": 0.50, "gc": 0.10, "depth": 0.30, "window": 8.0},
        notes=(
            "Overall 31200 mm, transformer 18300 mm. Dolly 1250 mm + 2310 mm. "
            "10 axles @ 1830 mm. Min turning ~R12200/R18800/R20800."
        ),
    )

    # --- Type 5: 3x8 low loader + dolly, overall 19.60 m ---
    d0 = PM_FIFTH - 1.250
    d1 = d0 - 2.310
    art5 = d1 - 0.40
    t5_ax = _group_axles(3, art5 - 1.50)  # 3 axles @ 1830
    # overall 19.60, rear = 1.40-19.60 = -18.20
    write_vehicle(
        "h137122_type5_3x8_lowloader.xml",
        name="Powerlink Type 5 — 3×8 low loader + dolly (19.6 m)",
        comment="H-137122-106 TYPE 5: 3×8 wheel low loader trailer with dolly",
        sheet="106",
        arts=[PM_FIFTH, art5],
        segments=[
            (PM_W, PM_FO, PM_FIFTH),
            (2.50, PM_FIFTH, art5),
            (4.20, art5, -18.20),
        ],
        extra_axles=[
            {"pos": d0, "steer": False, "track": 2.05, "tyre": TRAILER_TYRE, "max_steer": None, "group": 0},
            {"pos": d1, "steer": False, "track": 2.05, "tyre": TRAILER_TYRE, "max_steer": None, "group": 0},
        ]
        + [
            {
                "pos": p,
                "steer": i == 2,
                "track": 3.80,
                "tyre": TRAILER_TYRE,
                "max_steer": TRAILER_STEER_DEG if i == 2 else None,
                "group": 1 if i == 2 else 0,
            }
            for i, p in enumerate(t5_ax)
        ],
        inverse_rear=True,
        vertical={"wheel": 0.50, "gc": 0.10, "depth": 0.30, "window": 4.0},
        notes=(
            "Overall 19600 mm typical. 3×8 wheel low loader with dolly. Body 4200 mm. "
            "Min turning ~R9000/R20000. Min vertical curve R14 m."
        ),
    )

    # --- Type 6: 14 m control building, 17.84 m × 4.1 m, combination ~21.1 m trailer ---
    # Model PM + 21.10 m trailer, building 17.84 × 4.10
    t6_first = -6.50
    t6_last = -20.50
    write_vehicle(
        "h137122_type6_control_building.xml",
        name="Powerlink Type 6 — 14 m control building (17.84×4.1 m)",
        comment="H-137122-106 TYPE 6: 14 m control building vehicle and trailer",
        sheet="106",
        arts=[PM_FIFTH],
        segments=[
            (PM_W, PM_FO, PM_FIFTH),
            (4.10, PM_FIFTH, -21.10 + PM_FO),  # rear at 1.40-21.10 = -19.70 if 21100 is combination
        ],
        extra_axles=[
            {"pos": -7.00, "steer": False, "track": 2.45, "tyre": 0.35, "max_steer": None, "group": 0},
            {"pos": -12.50, "steer": False, "track": 2.45, "tyre": 0.35, "max_steer": None, "group": 0},
            {"pos": -14.00, "steer": False, "track": 2.45, "tyre": 0.35, "max_steer": None, "group": 0},
            {
                "pos": -18.50,
                "steer": True,
                "track": 2.45,
                "tyre": 0.35,
                "max_steer": TRAILER_STEER_DEG,
                "group": 1,
            },
        ],
        inverse_rear=True,
        vertical={"wheel": 0.50, "gc": 0.25, "depth": 0.40, "window": 6.0},
        notes=(
            "Control building 17.84 m × 4.1 m; combination 21100 mm typical. "
            "Min turning ~R11000/R20500. Min vertical crest R140 m."
        ),
    )

    # --- Type 7: two 13x8 bogies + beamset, 74.66 m typical ---
    t7_front = _group_axles(13, -8.00)  # last = -8 - 12*1.83 = -29.96
    t7_rear = _group_axles(13, -51.00)  # last = -51 - 21.96 = -72.96 too long
    # overall 74.66, FO 1.40 → rear -73.26
    # front last -29.96, rear last -72.26 (1.0 OH), rear first = -72.26+21.96 = -50.30
    t7_rear = _group_axles(13, -50.30)
    write_vehicle(
        "h137122_type7_13x8_beamset.xml",
        name="Powerlink Type 7 — 2×13×8 beamset (74.7 m)",
        comment="H-137122-108: two 13×8 wheel trailers and beamset, 275/132 kV transformer",
        sheet="108",
        arts=[PM_FIFTH, t7_rear[0]],
        segments=[
            (PM_W, PM_FO, PM_FIFTH),
            (5.80, PM_FIFTH, t7_rear[0]),
            (4.90, t7_rear[0], t7_rear[-1] - 1.00),
        ],
        extra_axles=[
            {
                "pos": p,
                "steer": False,
                "track": 4.00,
                "tyre": TRAILER_TYRE,
                "max_steer": None,
                "group": 0,
            }
            for p in t7_front
        ]
        + [
            {
                "pos": p,
                "steer": True,
                "track": 4.00,
                "tyre": TRAILER_TYRE,
                "max_steer": TRAILER_STEER_DEG,
                "group": 1,
            }
            for p in t7_rear
        ],
        inverse_rear=True,
        vertical={"wheel": 0.55, "gc": 0.15, "depth": 0.40, "window": 12.0},
        notes=(
            "Overall 74660 mm typical. 13 axles @ 1830 mm each bogie. "
            "Wheel track 4300 mm. Dual prime movers as required. "
            "Min turning ~R19000/R26000/R35000. Min vertical beamset R400–600 m. "
            "Hydraulic lift +350/-250 mm."
        ),
    )


if __name__ == "__main__":
    main()
