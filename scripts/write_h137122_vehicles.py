"""Generate Powerlink A1-H-137122 typical transformer-transport vehicles.

Dimensions from Powerlink substation standard A1-H-137122 sheets 103, 106, 108
(sheet 102 is superseded). Values are millimetres on the drawings; stored in metres.

Bodies are split the way the elevations are drawn:
  prime mover → drawbar/gooseneck linkage (hinge at the hitch, rigid into the next
  body) → trailer / dolly → (beamset: beam on turntables) → rear bogie.

Prime-mover geometry is typical Australian heavy-haul (drawing: typical only).
The turning diagrams show one prime mover; extra pull/push units are omitted.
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
LINK_W = 0.45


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


def _axle_group_centre(positions: list[float]) -> float:
    return 0.5 * (positions[0] + positions[-1])


def _path_groups(n_trailers: int) -> tuple[list[dict], list[tuple[int, int]]]:
    """Primary group 0 plus a path-tracking front/rear pair per trailer."""
    groups = [{"id": 0, "role": "primary"}]
    ids: list[tuple[int, int]] = []
    gid = 2
    for _ in range(n_trailers):
        groups.append({"id": gid, "role": "path"})
        groups.append({"id": gid + 1, "role": "path"})
        ids.append((gid, gid + 1))
        gid += 2
    return groups, ids


def _split_trailer_axles(
    positions: list[float],
    *,
    track: float,
    tyre: float,
    max_steer: float,
    gid_front: int,
    gid_rear: int,
) -> list[dict]:
    """Independent front/rear path-steer groups on one trailer (or dolly)."""
    n = len(positions)
    mid = max(1, n // 2)
    out = []
    for i, p in enumerate(positions):
        gid = gid_front if i < mid else gid_rear
        out.append(
            {
                "pos": p,
                "steer": True,
                "track": track,
                "tyre": tyre,
                "max_steer": max_steer,
                "group": gid,
            }
        )
    return out


def _rect_profile(x0: float, x1: float, z0: float, z1: float) -> list[tuple[float, float]]:
    lo, hi = (x0, x1) if x0 <= x1 else (x1, x0)
    return [(lo, z0), (lo, z1), (hi, z1), (hi, z0)]


def write_vehicle(
    filename: str,
    *,
    name: str,
    comment: str,
    sheet: str,
    joints: list[tuple[float, str]],
    segments: list[dict],
    extra_axles: list[dict],
    steering_groups: list[dict] | None,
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

    if steering_groups:
        sg = _el(root, "steering_groups")
        for g in steering_groups:
            el = _el(sg, "group", id=str(g["id"]), role=g.get("role", "primary"))
            if g.get("ref") is not None:
                el.set("ref", str(g["ref"]))
            if g.get("inverse"):
                el.set("inverse", "true")

    if joints:
        arts_el = _el(root, "articulations")
        for pos, jtype in joints:
            el = _el(arts_el, "longitudinal_pos", f"{pos:.3f}")
            if jtype and jtype != "hinge":
                el.set("type", jtype)

    segs_el = _el(root, "body_segments")
    for i, s in enumerate(segments):
        attrs = {"index": str(i)}
        if s.get("role"):
            attrs["role"] = s["role"]
        if s.get("hitch_end"):
            attrs["hitch_end"] = s["hitch_end"]
        if s.get("self_propelled"):
            attrs["self_propelled"] = "true"
        seg = _el(segs_el, "segment", **attrs)
        _el(seg, "width", f"{float(s['width']):.3f}")
        _el(seg, "front_longitudinal", f"{float(s['front']):.3f}")
        _el(seg, "rear_longitudinal", f"{float(s['rear']):.3f}")
        for x, z in s.get("profile") or []:
            if seg.find("profile_polygon") is None:
                _el(seg, "profile_polygon")
            ppoly = seg.find("profile_polygon")
            _el(ppoly, "point", x=f"{float(x):.3f}", z=f"{float(z):.3f}")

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
    if "height" in vertical:
        _el(vp, "body_height_m", f"{vertical['height']:.2f}")

    ET.indent(root, space="  ")
    tree = ET.ElementTree(root)
    path = OUT / filename
    tree.write(path, encoding="utf-8", xml_declaration=True)
    print("wrote", path.name, f"({len(segments)} segs, {len(joints)} joints, {nxt} axles)")


def main():
    r = 0.55  # typical trailer wheel radius for profile bars

    # --- Type 1: PM + drawbar + 10x8 SP trailers (20 m) + beam 32.7 m pin-to-pin ---
    T1_SP_LEN = 20.0
    T1_BEAM_P2P = 32.7
    t1_draw_f, t1_draw_r = PM_REAR, -8.00
    t1_bogie_f = t1_draw_r
    t1_bogie_r = t1_bogie_f - T1_SP_LEN
    t1_h0 = 0.5 * (t1_bogie_f + t1_bogie_r)
    t1_h1 = t1_h0 - T1_BEAM_P2P
    t1_span = (10 - 1) * AXLE_SP
    t1_front = _group_axles(10, t1_h0 + t1_span / 2.0)
    t1_rear = _group_axles(10, t1_h1 + t1_span / 2.0)
    t1_rear_f = t1_h1 + T1_SP_LEN / 2.0
    t1_rear_r = t1_h1 - T1_SP_LEN / 2.0
    t1_overall = PM_FO - t1_rear_r
    print(
        f"type1 SP {T1_SP_LEN:.1f} m each, beam p2p {T1_BEAM_P2P:.1f} m, "
        f"overall {t1_overall:.1f} m"
    )
    write_vehicle(
        "h137122_type1_10x8_beamset.xml",
        name=f"Powerlink Type 1 — 2×10×8 beamset ({t1_overall:.1f} m)",
        comment="H-137122-103 TYPE 1: two 10×8 wheel trailers and beamset, 275/132 kV transformer",
        sheet="103",
        joints=[
            (t1_draw_f, "hinge"),
            (t1_draw_r, "hinge"),
            (t1_h0, "link"),
            (t1_h1, "turntable"),
        ],
        segments=[
            {
                "width": PM_W,
                "front": PM_FO,
                "rear": PM_REAR,
                "profile": _rect_profile(PM_FO, PM_REAR, r, 3.20),
            },
            {
                "width": LINK_W,
                "front": t1_draw_f,
                "rear": t1_draw_r,
                "role": "linkage",
                "hitch_end": "front",
                "profile": _rect_profile(t1_draw_f, t1_draw_r, r, 1.05),
            },
            {
                "width": 4.90,
                "front": t1_bogie_f,
                "rear": t1_bogie_r,
                "self_propelled": True,
                "profile": _rect_profile(t1_bogie_f, t1_bogie_r, r, 1.80),
            },
            {
                "width": 5.80,
                "front": t1_h0,
                "rear": t1_h1,
                "role": "rigid_body",
                "profile": _rect_profile(t1_h0, t1_h1, 1.20, 3.20),
            },
            {
                "width": 4.90,
                "front": t1_rear_f,
                "rear": t1_rear_r,
                "self_propelled": True,
                "profile": _rect_profile(t1_rear_f, t1_rear_r, r, 1.80),
            },
        ],
        extra_axles=_split_trailer_axles(
            t1_front, track=4.50, tyre=TRAILER_TYRE, max_steer=TRAILER_STEER_DEG, gid_front=2, gid_rear=3
        )
        + _split_trailer_axles(
            t1_rear, track=4.50, tyre=TRAILER_TYRE, max_steer=TRAILER_STEER_DEG, gid_front=4, gid_rear=5
        ),
        steering_groups=_path_groups(2)[0],
        vertical={"wheel": 0.55, "gc": 0.15, "depth": 0.40, "window": 10.0, "height": 3.20},
        notes=(
            f"Overall {t1_overall * 1000:.0f} mm. Self-propelled 10×8 trailers 20.0 m each. "
            "10 axles @ 1830 mm each bogie. "
            "Drawbar linkage articulates at both ends (pintle and trailer hitch). "
            "Each 10×8 trailer is self-propelled: it steers front and rear axle groups "
            "independently toward the target line (crab when offset, counter-steer when "
            "rotated) and can drive sideways off the beam pull-line to cut a tighter radius. "
            "Beam 5800 mm wide, 32.7 m pivot-to-pivot, sits on turntables at the centre of "
            "each trailer; beam rotation does not yaw the trailer axles. Bogie plan 4900 mm. "
            "Dual prime movers as required (front unit modelled; rear push optional). "
            "Min turning ~R13500/R20500/R27600. Min vertical curve beamset R400 m. "
            "Hydraulic lift +350/-250 mm."
        ),
    )

    # --- Type 2: PM + gooseneck linkage + 16x8 platform ---
    t2_ax = _group_axles(16, -10.50)
    t2_link_f, t2_link_r = PM_FIFTH, -8.50
    t2_deck_r = -41.92
    write_vehicle(
        "h137122_type2_16x8_platform.xml",
        name="Powerlink Type 2 — 16×8 platform (43.3 m)",
        comment="H-137122-103 TYPE 2: 16×8 wheel platform trailer, 275/132 kV transformer",
        sheet="103",
        joints=[
            (t2_link_f, "hinge"),
            (t2_link_r, "rigid"),
        ],
        segments=[
            {
                "width": PM_W,
                "front": PM_FO,
                "rear": PM_REAR,
                "profile": _rect_profile(PM_FO, PM_REAR, r, 3.20),
            },
            {
                "width": LINK_W,
                "front": t2_link_f,
                "rear": t2_link_r,
                "role": "linkage",
                "hitch_end": "front",
                "profile": _rect_profile(t2_link_f, t2_link_r, r, 1.20),
            },
            {
                "width": 4.90,
                "front": t2_link_r,
                "rear": t2_deck_r,
                "profile": _rect_profile(t2_link_r, t2_deck_r, r, 2.40),
            },
        ],
        extra_axles=_split_trailer_axles(
            t2_ax, track=4.00, tyre=TRAILER_TYRE, max_steer=TRAILER_STEER_DEG, gid_front=2, gid_rear=3
        ),
        steering_groups=_path_groups(1)[0],
        vertical={"wheel": 0.55, "gc": 0.20, "depth": 0.45, "window": 12.0, "height": 3.20},
        notes=(
            "Overall 43320 mm typical, transformer/deck 29250 mm. 16 axles @ 1830 mm. "
            "Fifth-wheel gooseneck linkage (hinge at the kingpin, rigid into the deck). "
            "Wheel track 4300 mm, body 4900 mm. Dual prime movers as required to pull/push. "
            "Min turning ~R15750/R26000. Deck height 1070 mm +325/-325. "
            "Min vertical crest R185 m, dip R236 m."
        ),
    )

    # --- Type 3: PM + gooseneck + 10x8 platform ---
    t3_ax = _group_axles(10, -8.00)
    t3_link_f, t3_link_r = PM_FIFTH, -7.20
    t3_deck_r = t3_ax[-1] - 1.20
    write_vehicle(
        "h137122_type3_10x8_platform.xml",
        name="Powerlink Type 3 — 10×8 platform (18 m transformer)",
        comment="H-137122-106 TYPE 3: 10×8 wheel platform trailer, 132/66 or 33 kV transformer",
        sheet="106",
        joints=[
            (t3_link_f, "hinge"),
            (t3_link_r, "rigid"),
        ],
        segments=[
            {
                "width": PM_W,
                "front": PM_FO,
                "rear": PM_REAR,
                "profile": _rect_profile(PM_FO, PM_REAR, r, 3.20),
            },
            {
                "width": LINK_W,
                "front": t3_link_f,
                "rear": t3_link_r,
                "role": "linkage",
                "hitch_end": "front",
                "profile": _rect_profile(t3_link_f, t3_link_r, r, 1.20),
            },
            {
                "width": 4.20,
                "front": t3_link_r,
                "rear": t3_deck_r,
                "profile": _rect_profile(t3_link_r, t3_deck_r, r, 2.40),
            },
        ],
        extra_axles=_split_trailer_axles(
            t3_ax, track=3.80, tyre=TRAILER_TYRE, max_steer=TRAILER_STEER_DEG, gid_front=2, gid_rear=3
        ),
        steering_groups=_path_groups(1)[0],
        vertical={"wheel": 0.55, "gc": 0.20, "depth": 0.45, "window": 8.0, "height": 3.20},
        notes=(
            "Transformer 18000 mm on 10 axles @ 1830 mm. Body width 4200 mm. "
            "Fifth-wheel gooseneck linkage (hinge at the kingpin, rigid into the deck). "
            "Min turning ~R7400/R15000/R18500. Min vertical ~R14–80 m (see sheet 106)."
        ),
    )

    # --- Type 4: PM + gooseneck + 2-axle dolly + 10x8 low loader ---
    dolly0 = PM_FIFTH - 1.250  # -5.75 first dolly axle
    dolly1 = dolly0 - 2.310  # -8.06
    art_loader = dolly1 - 0.40  # -8.46 turntable
    dolly_hitch = dolly0 + 0.05  # rigid joint just ahead of the first dolly axle
    t4_ax = _group_axles(10, art_loader - 1.50)
    t4_rear = -29.80
    write_vehicle(
        "h137122_type4_10x8_lowloader.xml",
        name="Powerlink Type 4 — 10×8 low loader + dolly (31.2 m)",
        comment="H-137122-106 TYPE 4: 10×8 wheel low loader trailer with dolly, 132/66 or 33 kV transformer",
        sheet="106",
        joints=[
            (PM_FIFTH, "hinge"),
            (dolly_hitch, "rigid"),
            (art_loader, "hinge"),
        ],
        segments=[
            {
                "width": PM_W,
                "front": PM_FO,
                "rear": PM_REAR,
                "profile": _rect_profile(PM_FO, PM_REAR, 0.50, 3.20),
            },
            {
                "width": LINK_W,
                "front": PM_FIFTH,
                "rear": dolly_hitch,
                "role": "linkage",
                "hitch_end": "front",
                "profile": _rect_profile(PM_FIFTH, dolly_hitch, 0.50, 1.10),
            },
            {
                "width": 2.50,
                "front": dolly_hitch,
                "rear": art_loader,
                "profile": _rect_profile(dolly_hitch, art_loader, 0.50, 1.50),
            },
            {
                "width": 4.20,
                "front": art_loader,
                "rear": t4_rear,
                "profile": _rect_profile(art_loader, t4_rear, 0.50, 2.20),
            },
        ],
        extra_axles=_split_trailer_axles(
            [dolly0, dolly1],
            track=2.05,
            tyre=TRAILER_TYRE,
            max_steer=TRAILER_STEER_DEG,
            gid_front=2,
            gid_rear=3,
        )
        + _split_trailer_axles(
            t4_ax, track=3.80, tyre=TRAILER_TYRE, max_steer=TRAILER_STEER_DEG, gid_front=4, gid_rear=5
        ),
        steering_groups=_path_groups(2)[0],
        vertical={"wheel": 0.50, "gc": 0.10, "depth": 0.30, "window": 8.0, "height": 3.20},
        notes=(
            "Overall 31200 mm, transformer 18300 mm. Dolly 1250 mm gooseneck linkage + 2310 mm spread. "
            "Turntable hinge into the 10-axle low loader. Min turning ~R12200/R18800/R20800."
        ),
    )

    # --- Type 5: PM + gooseneck + dolly + 3x8 low loader ---
    d0 = PM_FIFTH - 1.250
    d1 = d0 - 2.310
    art5 = d1 - 0.40
    d_hitch = d0 + 0.05
    t5_ax = _group_axles(3, art5 - 1.50)
    t5_rear = -18.20
    write_vehicle(
        "h137122_type5_3x8_lowloader.xml",
        name="Powerlink Type 5 — 3×8 low loader + dolly (19.6 m)",
        comment="H-137122-106 TYPE 5: 3×8 wheel low loader trailer with dolly",
        sheet="106",
        joints=[
            (PM_FIFTH, "hinge"),
            (d_hitch, "rigid"),
            (art5, "hinge"),
        ],
        segments=[
            {
                "width": PM_W,
                "front": PM_FO,
                "rear": PM_REAR,
                "profile": _rect_profile(PM_FO, PM_REAR, 0.50, 3.20),
            },
            {
                "width": LINK_W,
                "front": PM_FIFTH,
                "rear": d_hitch,
                "role": "linkage",
                "hitch_end": "front",
                "profile": _rect_profile(PM_FIFTH, d_hitch, 0.50, 1.10),
            },
            {
                "width": 2.50,
                "front": d_hitch,
                "rear": art5,
                "profile": _rect_profile(d_hitch, art5, 0.50, 1.50),
            },
            {
                "width": 4.20,
                "front": art5,
                "rear": t5_rear,
                "profile": _rect_profile(art5, t5_rear, 0.50, 2.20),
            },
        ],
        extra_axles=_split_trailer_axles(
            [d0, d1],
            track=2.05,
            tyre=TRAILER_TYRE,
            max_steer=TRAILER_STEER_DEG,
            gid_front=2,
            gid_rear=3,
        )
        + _split_trailer_axles(
            t5_ax, track=3.80, tyre=TRAILER_TYRE, max_steer=TRAILER_STEER_DEG, gid_front=4, gid_rear=5
        ),
        steering_groups=_path_groups(2)[0],
        vertical={"wheel": 0.50, "gc": 0.10, "depth": 0.30, "window": 4.0, "height": 3.20},
        notes=(
            "Overall 19600 mm typical. 3×8 wheel low loader with dolly. "
            "1250 mm gooseneck linkage into the dolly; turntable hinge into the loader. "
            "Body 4200 mm. Min turning ~R9000/R20000. Min vertical curve R14 m."
        ),
    )

    # --- Type 6: PM + gooseneck + control-building trailer ---
    t6_link_f, t6_link_r = PM_FIFTH, -6.50
    t6_rear = -21.10 + PM_FO
    write_vehicle(
        "h137122_type6_control_building.xml",
        name="Powerlink Type 6 — 14 m control building (17.84×4.1 m)",
        comment="H-137122-106 TYPE 6: 14 m control building vehicle and trailer",
        sheet="106",
        joints=[
            (t6_link_f, "hinge"),
            (t6_link_r, "rigid"),
        ],
        segments=[
            {
                "width": PM_W,
                "front": PM_FO,
                "rear": PM_REAR,
                "profile": _rect_profile(PM_FO, PM_REAR, 0.50, 3.20),
            },
            {
                "width": LINK_W,
                "front": t6_link_f,
                "rear": t6_link_r,
                "role": "linkage",
                "hitch_end": "front",
                "profile": _rect_profile(t6_link_f, t6_link_r, 0.50, 1.20),
            },
            {
                "width": 4.10,
                "front": t6_link_r,
                "rear": t6_rear,
                "profile": _rect_profile(t6_link_r, t6_rear, 0.50, 4.10),
            },
        ],
        extra_axles=_split_trailer_axles(
            [-7.00, -12.50, -14.00, -18.50],
            track=2.45,
            tyre=0.35,
            max_steer=TRAILER_STEER_DEG,
            gid_front=2,
            gid_rear=3,
        ),
        steering_groups=_path_groups(1)[0],
        vertical={"wheel": 0.50, "gc": 0.25, "depth": 0.40, "window": 6.0, "height": 4.10},
        notes=(
            "Control building 17.84 m × 4.1 m; combination 21100 mm typical. "
            "Fifth-wheel gooseneck linkage (hinge at the kingpin, rigid into the building trailer). "
            "Min turning ~R11000/R20500. Min vertical crest R140 m."
        ),
    )

    # --- Type 7: PM + drawbar + 13x8 front bogie + beam + 13x8 rear bogie ---
    t7_front = _group_axles(13, -8.50)
    t7_rear = _group_axles(13, -50.30)
    t7_draw_f, t7_draw_r = PM_REAR, -8.00
    t7_bogie_f, t7_bogie_r = -8.00, -31.00
    t7_beam_h0, t7_beam_h1 = _axle_group_centre(t7_front), _axle_group_centre(t7_rear)
    t7_rear_end = t7_rear[-1] - 1.00
    write_vehicle(
        "h137122_type7_13x8_beamset.xml",
        name="Powerlink Type 7 — 2×13×8 beamset (74.7 m)",
        comment="H-137122-108: two 13×8 wheel trailers and beamset, 275/132 kV transformer",
        sheet="108",
        joints=[
            (t7_draw_f, "hinge"),
            (t7_draw_r, "hinge"),
            (t7_beam_h0, "link"),
            (t7_beam_h1, "turntable"),
        ],
        segments=[
            {
                "width": PM_W,
                "front": PM_FO,
                "rear": PM_REAR,
                "profile": _rect_profile(PM_FO, PM_REAR, r, 3.20),
            },
            {
                "width": LINK_W,
                "front": t7_draw_f,
                "rear": t7_draw_r,
                "role": "linkage",
                "hitch_end": "front",
                "profile": _rect_profile(t7_draw_f, t7_draw_r, r, 1.05),
            },
            {
                "width": 4.90,
                "front": t7_bogie_f,
                "rear": t7_bogie_r,
                "self_propelled": True,
                "profile": _rect_profile(t7_bogie_f, t7_bogie_r, r, 1.80),
            },
            {
                "width": 5.80,
                "front": t7_beam_h0 + 5.00,
                "rear": t7_beam_h1 - 5.00,
                "role": "rigid_body",
                "profile": _rect_profile(t7_beam_h0 + 5.00, t7_beam_h1 - 5.00, 1.20, 3.20),
            },
            {
                "width": 4.90,
                "front": t7_rear[0] + 0.50,
                "rear": t7_rear_end,
                "self_propelled": True,
                "profile": _rect_profile(t7_rear[0] + 0.50, t7_rear_end, r, 1.80),
            },
        ],
        extra_axles=_split_trailer_axles(
            t7_front, track=4.00, tyre=TRAILER_TYRE, max_steer=TRAILER_STEER_DEG, gid_front=2, gid_rear=3
        )
        + _split_trailer_axles(
            t7_rear, track=4.00, tyre=TRAILER_TYRE, max_steer=TRAILER_STEER_DEG, gid_front=4, gid_rear=5
        ),
        steering_groups=_path_groups(2)[0],
        vertical={"wheel": 0.55, "gc": 0.15, "depth": 0.40, "window": 12.0, "height": 3.20},
        notes=(
            "Overall 74660 mm typical. 13 axles @ 1830 mm each bogie. Wheel track 4300 mm. "
            "Drawbar linkage articulates at both ends. Each 13×8 trailer is self-propelled: "
            "front and rear axle groups steer independently toward the target line and the "
            "bogie can drive sideways off the beam pull-line to cut a tighter radius. "
            "Beam on turntables at the centre of each trailer; beam rotation does not "
            "yaw the trailer axles. Dual prime movers as required. "
            "Min turning ~R19000/R26000/R35000. Min vertical beamset R400–600 m. "
            "Hydraulic lift +350/-250 mm."
        ),
    )


if __name__ == "__main__":
    main()
