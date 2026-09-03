"""Powerlink A1-H-137122 transformer-transport vehicles load into the library."""

from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
VEH = ROOT / "vehicles"

# axles, segments, overall length (front of PM to rear of last body)
EXPECTED = {
    "h137122_type1_10x8_beamset.xml": (23, 5, 62.1),
    "h137122_type2_16x8_platform.xml": (19, 3, 43.3),
    "h137122_type3_10x8_platform.xml": (13, 3, 27.0),
    "h137122_type4_10x8_lowloader.xml": (15, 4, 31.2),
    "h137122_type5_3x8_lowloader.xml": (8, 4, 19.6),
    "h137122_type6_control_building.xml": (7, 3, 21.1),
    "h137122_type7_13x8_beamset.xml": (29, 5, 74.7),
}

HAS_LINKAGE = list(EXPECTED)
BEAMSET = (
    "h137122_type1_10x8_beamset.xml",
    "h137122_type7_13x8_beamset.xml",
)


@pytest.mark.parametrize("filename", list(EXPECTED))
def test_h137122_vehicle_loads(filename):
    from pysweptpath.vehicle import load_vehicle

    path = VEH / filename
    assert path.is_file()
    v = load_vehicle(path)
    n_axles, n_seg, overall_m = EXPECTED[filename]
    assert len(v.axles) == n_axles
    assert v.num_segments() == n_seg
    assert v.axles[0].is_steering
    assert v.axles[0].longitudinal_pos == pytest.approx(0.0)
    front = v.get_body_for_segment(0)
    rear = v.get_body_for_segment(n_seg - 1)
    fl = front.front_longitudinal_pos if front.front_longitudinal_pos is not None else front.front_overhang
    rl = rear.rear_longitudinal_pos if rear.rear_longitudinal_pos is not None else -rear.rear_overhang
    assert (fl - rl) == pytest.approx(overall_m, abs=0.15)
    assert "Powerlink" in v.name
    assert v.vertical is not None


@pytest.mark.parametrize("filename", HAS_LINKAGE)
def test_h137122_has_drawbar_or_gooseneck_linkage(filename):
    from pysweptpath.vehicle import load_vehicle

    v = load_vehicle(VEH / filename)
    segs = v.body_segments or []
    links = [b for b in segs if getattr(b, "role", None) == "linkage"]
    assert links, f"{filename} should include a linkage segment"
    link = links[0]
    assert link.hitch_end == "front"
    assert link.width == pytest.approx(0.45, abs=0.05)
    # Hitch in front of the linkage rotates. Beamset drawbars also hinge at the trailer;
    # platform goosenecks stay bolted into the deck.
    i = segs.index(link)
    assert v.joint_type(i - 1) == "hinge"
    far = v.joint_type(i)
    if filename in BEAMSET:
        assert far == "hinge"
    else:
        assert far == "rigid"


def test_type1_sp_trailers_20m_beam_32_7_p2p():
    from pysweptpath.vehicle import load_vehicle

    v = load_vehicle(VEH / "h137122_type1_10x8_beamset.xml")
    segs = v.body_segments or []
    sp = [b for b in segs if b.self_propelled]
    assert len(sp) == 2
    for b in sp:
        L = b.front_longitudinal_pos - b.rear_longitudinal_pos
        print("type1 SP trailer length", L)
        assert L == pytest.approx(20.0, abs=0.05)
    beam_i = next(i for i, b in enumerate(segs) if getattr(b, "role", None) == "rigid_body")
    arts = v._art_list()
    p2p = abs(arts[beam_i] - arts[beam_i - 1])
    print("type1 beam pivot-to-pivot", p2p)
    assert p2p == pytest.approx(32.7, abs=0.05)
    beam = segs[beam_i]
    assert (beam.front_longitudinal_pos - beam.rear_longitudinal_pos) == pytest.approx(32.7, abs=0.05)


def test_library_outline_has_plan_and_profile():
    from pysweptpath.vehicle import load_vehicle
    from pysweptpath.vehicle_json import editor_outline, vehicle_to_dict

    v = load_vehicle(VEH / "h137122_type1_10x8_beamset.xml")
    data = vehicle_to_dict(v)
    assert "vertical" in data
    out = editor_outline(v)
    assert out["bodies"]
    assert len(out["bodies"]) == 5
    assert out["profile"]["wheels"]
    assert len(out["profile"]["wheels"]) == len(v.axles)
    assert out["profile"]["bodies"]
    assert out["profile"]["ground_z"] == 0.0
    roles = [s.get("role") for s in data["body_segments"]]
    assert "linkage" in roles
    assert "rigid_body" in roles


@pytest.mark.parametrize("filename", BEAMSET)
def test_beamset_turntables_are_hinges(filename):
    from pysweptpath.vehicle import load_vehicle

    v = load_vehicle(VEH / filename)
    segs = v.body_segments or []
    beam_i = next(i for i, b in enumerate(segs) if getattr(b, "role", None) == "rigid_body")
    assert segs[beam_i].width == pytest.approx(5.80, abs=0.05)
    # Beam is a rigid rod between turntables at each trailer centre.
    assert v.joint_type(beam_i - 1) == "link"
    assert v.joint_type(beam_i) == "turntable"
    # Both wheel trailers drive themselves; the beam does not.
    assert segs[beam_i - 1].self_propelled is True
    assert segs[beam_i + 1].self_propelled is True
    assert segs[beam_i].self_propelled is False
    front_ax = [a.longitudinal_pos for a in v.axles if v.get_segment_for_axle(a) == beam_i - 1]
    rear_ax = [a.longitudinal_pos for a in v.axles if v.get_segment_for_axle(a) == beam_i + 1]
    assert front_ax and rear_ax
    arts = v._art_list()
    assert arts[beam_i - 1] == pytest.approx(0.5 * (min(front_ax) + max(front_ax)), abs=0.25)
    assert arts[beam_i] == pytest.approx(0.5 * (min(rear_ax) + max(rear_ax)), abs=0.25)
    assert all(v.get_segment_for_axle(a) == beam_i + 1 for a in v.axles if a.steering_group_id in (4, 5))
    assert all(v.get_segment_for_axle(a) == beam_i - 1 for a in v.axles if a.steering_group_id in (2, 3))


def test_self_propelled_rear_cuts_inside_vs_towed():
    """Self-propelled rear hitch crabs toward the line; the body is not yawed off the wheels."""
    import math

    from pysweptpath.path_follow import _lateral_error, _nearest_idx, follow_path
    from pysweptpath.vehicle import load_vehicle

    def _wrap(a):
        return (a + math.pi) % (2 * math.pi) - math.pi

    v = load_vehicle(VEH / "h137122_type1_10x8_beamset.xml")
    towed = load_vehicle(VEH / "h137122_type1_10x8_beamset.xml")
    for b in towed.body_segments or []:
        b.self_propelled = False
    r = 20.0
    path = [(0.0, 0.0)]
    for i in range(1, 40):
        th = (math.pi / 2) * (i / 39)
        path.append((r * math.sin(th), r - r * math.cos(th)))
    path += [(r + float(i), r) for i in range(1, 25)]
    kwargs = dict(
        path_xy=path,
        wheelbase_m=5.3,
        step_m=0.4,
        lookahead_m=4.0,
        max_steer_deg=42.0,
    )
    _p, _s, segs_sp = follow_path(**kwargs, vehicle=v)
    _p, _s, segs_tow = follow_path(**kwargs, vehicle=towed)
    assert segs_sp and segs_tow
    n = min(len(segs_sp), len(segs_tow))
    # Curve, not the approach or the sharp corner after the arc.
    lo = n // 2
    hi = n - 15
    origin = v._art_list()[3]
    tail_long = min(a.longitudinal_pos for a in v.axles if a.steering_group_id in (4, 5))

    def _mean_abs_lat(rows, long_off=0.0, seg=4):
        acc = []
        idx = 0
        for row in rows[lo:hi]:
            x, y, h = row[seg]
            wx = x + long_off * math.cos(h)
            wy = y + long_off * math.sin(h)
            idx = _nearest_idx(path, wx, wy, idx, window=None)
            acc.append(abs(_lateral_error(path, wx, wy, idx)))
        return sum(acc) / len(acc)

    assert _mean_abs_lat(segs_sp) < _mean_abs_lat(segs_tow) - 0.15
    tail_off = tail_long - origin
    # Hitch and tail both stay nearer the line than a towed bogie.
    assert _mean_abs_lat(segs_sp, tail_off) < _mean_abs_lat(segs_tow) + 0.35
    # Beam yaw must not be copied onto the trailer (turntable is independent).
    beam_yaw = [abs(_wrap(row[3][2] - segs_sp[0][3][2])) for row in segs_sp]
    rear_yaw = [abs(_wrap(row[4][2] - segs_sp[0][4][2])) for row in segs_sp]
    if max(beam_yaw) > math.radians(8.0):
        assert max(rear_yaw) < max(beam_yaw) - math.radians(4.0)


def test_type1_drawbar_linkage_articulates():
    """Type 1 drawbar hinges at both ends — linkage heading differs from the front bogie."""
    import math

    from pysweptpath.path_follow import follow_path
    from pysweptpath.vehicle import load_vehicle

    def _wrap(a):
        return (a + math.pi) % (2 * math.pi) - math.pi

    v = load_vehicle(VEH / "h137122_type1_10x8_beamset.xml")
    assert v.joint_type(0) == "hinge"
    assert v.joint_type(1) == "hinge"
    r = 12.0
    path = [(0.0, 0.0)]
    for i in range(1, 25):
        th = (math.pi / 2) * (i / 24)
        path.append((r * math.sin(th), r - r * math.cos(th)))
    path.append((r + 20.0, r))
    _positions, _steer, segs = follow_path(
        path,
        wheelbase_m=3.8,
        step_m=0.35,
        lookahead_m=4.0,
        max_steer_deg=42.0,
        vehicle=v,
    )
    assert segs and len(segs[-1]) == 5
    link_vs_bogie = [abs(_wrap(row[2][2] - row[1][2])) for row in segs]
    assert max(link_vs_bogie) > math.radians(2.0)
    rear_yaw = [abs(_wrap(row[4][2] - row[3][2])) for row in segs]
    assert max(rear_yaw) > math.radians(3.0)


def test_gooseneck_rigid_keeps_child_heading():
    """Platform gooseneck is bolted to the deck: headings stay locked."""
    import math

    from pysweptpath.path_follow import follow_path
    from pysweptpath.vehicle import load_vehicle

    def _wrap(a):
        return (a + math.pi) % (2 * math.pi) - math.pi

    v = load_vehicle(VEH / "h137122_type2_16x8_platform.xml")
    r = 12.0
    path = [(0.0, 0.0)]
    for i in range(1, 25):
        th = (math.pi / 2) * (i / 24)
        path.append((r * math.sin(th), r - r * math.cos(th)))
    path.append((r + 20.0, r))
    _positions, _steer, segs = follow_path(
        path,
        wheelbase_m=3.8,
        step_m=0.35,
        lookahead_m=4.0,
        max_steer_deg=42.0,
        vehicle=v,
    )
    assert segs and len(segs[-1]) == 3
    for row in segs:
        assert abs(_wrap(row[2][2] - row[1][2])) < 1e-6


def test_type1_beam_does_not_jackknife_on_u_path():
    """A 90° PI path must not snap the beam 80° off the front bogie."""
    import math

    from pysweptpath.path_follow import follow_path
    from pysweptpath.vehicle import load_vehicle

    def _wrap(a):
        return (a + math.pi) % (2 * math.pi) - math.pi

    v = load_vehicle(VEH / "h137122_type1_10x8_beamset.xml")
    # Same topology as rectangle_20x60: up, across, down
    path = [(5.0, y) for y in [5.0, 8.0, 12.0, 15.0]]
    path += [(x, 15.0) for x in [10.0, 20.0, 30.0, 40.0, 50.0, 55.0]]
    path += [(55.0, y) for y in [12.0, 8.0, 5.0]]
    _pos, _st, segs = follow_path(
        path,
        wheelbase_m=5.3,
        step_m=0.4,
        lookahead_m=4.0,
        max_steer_deg=42.0,
        vehicle=v,
    )
    assert segs
    # Beam heading is the pin-to-pin chord, not a folding trailer.
    chord_err = []
    for row in segs:
        hx, hy, hh = row[3]
        nx, ny, _ = row[4]
        chord = math.atan2(hy - ny, hx - nx)
        chord_err.append(abs(_wrap(hh - chord)))
    assert max(chord_err) < math.radians(8.0)


def test_trailer_front_rear_steer_independent():
    """Rear-bogie front and rear axle groups can steer opposite ways toward the line."""
    import math

    from pysweptpath.path_follow import steer_toward_path
    from pysweptpath.vehicle import load_vehicle

    v = load_vehicle(VEH / "h137122_type1_10x8_beamset.xml")
    roles = {g.id: g.role for g in (v.steering_groups or [])}
    assert any(r == "path" for r in roles.values())
    front = [a for a in v.axles if a.steering_group_id == 4]
    rear = [a for a in v.axles if a.steering_group_id == 5]
    assert front and rear
    r = 12.0
    path = [(0.0, 0.0)]
    for i in range(1, 40):
        th = (math.pi / 2) * (i / 39)
        path.append((r * math.sin(th), r - r * math.cos(th)))
    # Trailer across the curve: heading east, turntable at the arc.
    origin = v._art_list()[3]
    ox, oy, h_rear = r, r * 0.35, 0.0
    c, s = math.cos(h_rear), math.sin(h_rear)

    def _steer(ax):
        lx = ax.longitudinal_pos - origin
        wx = ox + lx * c
        wy = oy + lx * s
        return steer_toward_path(path, wx, wy, h_rear, lookahead_m=4.0, max_deg=35.0)

    sf = sum(_steer(a) for a in front) / len(front)
    sr = sum(_steer(a) for a in rear) / len(rear)
    assert abs(sf - sr) > 0.5 or (sf * sr) <= 0.0


def test_steer_toward_path_turns_onto_the_line():
    """An axle left of an eastbound line must steer right (negative) toward it."""
    from pysweptpath.path_follow import steer_toward_path

    path = [(float(i), 0.0) for i in range(20)]
    deg = steer_toward_path(path, 5.0, 3.0, 0.0, lookahead_m=4.0, max_deg=35.0)
    assert deg < -5.0
    deg_r = steer_toward_path(path, 5.0, -3.0, 0.0, lookahead_m=4.0, max_deg=35.0)
    assert deg_r > 5.0


def test_turntable_axle_belongs_to_rear_bogie():
    from pysweptpath.vehicle import load_vehicle

    v = load_vehicle(VEH / "h137122_type1_10x8_beamset.xml")
    hitch = v._art_list()[3]
    rear = [a for a in v.axles if a.steering_group_id in (4, 5)]
    assert rear
    nearest = min(rear, key=lambda a: abs(a.longitudinal_pos - hitch))
    assert v.get_segment_for_axle(nearest) == 4
    assert all(v.get_segment_for_axle(a) == 4 for a in rear)


def test_beamset_rear_axles_steer_on_curve():
    """Rear bogie wheels turn toward the line mid-curve, not stay locked to the body."""
    import math

    from pysweptpath.path_follow import follow_path
    from pysweptpath.vehicle import load_vehicle

    v = load_vehicle(VEH / "h137122_type1_10x8_beamset.xml")
    r = 20.0
    path = [(0.0, 0.0)]
    for i in range(1, 40):
        th = (math.pi / 2) * (i / 39)
        path.append((r * math.sin(th), r - r * math.cos(th)))
    path += [(r + float(i), r) for i in range(1, 30)]
    _pos, _st, segs = follow_path(
        path,
        wheelbase_m=5.3,
        step_m=0.4,
        lookahead_m=4.0,
        max_steer_deg=42.0,
        vehicle=v,
    )
    assert segs
    origin = v._art_list()[3]
    peak = 0.0
    for row in segs:
        ox, oy, h_rear = row[4]
        c, s = math.cos(h_rear), math.sin(h_rear)
        for a in v.axles:
            if a.steering_group_id not in (4, 5):
                continue
            lx = a.longitudinal_pos - origin
            wx = ox + lx * c
            wy = oy + lx * s
            ps = v.path_steer_deg(a.index, wx, wy, h_rear, path)
            assert ps is not None
            peak = max(peak, abs(ps))
    assert peak > 8.0


def test_rear_bogie_heading_not_copied_from_beam():
    """Turntable heading tracks the path; it is not the beam chord."""
    import math

    from pysweptpath.path_follow import follow_path
    from pysweptpath.vehicle import load_vehicle

    def _wrap(a):
        return (a + math.pi) % (2 * math.pi) - math.pi

    v = load_vehicle(VEH / "h137122_type1_10x8_beamset.xml")
    r = 20.0
    path = [(0.0, 0.0)]
    for i in range(1, 40):
        th = (math.pi / 2) * (i / 39)
        path.append((r * math.sin(th), r - r * math.cos(th)))
    path += [(r + float(i), r) for i in range(1, 30)]
    _p, _s, segs = follow_path(
        path,
        wheelbase_m=5.3,
        step_m=0.4,
        lookahead_m=4.0,
        max_steer_deg=42.0,
        vehicle=v,
    )
    assert segs
    diffs = [abs(_wrap(row[4][2] - row[3][2])) for row in segs]
    assert max(diffs) > math.radians(5.0)


def test_web_animation_includes_rear_path_steer():
    import math

    from pysweptpath.analysis import build_web_animation
    from pysweptpath.path_follow import follow_path
    from pysweptpath.vehicle import load_vehicle

    v = load_vehicle(VEH / "h137122_type1_10x8_beamset.xml")
    r = 20.0
    path = [(0.0, 0.0)]
    for i in range(1, 40):
        th = (math.pi / 2) * (i / 39)
        path.append((r * math.sin(th), r - r * math.cos(th)))
    path += [(r + float(i), r) for i in range(1, 30)]
    positions, steer, segs = follow_path(
        path,
        wheelbase_m=5.3,
        step_m=0.4,
        lookahead_m=4.0,
        max_steer_deg=42.0,
        vehicle=v,
    )
    anim = build_web_animation(v, positions, segs, steer, path_xy=path, max_frames=40)
    assert anim and anim["frames"]
    peak = 0.0
    for fr in anim["frames"]:
        assert "axle_steer" in fr
        rear = fr["axle_steer"][-10:]
        peak = max(peak, max(abs(s) for s in rear))
    assert peak > 8.0


def test_sp_trailers_align_on_straight_exit():
    """After a turn, both SP trailers straighten toward the path on the exit leg."""
    import math

    from pysweptpath.path_follow import _lateral_error, _nearest_idx, _path_heading, follow_path
    from pysweptpath.vehicle import load_vehicle

    def _wrap(a):
        return (a + math.pi) % (2 * math.pi) - math.pi

    v = load_vehicle(VEH / "h137122_type1_10x8_beamset.xml")
    path = [(5.0, y) for y in [5.0, 8.0, 12.0, 15.0]]
    path += [(x, 15.0) for x in [10.0, 20.0, 30.0, 40.0, 50.0, 55.0]]
    path += [(55.0, y) for y in [12.0, 8.0, 5.0]]
    _pos, _st, segs = follow_path(
        path,
        wheelbase_m=5.3,
        step_m=0.4,
        lookahead_m=4.0,
        max_steer_deg=42.0,
        vehicle=v,
    )
    assert segs
    # Final straight leg only (vertical at x≈55).
    tail = segs[-8:]
    for seg_i in (2, 4):
        herr = []
        lat_front, lat_rear = [], []
        groups = {}
        for a in v.axles:
            if v.get_segment_for_axle(a) != seg_i or a.steering_group_id not in (2, 3, 4, 5):
                continue
            gid = a.steering_group_id
            groups.setdefault(gid, []).append(a)
        gids = sorted(groups)
        idx = 0
        for row in tail:
            x, y, h = row[seg_i]
            idx = _nearest_idx(path, x, y, idx, window=None)
            herr.append(abs(_wrap(h - _path_heading(path, idx))))
            origin = v.get_origin_for_segment(seg_i)
            c, s = math.cos(h), math.sin(h)
            for gi, gid in enumerate(gids):
                ax = groups[gid]
                cl = sum(a.longitudinal_pos for a in ax) / len(ax)
                wx = x + (cl - origin) * c
                wy = y + (cl - origin) * s
                lat = abs(_lateral_error(path, wx, wy, idx))
                (lat_front if gi == 0 else lat_rear).append(lat)
        print(f"seg{seg_i} exit heading err deg", math.degrees(max(herr)))
        assert max(herr) < math.radians(12.0)
        if lat_front and lat_rear:
            assert sum(lat_front) / len(lat_front) < 8.0
            assert sum(lat_rear) / len(lat_rear) < 8.0


def test_turntable_trailer_stays_on_path_not_beam():
    """Centre-pin rear deck follows the path; beam slew does not whip the tail."""
    import math

    from pysweptpath.path_follow import (
        _lateral_error,
        _nearest_idx,
        _path_heading,
        follow_path,
    )
    from pysweptpath.vehicle import load_vehicle

    def _wrap(a):
        return (a + math.pi) % (2 * math.pi) - math.pi

    v = load_vehicle(VEH / "h137122_type1_10x8_beamset.xml")
    r = 20.0
    path = [(float(i), 0.0) for i in range(70)]
    x0 = 69.0
    for i in range(1, 40):
        th = (math.pi / 2) * (i / 39)
        path.append((x0 + r * math.sin(th), r - r * math.cos(th)))
    path += [(x0 + r + float(i), r) for i in range(1, 40)]
    _pos, _st, segs = follow_path(
        path,
        wheelbase_m=5.3,
        step_m=0.4,
        lookahead_m=4.0,
        max_steer_deg=42.0,
        vehicle=v,
    )
    assert segs
    origin = v.get_origin_for_segment(4)
    tail = min(a.longitudinal_pos for a in v.axles if v.get_segment_for_axle(a) == 4)
    off = tail - origin
    path_err = []
    tail_lat = []
    idx = 0
    for row in segs[len(segs) // 2 :]:
        x, y, h = row[4]
        idx = _nearest_idx(path, x, y, idx, window=None)
        path_err.append(abs(_wrap(h - _path_heading(path, idx))))
        tx = x + off * math.cos(h)
        ty = y + off * math.sin(h)
        ti = _nearest_idx(path, tx, ty, idx, window=None)
        tail_lat.append(abs(_lateral_error(path, tx, ty, ti)))
    assert max(path_err) < math.radians(35.0)
    assert sum(tail_lat) / len(tail_lat) < 2.5


def test_rear_trailer_limits_speed_on_curve():
    """Tractor slows below the step budget when the rear trailer has to drive around."""
    import math

    from pysweptpath.path_follow import follow_path
    from pysweptpath.vehicle import load_vehicle

    v = load_vehicle(VEH / "h137122_type1_10x8_beamset.xml")
    step = 0.4
    path = [(float(i), 0.0) for i in range(80)]
    r = 18.0
    x0, y0 = 79.0, 0.0
    for i in range(1, 40):
        th = (math.pi / 2) * (i / 39)
        path.append((x0 + r * math.sin(th), y0 + r - r * math.cos(th)))
    path += [(x0 + r + float(i), y0 + r) for i in range(1, 30)]
    pos, _st, segs = follow_path(
        path,
        wheelbase_m=5.3,
        step_m=step,
        lookahead_m=4.0,
        max_steer_deg=42.0,
        speed_m_per_s=1.39,
        rate_of_turn_deg_per_s=15.0,
        vehicle=v,
    )
    assert pos and segs
    spaces = [
        math.hypot(pos[i][0] - pos[i - 1][0], pos[i][1] - pos[i - 1][1])
        for i in range(1, len(pos))
    ]
    assert max(spaces) <= step + 0.06
    assert min(spaces) < 0.85 * step


def test_multi_joint_chain_spacing_on_straight():
    """Hitch world-x on a straight path matches vehicle-frame joint stations."""
    from pysweptpath.path_follow import follow_path
    from pysweptpath.vehicle import load_vehicle

    v = load_vehicle(VEH / "h137122_type1_10x8_beamset.xml")
    path = [(float(i) * 2.0, 0.0) for i in range(40)]
    _pos, _st, segs = follow_path(
        path,
        wheelbase_m=3.8,
        step_m=0.5,
        lookahead_m=4.0,
        max_steer_deg=42.0,
        vehicle=v,
    )
    assert segs and len(segs[-1]) == 5
    last = segs[-1]
    x0 = last[0][0]
    arts = v._art_list()
    for k, hitch in enumerate(arts):
        dx = last[k + 1][0] - x0
        assert dx == pytest.approx(hitch, abs=0.6)
