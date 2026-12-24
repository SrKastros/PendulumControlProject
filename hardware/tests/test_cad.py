"""Fits, clearances and mass properties of the CAD."""

import itertools
import json
import math
import re

import numpy as np
import pytest
import trimesh

from pendulum_cad.generate import HARDWARE, compound
from pendulum_cad.massprops import group_props, part_props
from pendulum_cad.model import NUT_WEB, spiral_travel, stations


def bb(part):
    return part.solid.val().BoundingBox()


def boxes_touch(a, b, gap=0.0):
    return all(getattr(a, k + "min") <= getattr(b, k + "max") + gap
               and getattr(b, k + "min") <= getattr(a, k + "max") + gap for k in "xyz")


def test_every_part_is_one_valid_solid(parts):
    for q in parts:
        assert q.solid.val().isValid(), q.name
        assert len(q.solid.solids().vals()) == 1, q.name


def test_no_parts_overlap(parts):
    clashes = {}
    for a, b in itertools.combinations(parts, 2):
        if boxes_touch(bb(a), bb(b)):
            volume = a.solid.val().intersect(b.solid.val()).Volume()
            if volume > 1e-3:
                clashes[a.name, b.name] = round(volume, 3)
    assert not clashes


def body(parts, *bodies, without=()):
    return compound([q for q in parts if q.name not in without], *bodies)


def turned(shape, degrees, z=0.0):
    return shape.rotate((0, 0, z), (1, 0, z), degrees)


def test_upper_link_clears_fixed_parts_all_round(parts):
    """Smallest gap over a full turn. The cable spiral is meant to touch the hub."""
    fixed = body(parts, "base", without=("cable_spiral", "elbow_cable_fixed", "motor_base",
                                         "motor_windings"))
    upper = body(parts, "upper", without=("adapter", "adapter_nut"))
    gaps = [fixed.distance(turned(upper, a)) for a in range(0, 360, 30)]
    print(f"upper link: smallest gap {min(gaps):.2f} mm")
    assert min(gaps) >= 0.55


def test_motor_bell_clears_the_frame(parts):
    fixed = body(parts, "base", without=("motor_base", "motor_windings", "cable_spiral"))
    assert min(fixed.distance(turned(body(parts, "rotor"), a)) for a in (0, 15, 30, 45)) >= 0.9


def test_lower_link_clears_the_upper_link_all_round(p, parts):
    """The bearings and the bosses that touch their inner races are meant to touch."""
    upper = body(parts, "upper", without=("bearing_0", "bearing_1"))
    lower = body(parts, "lower")
    gaps = [upper.distance(turned(lower, a, -p.upper_length)) for a in range(0, 360, 15)]
    print(f"lower link: smallest gap {min(gaps):.2f} mm")
    assert min(gaps) >= 0.09


def test_lower_link_clears_fixed_parts_everywhere(p, parts):
    """Each lower part passes in front of the fixed parts, or never comes near them."""
    front = max(bb(q).xmax for q in parts if q.body == "base")
    reach = max(math.hypot(y, z) for q in parts if q.body == "base" for y in
                (bb(q).ymin, bb(q).ymax) for z in (bb(q).zmin, bb(q).zmax) if bb(q).xmax > 5)
    for q in (q for q in parts if q.body == "lower"):
        b = bb(q)
        from_elbow = max(abs(v) for v in (b.ymin, b.ymax, b.zmin + p.upper_length,
                                          b.zmax + p.upper_length)) * math.sqrt(2)
        assert b.xmin > front + 5 or p.upper_length - from_elbow > reach + 5, q.name


def test_links_clear_the_table_edge(parts):
    """Everything that reaches past the drum stays ahead of the frame's front face."""
    far = [q for q in parts if q.body in ("upper", "lower") and bb(q).zmax < -10]
    assert min(bb(q).xmin for q in far) >= 4.0


@pytest.mark.parametrize("joint", ["shoulder", "elbow"])
def test_encoder_magnets_and_boards(p, parts, joint):
    named = {q.name: q for q in parts}
    magnet, chip = named[f"{joint}_magnet"], named[f"{joint}_chip"]
    assert 0.5 <= bb(magnet).xmin - bb(chip).xmax <= 2.5  # datasheet range
    a, b = magnet.solid.val().Center(), chip.solid.val().Center()
    assert math.hypot(a.y - b.y, a.z - b.z) < 0.01
    # The board turns with one side of the joint and the magnet with the other.
    assert (chip.body, magnet.body) == {"shoulder": ("base", "upper"),
                                        "elbow": ("upper", "lower")}[joint]
    # Steel close to the magnet would bend its field.
    steel = [q for q in parts if q.density == p.density_steel]
    assert min(magnet.solid.val().distance(q.solid.val()) for q in steel) >= 2.0


def test_no_cable_crosses_the_elbow(parts):
    assert not [q.name for q in parts if q.body == "lower" and "cable" in q.name]


def test_cable_allows_the_shoulder_travel(p, parts):
    assert spiral_travel(p) * 360 >= p.cable_travel >= 540
    # A failed balance falls on past the powered limit before it swings back.
    assert p.cable_travel >= p.shoulder_travel + 180
    named = {q.name: q for q in parts}
    # The drum is wide enough for the ribbon, and each cable meets the next one.
    s = stations(p)
    assert s["lid_back"] - 1.6 - p.ribbon_w >= 2
    spiral = named["cable_spiral"].solid.val()
    for name in ("elbow_cable_fixed", "breakaway_loose_half"):
        assert spiral.distance(named[name].solid.val()) <= 2.5
    for end, start in (("elbow_cable_fixed", "elbow_plug"), ("shoulder_cable", "shoulder_plug"),
                       ("upper_cable", "elbow_board"), ("shoulder_cable", "shoulder_board"),
                       ("upper_cable", "breakaway_fixed_half"),
                       ("breakaway_loose_half", "breakaway_fixed_half"),
                       *((f"motor_lead_{i}", f"motor_bullet_{i}") for i in range(3))):
        assert named[end].solid.val().distance(named[start].solid.val()) <= 0.8, end


def test_fits(p):
    assert p.tube_id < p.tube_od < p.washer_id
    assert p.cable_d < p.tube_id - 1
    assert p.adapter_stud_l >= p.carrier_web + NUT_WEB  # the stud reaches through its nut


def test_motor_screws(p):
    """Enough thread to hold, but not enough to reach the windings."""
    depth = p.motor_screw_l - (p.motor_plate_t - p.screw_recess)
    assert 2.5 <= depth <= 3.5
    # The screw heads leave room for the turning magnet holder.
    assert p.motor_hole_spacing_min / 2 - 2.75 - p.holder_od / 2 >= 1.0


def test_links_suit_the_motor(out):
    """The sizes that the swing-up study asked for."""
    d = json.loads((out / "plant_parameters.json").read_text())
    assert d["shoulder_gravity_torque"] <= d["torque_limit"]
    assert d["elbow_gravity_torque"] >= 0.02
    assert d["torque_limit"] <= d["torque_constant"] * d["current_limit"]
    for link in (d["upper"], d["lower"]):
        assert abs(math.degrees(link["com_offset_angle"])) < 0.5


def test_motor_stays_cool_enough(p):
    """Winding heat, with current in ODrive units (phase amplitude)."""
    assert 1.5 * p.motor_phase_r * p.current_limit**2 <= 6.0


def test_printed_meshes_match_the_solids(parts, out):
    for q in parts:
        if q.made == "print":
            mesh = trimesh.load_mesh(out / "print" / f"{q.name}.stl")
            assert mesh.is_watertight, q.name
            assert abs(mesh.volume) == pytest.approx(q.solid.val().Volume(), rel=0.01)


@pytest.mark.parametrize("name", ["upper", "lower"])
def test_inertia_against_independent_mesh_integral(parts, name):
    """Rebuild each link's inertia from triangles, not from the CAD kernel."""
    pivot_inertia = mass = moment = 0.0
    for q in (q for q in parts if q.body == name):
        vertices, faces = q.solid.val().tessellate(0.01, 0.05)
        mesh = trimesh.Trimesh([(v.x, v.y, v.z) for v in vertices], faces)
        m = mesh.volume * 1e-9 * q.density
        c = mesh.center_mass * 1e-3
        mass += m
        moment += m * c[2]
        pivot_inertia += mesh.moment_inertia[0, 0] * 1e-15 * q.density
        pivot_inertia += m * (c[1] ** 2 + c[2] ** 2)
    m, com, inertia = group_props(parts, name)
    assert mass == pytest.approx(m, rel=3e-3)
    assert moment == pytest.approx(m * com[2], rel=3e-3)
    assert pivot_inertia == pytest.approx(
        inertia[0, 0] + m * (com[1] ** 2 + com[2] ** 2), rel=3e-3)


def test_inertia_against_hand_formula(p, parts):
    """The washers, by textbook formulas."""
    m, _, i = {q.name: part_props(q) for q in parts}["washers"]
    ro, ri, h = p.washer_od / 2e3, p.washer_id / 2e3, p.washer_count * p.washer_t / 1e3
    assert m == pytest.approx(math.pi * (ro**2 - ri**2) * h * p.density_steel, rel=1e-6)
    assert i[0, 0] == pytest.approx(m * (3 * (ro**2 + ri**2) + h**2) / 12, rel=1e-6)


def test_inertias_are_physical(parts):
    for name in ("base", "upper", "lower"):
        a, b, c = np.linalg.eigvalsh(group_props(parts, name)[2])
        assert a > 0 and a + b >= c


@pytest.mark.parametrize("name", ["plant_parameters.json", "parts.md", "mujoco/pendulum.xml",
                                  "gazebo/world.sdf"])
def test_committed_files_are_up_to_date(out, name):
    """Fails if parameters.yaml or the model changed without generating again."""
    number = r"-?\d+(?:\.\d+)?(?:e[-+]?\d+)?"
    fresh, kept = ((folder / name).read_text() for folder in (out, HARDWARE / "generated"))
    assert re.sub(number, "#", fresh) == re.sub(number, "#", kept)
    values = [[float(x) for x in re.findall(number, text)] for text in (fresh, kept)]
    assert values[0] == pytest.approx(values[1], rel=1e-3, abs=1e-9)
