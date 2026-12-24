"""Fits, clearances and mass properties of the CAD."""

import itertools
import json
import math
import re

import cadquery as cq
import numpy as np
import pytest
import trimesh

from pendulum_cad import enclosure
from pendulum_cad.generate import HARDWARE, compound
from pendulum_cad.massprops import group_props, part_props
from pendulum_cad.model import NUT_WEB, spiral_travel, stations


BOXES = {}


def bb(part):
    if part.name not in BOXES:
        BOXES[part.name] = part.solid.val().BoundingBox()
    return BOXES[part.name]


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


def fixed_near(parts, *without):
    """The fixed parts that reach as far forward as the moving parts."""
    back = min(bb(q).xmin for q in parts if q.body in ("upper", "rotor"))
    return cq.Compound.makeCompound([q.solid.val() for q in parts if q.body == "base"
                                     and q.name not in without and bb(q).xmax > back - 2])


def turned(shape, degrees, z=0.0):
    return shape.rotate((0, 0, z), (1, 0, z), degrees)


def test_upper_link_clears_fixed_parts_all_round(parts):
    """Smallest gap over a full turn. The cable spiral is meant to touch the hub."""
    fixed = fixed_near(parts, "cable_spiral", "motor_base", "motor_windings")
    upper = body(parts, "upper", without=("adapter", "adapter_nut"))
    gaps = [fixed.distance(turned(upper, a)) for a in range(0, 360, 30)]
    print(f"upper link: smallest gap {min(gaps):.2f} mm")
    assert min(gaps) >= 0.55


def test_motor_bell_clears_the_frame(parts):
    fixed = fixed_near(parts, "cable_spiral", "motor_base", "motor_windings")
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
                (bb(q).ymin, bb(q).ymax) for z in (bb(q).zmin, bb(q).zmax) if bb(q).xmax > 5
                and q.name != "cable_elbow_encoder")  # only its first end is in front
    for q in (q for q in parts if q.body == "lower"):
        b = bb(q)
        from_elbow = max(abs(v) for v in (b.ymin, b.ymax, b.zmin + p.upper_length,
                                          b.zmax + p.upper_length)) * math.sqrt(2)
        assert b.xmin > front + 4 or p.upper_length - from_elbow > reach + 5, q.name


def test_links_clear_the_box_and_the_table(p, parts):
    """The table ends level with the box's front wall, behind every moving part."""
    behind = min(bb(q).xmin for q in parts if q.body in ("upper", "rotor", "lower"))
    assert behind >= stations(p)["wall_front"] + 15
    named = {q.name: q for q in parts}
    assert max(bb(named[n]).xmax for n in ("baseboard", "steel_box", "box_door")) <= (
        stations(p)["wall_front"] + 1e-6)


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
    # Steel close to the magnet would bend its field. The two board screws are
    # stainless and sit evenly on both sides.
    steel = [q for q in parts if q.density == p.density_steel]
    assert min(magnet.solid.val().distance(q.solid.val()) for q in steel) >= 1.9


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
    for name in ("cable_elbow_encoder", "breakaway_loose_half"):
        assert spiral.distance(named[name].solid.val()) <= 2.5
    for end, start in (("upper_cable", "elbow_board"), ("upper_cable", "breakaway_fixed_half"),
                       ("breakaway_loose_half", "breakaway_fixed_half")):
        assert named[end].solid.val().distance(named[start].solid.val()) <= 0.8, end


CABLE_ENDS = {
    "motor_A": ("motor_base", "motor_drive"), "motor_B": ("motor_base", "motor_drive"),
    "motor_C": ("motor_base", "motor_drive"), "thermistor": ("motor_base", "board_b"),
    "shoulder_encoder": ("shoulder_board", "board_b"), "elbow_encoder": ("board_a",),
    "mains_L": ("mains_inlet", "supply_24v"), "mains_N": ("mains_inlet", "supply_24v"),
    "mains_earth": ("mains_inlet", "supply_24v"), "supply_plus": ("supply_24v", "fuse_f1"),
    "supply_plus_2": ("supply_24v", "fuse_f2"), "supply_minus": ("supply_24v", "motor_drive"),
    "converter_minus": ("supply_24v", "converter_5v"),
    "fuse_to_contactor": ("fuse_f1", "contactor"),
    "contactor_to_inrush": ("contactor", "inrush_resistor"),
    "inrush_to_drive": ("inrush_resistor", "motor_drive"),
    "brake": ("motor_drive", "brake_resistor"), "converter_feed": ("fuse_f2", "converter_5v"),
    "pi_supply": ("converter_5v", "terminal_board"), "can": ("motor_drive", "can_board"),
    "elbow_to_pi": ("board_a", "terminal_board"), "shoulder_to_drive": ("board_b", "motor_drive"),
    "shoulder_to_drive_2": ("board_b", "motor_drive"),
    "stop_button": ("stop_button", "contactor"), "network": ("raspberry_pi", "network_socket"),
    "earth_box": ("supply_24v", "resistor_plate"),
}


def test_every_cable_reaches_both_ends(p, parts):
    named = {q.name: q.solid.val() for q in parts}
    inside = enclosure.Inside(p, stations(p))
    assert {c[0] for c in enclosure.cables(p, stations(p), inside)} == set(CABLE_ENDS)
    for name, ends in CABLE_ENDS.items():
        for end in ends:
            assert named[f"cable_{name}"].distance(named[end]) <= 3.5, (name, end)


def test_fits(p):
    assert p.cable_d < p.tube_id - 1
    assert p.adapter_stud_l >= p.carrier_web + NUT_WEB  # the stud reaches through its nut


# --- Electronics box -------------------------------------------------------

def test_everything_is_inside_the_box(p, parts):
    """All electronics and their cables stay between the box's walls."""
    named = {q.name: bb(q) for q in parts}
    box = named["steel_box"]
    through = ("stop_button", "mains_inlet", "network_socket")
    names = ["supply_24v", "mains_cover", "motor_drive", "raspberry_pi", "terminal_board",
             "can_board", "contactor", "converter_5v", "resistor_plate", *through,
             *(n for n in named if n.startswith("cable_") and n not in (
                 "cable_spiral", "cable_drum"))]
    for name in names:
        b = named[name]
        assert b.zmin > box.zmin + p.box_t and b.zmax < box.zmax - 5, name
        if name not in through:
            assert b.xmin > box.xmin + p.box_t and abs(b.ymin + b.ymax) < 2 * box.ymax, name
            assert b.ymin > box.ymin + p.box_t and b.ymax < box.ymax - p.box_t, name


def test_mains_wires_are_covered(p, parts):
    """No opening of the cover is wider than 5 mm, and all live wires are under it."""
    named = {q.name: q.solid.val() for q in parts}
    cover, c = named["mains_cover"], bb({q.name: q for q in parts}["mains_cover"])
    for name in ("mains_L", "mains_N", "mains_earth"):
        b = named[f"cable_{name}"].BoundingBox()
        assert c.xmin < b.xmin and b.xmax < c.xmax and c.ymin < b.ymin and b.ymax < c.ymax
        assert b.zmax < c.zmax
    # A 5 mm ball rolled along every face finds no way in, apart from the box's own wall.
    i = enclosure.Inside(p, stations(p))
    d = enclosure.COVER
    faces = [i.block(a, a + 0.5, d["y0"], d["y1"], 0, d["h"]) for a in (d["a0"] + 1,)]
    faces.append(i.block(d["a0"], d["a1"], d["y1"] - 1.5, d["y1"] - 1, 0, d["h"]))
    faces.append(i.block(d["a0"], d["a1"], d["y0"] + 1, d["y0"] + 1.5, 0, d["h"]))
    faces.append(i.block(d["a0"], d["a1"], d["y0"], d["y1"], d["h"] - 1.5, d["h"] - 1))
    faces.append(i.block(p.mount_plate_l + 12, d["a1"], d["y0"], d["y1"], 1, 2))
    # The supply fits its notch with less than half a millimetre to spare.
    supply = i.block(135, 294, -160.5, -62.5, 0, 30.5)
    for sheet in faces:
        for hole in sheet.val().cut(cover, supply.val(), named["mounting_plate"]).Solids():
            b = hole.BoundingBox()
            sizes = sorted((b.xmax - b.xmin, b.ymax - b.ymin, b.zmax - b.zmin))
            assert sizes[1] <= 5.0, sizes
    assert bb({q.name: q for q in parts}["steel_box"]).xmin + p.box_t + 5 > c.xmin


def test_encoder_cables_keep_away_from_power(parts):
    """Inside the box; behind the motor they share one opening, so they are shielded."""
    named = {q.name: q.solid.val() for q in parts}
    mains = [named[f"cable_mains_{k}"] for k in ("L", "N")]
    for name in ("elbow_encoder", "shoulder_encoder", "elbow_to_pi", "shoulder_to_drive"):
        assert min(named[f"cable_{name}"].distance(m) for m in mains) >= 50, name


def test_motor_module_screws(p, parts):
    """The wall screws hold in the frame's inserts, clear of the drum's screws."""
    named = {q.name: q.solid.val() for q in parts}
    for i in range(4):
        screw = named[f"wall_screw_{i}"].BoundingBox()
        assert 5 <= screw.xmax - stations(p)["frame_rear"] <= 10
        assert named[f"wall_screw_{i}"].distance(named[f"drum_screw_{i}"]) >= 2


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
    assert d["elbow_gravity_torque"] >= 0.015
    assert d["torque_limit"] <= d["torque_constant"] * d["current_limit"]
    for link in (d["upper"], d["lower"]):
        assert abs(math.degrees(link["com_offset_angle"])) < 1.0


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
        m = part_props(q)[0] * mesh.volume / q.solid.val().Volume()
        c = mesh.center_mass * 1e-3
        mass += m
        moment += m * c[2]
        pivot_inertia += mesh.moment_inertia[0, 0] * 1e-6 * m / mesh.volume
        pivot_inertia += m * (c[1] ** 2 + c[2] ** 2)
    m, com, inertia = group_props(parts, name)
    assert mass == pytest.approx(m, rel=3e-3)
    assert moment == pytest.approx(m * com[2], rel=3e-3)
    assert pivot_inertia == pytest.approx(
        inertia[0, 0] + m * (com[1] ** 2 + com[2] ** 2), rel=3e-3)


def test_inertia_against_hand_formula(p, parts):
    """The lower carbon tube, by textbook formulas."""
    m, _, i = {q.name: part_props(q) for q in parts}["lower_tube"]
    ro, ri, h = p.tube_od / 2e3, p.tube_id / 2e3, (p.lower_length - 9) / 1e3
    assert m == pytest.approx(math.pi * (ro**2 - ri**2) * h * p.density_carbon, rel=1e-6)
    assert i[0, 0] == pytest.approx(m * (3 * (ro**2 + ri**2) + h**2) / 12, rel=1e-6)


def test_inertias_are_physical(parts):
    for name in ("base", "upper", "lower"):
        a, b, c = np.linalg.eigvalsh(group_props(parts, name)[2])
        assert a > 0 and a + b >= c


@pytest.mark.parametrize("name", ["plant_parameters.json", "parts.md", "cables.md", "mujoco/pendulum.xml",
                                  "gazebo/world.sdf"])
def test_committed_files_are_up_to_date(out, name):
    """Fails if parameters.yaml or the model changed without generating again."""
    number = r"-?\d+(?:\.\d+)?(?:e[-+]?\d+)?"
    fresh, kept = ((folder / name).read_text() for folder in (out, HARDWARE / "generated"))
    assert re.sub(number, "#", fresh) == re.sub(number, "#", kept)
    values = [[float(x) for x in re.findall(number, text)] for text in (fresh, kept)]
    assert values[0] == pytest.approx(values[1], rel=1e-3, abs=1e-9)
