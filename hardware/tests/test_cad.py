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
from pendulum_cad.model import stations, weight_stations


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


def test_moving_parts_clear_fixed_parts_all_round(parts):
    """Smallest gap over a full turn, leaving out the motor's own shaft."""
    fixed = compound([q for q in parts if q.name != "motor"], moving=False)
    moving = compound(parts, moving=True)
    gaps = [fixed.distance(moving.rotate((0, 0, 0), (1, 0, 0), a)) for a in range(0, 360, 15)]
    print(f"smallest running gap {min(gaps):.2f} mm")
    assert min(gaps) >= 1.0


def test_arm_clears_the_table_edge(p, parts):
    """Below the table top, everything that moves stays ahead of the frame face."""
    far = [q for q in parts if q.moving and bb(q).zmin < -p.axis_height]
    assert min(bb(q).xmin for q in far) >= 5.0


def test_encoder_magnet_and_board(p, parts):
    named = {q.name: q for q in parts}
    gap = bb(named["magnet"]).xmin - bb(named["encoder_chip"]).xmax
    assert 0.5 <= gap <= 3.0
    s = stations(p)
    assert s["plate_rear"] < s["board_back"] < s["frame_rear"]
    assert s["board_back"] - s["plate_rear"] >= 2.0  # ledge behind the board


def test_fits(p):
    assert p.tube_id < p.tube_od < p.washer_id
    assert p.collar_od > p.washer_id + 4
    s = stations(p)
    # Nothing on the arm side may rub on the frame face, and the stud must
    # reach right through its nut.
    assert s["carrier_back"] >= 5.0
    assert p.adapter_stud_l >= p.carrier_web + 5
    # Upper collar stays outside the carrier.
    assert weight_stations(p)[3] < -p.carrier_length


def test_motor_screws(p):
    """Enough thread to hold, but not enough to reach the windings."""
    depth = p.motor_screw_l - (p.motor_plate_t - p.screw_recess)
    assert 2.5 <= depth <= 3.5
    # The screw heads leave room for the turning magnet holder.
    assert p.motor_hole_spacing_min / 2 - 2.75 - p.holder_od / 2 >= 1.0


def test_every_controller_can_lift_the_arm(p, out):
    d = json.loads((out / "plant_parameters.json").read_text())
    assert d["gravity_torque_max"] <= 0.75 * d["torque_limit"]
    assert d["torque_limit"] <= d["torque_constant"] * d["current_limit"]
    free_fall = math.sqrt(4 * d["gravity_torque_max"] / d["total_inertia_about_pivot"])
    assert d["velocity_limit"] > 1.2 * free_fall


def test_motor_stays_cool_enough(p):
    """Winding heat, with current in ODrive units (phase amplitude)."""
    assert 1.5 * p.motor_phase_r * p.current_limit**2 <= 6.0


def test_printed_meshes_match_the_solids(parts, out):
    for q in parts:
        if q.made == "print":
            mesh = trimesh.load_mesh(out / "print" / f"{q.name}.stl")
            assert mesh.is_watertight, q.name
            assert abs(mesh.volume) == pytest.approx(q.solid.val().Volume(), rel=0.01)


def test_inertia_against_independent_mesh_integral(parts):
    """Rebuild the moving inertia from triangles, not from the CAD kernel."""
    pivot_inertia = mass = moment = 0.0
    for q in parts:
        if not q.moving:
            continue
        vertices, faces = q.solid.val().tessellate(0.01, 0.05)
        mesh = trimesh.Trimesh([(v.x, v.y, v.z) for v in vertices], faces)
        m = mesh.volume * 1e-9 * q.density
        c = mesh.center_mass * 1e-3
        own = mesh.moment_inertia[0, 0] * 1e-15 * q.density
        mass += m
        moment += m * c[2]
        pivot_inertia += own + m * (c[1] ** 2 + c[2] ** 2)
    m, com, inertia = group_props(parts, moving=True)
    assert mass == pytest.approx(m, rel=3e-3)
    assert moment == pytest.approx(m * com[2], rel=3e-3)
    assert pivot_inertia == pytest.approx(inertia[0, 0] + m * com[2] ** 2, rel=3e-3)


def test_inertia_against_hand_formula(p, parts):
    """Washer stack and tube, the two parts that dominate, by textbook formulas."""
    named = {q.name: part_props(q) for q in parts}
    m, _, i = named["washers"]
    ro, ri, h = p.washer_od / 2e3, p.washer_id / 2e3, p.washer_count * p.washer_t / 1e3
    assert m == pytest.approx(math.pi * (ro**2 - ri**2) * h * p.density_steel, rel=1e-6)
    assert i[0, 0] == pytest.approx(m * (3 * (ro**2 + ri**2) + h**2) / 12, rel=1e-6)
    m, c, _ = named["tube"]
    ro, ri, h = p.tube_od / 2e3, p.tube_id / 2e3, (p.arm_length - p.tube_start) / 1e3
    assert m == pytest.approx(math.pi * (ro**2 - ri**2) * h * p.density_aluminium, rel=0.01)
    assert c[2] == pytest.approx(-(p.tube_start + p.arm_length) / 2e3, abs=1e-3)


def test_inertias_are_physical(parts):
    for moving in (False, True):
        _, _, inertia = group_props(parts, moving)
        a, b, c = np.linalg.eigvalsh(inertia)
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
