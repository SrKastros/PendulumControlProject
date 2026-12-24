"""Write STEP, STL, mass data and the MuJoCo and Gazebo models.

Run from the hardware folder:  python -m pendulum_cad.generate
"""

import argparse
import json
import math
from pathlib import Path

import cadquery as cq
import numpy as np

from .enclosure import cable_table, drill_template
from .massprops import group_props, part_props
from .model import build, magnet_jig, stations
from .params import HARDWARE, load_params, load_sheet

NOTE = "Generated from hardware/parameters.yaml. Do not edit by hand."


def link(p, parts, body, joint, name):
    """One link about its own joint. The joint's Z is given in mm."""
    mass, com, inertia = group_props(parts, body)
    y, z = com[1], com[2] - joint * 1e-3
    return {
        "mass": mass,
        "joint_to_com": math.hypot(y, z),
        "com_offset_angle": math.atan2(y, -z),
        "inertia_about_com": inertia[0, 0],
        "friction_viscous": getattr(p, f"{name}_viscous"),
        "friction_coulomb": getattr(p, f"{name}_coulomb"),
    }


def plant(p, parts):
    """The numbers that a dynamics model needs, in SI units."""
    upper = link(p, parts, "upper", 0, "shoulder")
    lower = link(p, parts, "lower", -p.upper_length, "elbow")
    l1, g = p.upper_length * 1e-3, p.gravity
    return {
        "note": NOTE,
        "convention": "SI units. Both angles are 0 hanging down; positive is counter-clockwise "
                      "seen from the front, a right-handed rotation about +X. The simulators' "
                      "elbow angle is measured from the upper link.",
        "gravity": g,
        "upper": upper,
        "lower": lower,
        "upper_length": l1,
        "lower_length": p.lower_length * 1e-3,
        "rotor_inertia": p.rotor_inertia,
        "shoulder_travel_deg": p.shoulder_travel,
        "cable_travel_deg": p.cable_travel,
        "shoulder_gravity_torque": (upper["mass"] * upper["joint_to_com"]
                                    + lower["mass"] * l1) * g,
        "elbow_gravity_torque": lower["mass"] * lower["joint_to_com"] * g,
        "torque_constant": p.motor_kt,
        "torque_limit": p.torque_limit,
        "current_limit": p.current_limit,
        "velocity_limit": p.velocity_limit,
        "supply_voltage": p.supply_voltage,
        "motor_pole_pairs": int(p.motor_pole_pairs),
        "motor_phase_resistance": p.motor_phase_r,
        "motor_phase_inductance": p.motor_phase_l,
        "tip_radius": _tip_radius(p) * 1e-3,
    }


def _tip_radius(p):
    """Farthest reach of the moving parts from the shoulder, in mm."""
    return p.upper_length + math.hypot(p.lower_length, p.tube_od / 2)


def body_props(p, parts, body):
    """Mass, centre of mass and inertia of a simulator link, in its joint's frame.

    The rotor turns with the upper link, so its inertia adds directly. It is
    added on all three axes only to keep the matrix physically valid: the
    shoulder can turn about X alone, so the other two have no effect.
    """
    mass, com, inertia = group_props(parts, body)
    if body == "upper":
        inertia = inertia + p.rotor_inertia * np.eye(3)
    if body == "lower":
        com = com + [0, 0, p.upper_length * 1e-3]
    return mass, com, inertia


def fixed_props(parts):
    """The motor's bell counts as fixed weight. Its inertia is in body_props."""
    return group_props(parts, "base", "rotor")


def _full(i):
    """MuJoCo order: xx yy zz xy xz yz."""
    order = ((0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2))
    return " ".join(f"{i[a][b]:.9e}" for a, b in order)


def _vec(v):
    return " ".join(f"{x:.9e}" for x in v)


def _mj_joint(p, name):
    # The solver settings make dry friction nearly rigid; the defaults let it creep.
    return (f'<joint name="{name}" type="hinge" axis="1 0 0" '
            f'damping="{getattr(p, name + "_viscous")}" '
            f'frictionloss="{getattr(p, name + "_coulomb")}" '
            f'solreffriction="0.002 1" solimpfriction="0.99 0.999 0.001"/>')


def _mj_inertial(mass, com, inertia):
    return f'<inertial pos="{_vec(com)}" mass="{mass:.9e}" fullinertia="{_full(inertia)}"/>'


def mjcf(p, parts):
    limit = p.torque_limit
    elbow = -p.upper_length * 1e-3
    return f"""<!-- {NOTE} -->
<mujoco model="pendulum">
  <compiler angle="radian" meshdir="meshes" autolimits="true"/>
  <option gravity="0 0 {-p.gravity}" timestep="0.001" integrator="RK4"/>
  <default><geom type="mesh" contype="0" conaffinity="0"/></default>
  <asset>
    <mesh name="base" file="base.stl" scale="0.001 0.001 0.001"/>
    <mesh name="upper" file="upper.stl" scale="0.001 0.001 0.001"/>
    <mesh name="lower" file="lower.stl" scale="0.001 0.001 0.001"/>
  </asset>
  <worldbody>
    <light pos="1 0.5 1.5" dir="-1 -0.5 -1"/>
    <!-- Visual only: contacts are off, so the links can turn full circles. -->
    <body name="base">
      {_mj_inertial(*fixed_props(parts))}
      <geom mesh="base" rgba="0.75 0.78 0.8 1"/>
      <body name="upper">
        {_mj_inertial(*body_props(p, parts, "upper"))}
        {_mj_joint(p, "shoulder")}
        <geom mesh="upper" rgba="0.95 0.45 0.1 1"/>
        <body name="lower" pos="0 0 {elbow}">
          {_mj_inertial(*body_props(p, parts, "lower"))}
          {_mj_joint(p, "elbow")}
          <geom mesh="lower" rgba="0.3 0.55 0.8 1"/>
          <site name="tip" pos="{p.lower_x * 1e-3} 0 {-p.lower_length * 1e-3}" size="0.003"/>
        </body>
      </body>
    </body>
  </worldbody>
  <actuator>
    <motor name="motor" joint="shoulder" ctrlrange="{-limit:.6g} {limit:.6g}"/>
  </actuator>
  <sensor>
    <jointpos name="shoulder_angle" joint="shoulder"/>
    <jointvel name="shoulder_velocity" joint="shoulder"/>
    <jointpos name="elbow_angle" joint="elbow"/>
    <jointvel name="elbow_velocity" joint="elbow"/>
  </sensor>
</mujoco>
"""


def _sdf_inertial(mass, com, i):
    return f"""<inertial>
        <pose>{_vec(com)} 0 0 0</pose>
        <mass>{mass:.9e}</mass>
        <inertia>
          <ixx>{i[0][0]:.9e}</ixx><iyy>{i[1][1]:.9e}</iyy><izz>{i[2][2]:.9e}</izz>
          <ixy>{i[0][1]:.9e}</ixy><ixz>{i[0][2]:.9e}</ixz><iyz>{i[1][2]:.9e}</iyz>
        </inertia>
      </inertial>"""


def _sdf_visual(mesh, rgb):
    return f"""<visual name="visual">
        <geometry><mesh><uri>meshes/{mesh}.stl</uri><scale>0.001 0.001 0.001</scale></mesh></geometry>
        <material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse></material>
      </visual>"""


def _sdf_joint(p, name, parent, child, effort):
    return f"""<joint name="{name}" type="revolute">
      <parent>{parent}</parent>
      <child>{child}</child>
      <axis>
        <xyz>1 0 0</xyz>{effort}
        <dynamics><damping>{getattr(p, name + "_viscous")}</damping><friction>{getattr(p, name + "_coulomb")}</friction></dynamics>
      </axis>
    </joint>"""


def sdf_model(p, parts):
    limit = f"\n        <limit><effort>{p.torque_limit:.6g}</effort></limit>"
    return f"""<?xml version="1.0"?>
<!-- {NOTE} -->
<sdf version="1.10">
  <model name="pendulum">
    <joint name="fixed_to_world" type="fixed"><parent>world</parent><child>base</child></joint>
    <link name="base">
      {_sdf_inertial(*fixed_props(parts))}
      {_sdf_visual("base", "0.75 0.78 0.8")}
    </link>
    <!-- Visual only: no collisions, so the links can turn full circles. -->
    <link name="upper">
      {_sdf_inertial(*body_props(p, parts, "upper"))}
      {_sdf_visual("upper", "0.95 0.45 0.1")}
    </link>
    <link name="lower">
      <pose>0 0 {-p.upper_length * 1e-3} 0 0 0</pose>
      {_sdf_inertial(*body_props(p, parts, "lower"))}
      {_sdf_visual("lower", "0.3 0.55 0.8")}
    </link>
    {_sdf_joint(p, "shoulder", "base", "upper", limit)}
    {_sdf_joint(p, "elbow", "upper", "lower", "")}
    <plugin filename="gz-sim-apply-joint-force-system" name="gz::sim::systems::ApplyJointForce">
      <joint_name>shoulder</joint_name>
    </plugin>
    <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher"/>
  </model>
</sdf>
"""


def sdf_world(p):
    return f"""<?xml version="1.0"?>
<!-- {NOTE} -->
<sdf version="1.10">
  <world name="pendulum_world">
    <gravity>0 0 {-p.gravity}</gravity>
    <!-- Gazebo integrates to first order, so it needs a shorter step than MuJoCo. -->
    <physics name="tenth_ms" type="dart"><max_step_size>0.0001</max_step_size><real_time_factor>1</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <light type="directional" name="sun"><pose>0 0 10 0 0 0</pose><direction>-0.5 0.2 -0.9</direction></light>
    <include><uri>model://pendulum</uri><pose>0 0 0.6 0 0 0</pose></include>
  </world>
</sdf>
"""


MODEL_CONFIG = """<?xml version="1.0"?>
<model>
  <name>pendulum</name>
  <version>1.0</version>
  <sdf version="1.10">model.sdf</sdf>
  <description>Double pendulum with a driven shoulder, generated from the CAD.</description>
</model>
"""


def compound(parts, *bodies):
    return cq.Compound.makeCompound([q.solid.val() for q in parts if q.body in bodies])


def parts_table(parts):
    lines = ["| Part | Made | Moves with | Mass (g) |", "|---|---|---|---|"]
    for q in parts:
        lines.append(f"| {q.name} | {q.made} | {q.body} | {part_props(q)[0] * 1e3:.2f} |")
    return "\n".join(lines) + "\n"


def write_all(out):
    p = load_params()
    parts = build(p)
    out = Path(out)
    model = out / "gazebo" / "models" / "pendulum"
    for folder in ("cad", "print", "mujoco/meshes", "gazebo/models/pendulum/meshes"):
        (out / folder).mkdir(parents=True, exist_ok=True)

    assembly = cq.Assembly(name="pendulum")
    for q in parts:
        assembly.add(q.solid, name=q.name, color=cq.Color(*q.color))
    assembly.export(str(out / "cad" / "pendulum.step"))
    for q in parts:
        if q.made == "print":
            cq.exporters.export(q.solid, str(out / "print" / f"{q.name}.stl"), tolerance=0.05)
    s = stations(p)
    for name, tool in (("magnet_jig_tool", magnet_jig(p, s)),
                       ("drill_template_tool", drill_template(p, s))):
        cq.exporters.export(tool, str(out / "print" / f"{name}.stl"), tolerance=0.05)
    # Each mesh in its own joint's frame. The motor's bell turns with the upper link.
    for name, bodies, drop in (("base", ("base",), 0), ("upper", ("upper", "rotor"), 0),
                               ("lower", ("lower",), p.upper_length)):
        shape = compound(parts, *bodies).translate(cq.Vector(0, 0, drop))
        for folder in (out / "mujoco" / "meshes", model / "meshes"):
            shape.exportStl(str(folder / f"{name}.stl"), 0.1, 0.3)

    data = plant(p, parts)
    data["mechanism_status"] = load_sheet()["mechanism"]["status"]
    (out / "plant_parameters.json").write_text(json.dumps(data, indent=2) + "\n")
    (out / "parts.md").write_text(f"<!-- {NOTE} -->\n" + parts_table(parts))
    (out / "cables.md").write_text(f"<!-- {NOTE} -->\n" + cable_table(p, parts))
    (out / "mujoco" / "pendulum.xml").write_text(mjcf(p, parts))
    (model / "model.sdf").write_text(sdf_model(p, parts))
    (model / "model.config").write_text(MODEL_CONFIG)
    (out / "gazebo" / "world.sdf").write_text(sdf_world(p))
    return data


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", default=HARDWARE / "generated")
    print(json.dumps(write_all(parser.parse_args().out), indent=2))
