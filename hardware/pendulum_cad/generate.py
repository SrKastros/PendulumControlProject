"""Write STEP, STL, mass data and the MuJoCo and Gazebo models.

Run from the hardware folder:  python -m pendulum_cad.generate
"""

import argparse
import json
import math
from pathlib import Path

import cadquery as cq

from .massprops import group_props, part_props
from .model import build, magnet_jig, stations
from .params import HARDWARE, load_params, load_sheet

NOTE = "Generated from hardware/parameters.yaml. Do not edit by hand."


def plant(p, parts):
    """The numbers that a dynamics model needs, in SI units."""
    mass, com, inertia = group_props(parts, moving=True)
    distance = math.hypot(com[1], com[2])
    about_pivot = inertia[0, 0] + mass * distance**2
    return {
        "note": NOTE,
        "convention": "SI units. Angle 0 hangs down; positive is counter-clockwise "
                      "seen from the front, a right-handed rotation about +X.",
        "gravity": p.gravity,
        "moving_mass": mass,
        "pivot_to_com": distance,
        "com_offset_angle": math.atan2(com[1], -com[2]),
        "inertia_about_com": inertia[0, 0],
        "arm_inertia_about_pivot": about_pivot,
        "rotor_inertia": p.rotor_inertia,
        "total_inertia_about_pivot": about_pivot + p.rotor_inertia,
        "gravity_torque_max": mass * p.gravity * distance,
        "friction_viscous": p.friction_viscous,
        "friction_coulomb": p.friction_coulomb,
        "torque_constant": p.motor_kt,
        "torque_limit": p.torque_limit,
        "current_limit": p.current_limit,
        "velocity_limit": p.velocity_limit,
        "supply_voltage": p.supply_voltage,
        "motor_pole_pairs": int(p.motor_pole_pairs),
        "motor_phase_resistance": p.motor_phase_r,
        "motor_phase_inductance": p.motor_phase_l,
        "arm_length": p.arm_length * 1e-3,
        "tip_radius": _tip_radius(p) * 1e-3,
    }


def _tip_radius(p):
    """Farthest point of the moving parts from the axis, in mm."""
    return math.hypot(p.arm_length, p.tube_od / 2)


def link_inertia(p, parts):
    """Moving link: arm inertia plus the rotor's.

    The rotor turns with the arm, so its inertia adds directly. It is added on
    all three axes only to keep the matrix physically valid: the joint can turn
    about X alone, so the other two have no effect.
    """
    mass, com, inertia = group_props(parts, moving=True)
    for i in range(3):
        inertia[i, i] += p.rotor_inertia
    return mass, com, inertia


def _full(i):
    """MuJoCo order: xx yy zz xy xz yz."""
    order = ((0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2))
    return " ".join(f"{i[a][b]:.9e}" for a, b in order)


def _vec(v):
    return " ".join(f"{x:.9e}" for x in v)


def mjcf(p, parts):
    mass, com, inertia = link_inertia(p, parts)
    fmass, fcom, finertia = group_props(parts, moving=False)
    limit = p.torque_limit
    return f"""<!-- {NOTE} -->
<mujoco model="pendulum">
  <compiler angle="radian" meshdir="meshes" autolimits="true"/>
  <option gravity="0 0 {-p.gravity}" timestep="0.001" integrator="RK4"/>
  <asset>
    <mesh name="base" file="base.stl" scale="0.001 0.001 0.001"/>
    <mesh name="arm" file="arm.stl" scale="0.001 0.001 0.001"/>
  </asset>
  <worldbody>
    <light pos="1 0.5 1.5" dir="-1 -0.5 -1"/>
    <!-- Visual only: contacts are off, so the arm can turn full circles. -->
    <body name="base">
      <inertial pos="{_vec(fcom)}" mass="{fmass:.9e}" fullinertia="{_full(finertia)}"/>
      <geom type="mesh" mesh="base" rgba="0.75 0.78 0.8 1" contype="0" conaffinity="0"/>
      <body name="arm">
        <inertial pos="{_vec(com)}" mass="{mass:.9e}" fullinertia="{_full(inertia)}"/>
        <!-- The solver settings make dry friction nearly rigid; the defaults let it creep. -->
        <joint name="pivot" type="hinge" axis="1 0 0" damping="{p.friction_viscous}" frictionloss="{p.friction_coulomb}" solreffriction="0.002 1" solimpfriction="0.99 0.999 0.001"/>
        <geom type="mesh" mesh="arm" rgba="0.95 0.45 0.1 1" contype="0" conaffinity="0"/>
        <site name="tip" pos="{stations(p)["arm"] * 1e-3} 0 {-p.arm_length * 1e-3}" size="0.003"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <motor name="motor" joint="pivot" ctrlrange="{-limit:.6g} {limit:.6g}"/>
  </actuator>
  <sensor>
    <jointpos name="angle" joint="pivot"/>
    <jointvel name="velocity" joint="pivot"/>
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


def sdf_model(p, parts):
    limit = p.torque_limit
    return f"""<?xml version="1.0"?>
<!-- {NOTE} -->
<sdf version="1.10">
  <model name="pendulum">
    <joint name="fixed_to_world" type="fixed"><parent>world</parent><child>base</child></joint>
    <link name="base">
      {_sdf_inertial(*group_props(parts, moving=False))}
      {_sdf_visual("base", "0.75 0.78 0.8")}
    </link>
    <!-- Visual only: no collisions, so the arm can turn full circles. -->
    <link name="arm">
      {_sdf_inertial(*link_inertia(p, parts))}
      {_sdf_visual("arm", "0.95 0.45 0.1")}
    </link>
    <joint name="pivot" type="revolute">
      <parent>base</parent>
      <child>arm</child>
      <axis>
        <xyz>1 0 0</xyz>
        <limit><effort>{limit:.6g}</effort></limit>
        <dynamics><damping>{p.friction_viscous}</damping><friction>{p.friction_coulomb}</friction></dynamics>
      </axis>
    </joint>
    <plugin filename="gz-sim-apply-joint-force-system" name="gz::sim::systems::ApplyJointForce">
      <joint_name>pivot</joint_name>
    </plugin>
    <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher">
      <joint_name>pivot</joint_name>
    </plugin>
  </model>
</sdf>
"""


def sdf_world(p):
    return f"""<?xml version="1.0"?>
<!-- {NOTE} -->
<sdf version="1.10">
  <world name="pendulum_world">
    <gravity>0 0 {-p.gravity}</gravity>
    <physics name="1ms" type="dart"><max_step_size>0.001</max_step_size><real_time_factor>1</real_time_factor></physics>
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
  <description>Direct-drive single pendulum, generated from the CAD.</description>
</model>
"""


def compound(parts, moving=None):
    chosen = [q for q in parts if moving is None or q.moving == moving]
    return cq.Compound.makeCompound([q.solid.val() for q in chosen])


def parts_table(parts):
    lines = ["| Part | Made | Moves | Mass (g) |", "|---|---|---|---|"]
    for q in parts:
        lines.append(f"| {q.name} | {q.made} | {'yes' if q.moving else 'no'} "
                     f"| {part_props(q)[0] * 1e3:.2f} |")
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
    jig = magnet_jig(p, stations(p))
    cq.exporters.export(jig, str(out / "print" / "magnet_jig_tool.stl"), tolerance=0.05)
    for name, moving in (("base", False), ("arm", True)):
        for folder in (out / "mujoco" / "meshes", model / "meshes"):
            compound(parts, moving).exportStl(str(folder / f"{name}.stl"), 0.1, 0.3)

    data = plant(p, parts)
    data["mechanism_status"] = load_sheet()["mechanism"]["status"]
    (out / "plant_parameters.json").write_text(json.dumps(data, indent=2) + "\n")
    (out / "parts.md").write_text(f"<!-- {NOTE} -->\n" + parts_table(parts))
    (out / "mujoco" / "pendulum.xml").write_text(mjcf(p, parts))
    (model / "model.sdf").write_text(sdf_model(p, parts))
    (model / "model.config").write_text(MODEL_CONFIG)
    (out / "gazebo" / "world.sdf").write_text(sdf_world(p))
    return data


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", default=HARDWARE / "generated")
    print(json.dumps(write_all(parser.parse_args().out), indent=2))
