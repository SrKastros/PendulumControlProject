"""Release the pendulum in headless Gazebo and print "time angle velocity" lines.

Needs the Gazebo Harmonic Python bindings (gz.sim8). test_simulators.py runs it.
Usage: gazebo_swing.py WORLD START_ANGLE TORQUE STEPS
"""

import sys

from gz.sim8 import Joint, Model, TestFixture, World, world_entity

world_file, start, torque, steps = (
    sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), int(sys.argv[4]))
fixture = TestFixture(world_file)
state = {"joint": None}
rows = []


def pre_update(info, ecm):
    if state["joint"] is None:
        model = World(world_entity(ecm)).model_by_name(ecm, "pendulum")
        state["joint"] = joint = Joint(Model(model).joint_by_name(ecm, "pivot"))
        joint.enable_position_check(ecm)
        joint.enable_velocity_check(ecm)
        joint.reset_position(ecm, [start])
        joint.reset_velocity(ecm, [0.0])
    if torque:
        state["joint"].set_force(ecm, [torque])


def post_update(info, ecm):
    q, v = state["joint"].position(ecm), state["joint"].velocity(ecm)
    if q and v:
        rows.append((info.sim_time.total_seconds(), q[0], v[0]))


fixture.on_pre_update(pre_update)
fixture.on_post_update(post_update)
fixture.finalize()
fixture.server().run(True, steps, False)
for i, (_, q, v) in enumerate(rows):
    print(i, repr(q), repr(v))
