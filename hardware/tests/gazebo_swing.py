"""Release the pendulum in headless Gazebo and print "step shoulder elbow" lines.

Needs the Gazebo Harmonic Python bindings (gz.sim8). test_simulators.py runs it.
Usage: gazebo_swing.py WORLD SHOULDER_START ELBOW_START TORQUE STEPS
"""

import sys

from gz.sim8 import Joint, Model, TestFixture, World, world_entity

world_file, torque, steps = sys.argv[1], float(sys.argv[4]), int(sys.argv[5])
start = {"shoulder": float(sys.argv[2]), "elbow": float(sys.argv[3])}
fixture = TestFixture(world_file)
joints = {}
rows = []


def pre_update(info, ecm):
    if not joints:
        model = Model(World(world_entity(ecm)).model_by_name(ecm, "pendulum"))
        for name, angle in start.items():
            joints[name] = joint = Joint(model.joint_by_name(ecm, name))
            joint.enable_position_check(ecm)
            joint.reset_position(ecm, [angle])
            joint.reset_velocity(ecm, [0.0])
    if torque:
        joints["shoulder"].set_force(ecm, [torque])


def post_update(info, ecm):
    angles = [joints[name].position(ecm) for name in start]
    if all(angles):
        rows.append([a[0] for a in angles])


fixture.on_pre_update(pre_update)
fixture.on_post_update(post_update)
fixture.finalize()
fixture.server().run(True, steps, False)
for i, (shoulder, elbow) in enumerate(rows):
    print(i, repr(shoulder), repr(elbow))
