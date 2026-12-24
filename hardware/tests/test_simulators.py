"""Both simulator models must load and move like the plain equation of motion."""

import json
import math
import os
import re
import subprocess
import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest

GAZEBO_PYTHON = os.environ.get("GAZEBO_PYTHON", sys.executable)
DT = 0.001
GAZEBO_STEPS = 10  # Gazebo steps in one DT


def equation(d, start, torque, steps, friction):
    """Runge-Kutta on the double pendulum's equations, from the parameter file.

    Uses absolute angles inside, and returns shoulder and elbow angles.
    """
    up, low, g, length = d["upper"], d["lower"], d["gravity"], d["upper_length"]
    k = 1.0 if friction else 0.0
    m2l2 = low["mass"] * low["joint_to_com"]
    m11 = (up["inertia_about_com"] + up["mass"] * up["joint_to_com"] ** 2 + d["rotor_inertia"]
           + low["mass"] * length**2)
    m22 = low["inertia_about_com"] + m2l2 * low["joint_to_com"]

    def drag(link, w):
        return k * (link["friction_viscous"] * w
                    + link["friction_coulomb"] * math.tanh(w / 1e-3))

    def rate(x):
        a, b, va, vb = x
        gap = b + low["com_offset_angle"] - a
        c, s = m2l2 * length * math.cos(gap), m2l2 * length * math.sin(gap)
        elbow = drag(low, vb - va)
        f1 = (torque - drag(up, va) + elbow + s * vb * vb
              - g * up["mass"] * up["joint_to_com"] * math.sin(a + up["com_offset_angle"])
              - g * low["mass"] * length * math.sin(a))
        f2 = -elbow - s * va * va - g * m2l2 * math.sin(b + low["com_offset_angle"])
        det = m11 * m22 - c * c
        return va, vb, (m22 * f1 - c * f2) / det, (m11 * f2 - c * f1) / det

    def step(x, slope, h):
        return [xi + h * si for xi, si in zip(x, slope)]

    x, rows, n = [start[0], start[0] + start[1], 0.0, 0.0], [], 20 if friction else 4
    h = DT / n
    for _ in range(steps):
        rows.append((x[0], x[1] - x[0]))
        for _ in range(n):
            k1 = rate(x)
            k2 = rate(step(x, k1, h / 2))
            k3 = rate(step(x, k2, h / 2))
            k4 = rate(step(x, k3, h))
            x = [xi + h / 6 * (p + 2 * q + 2 * r + s)
                 for xi, p, q, r, s in zip(x, k1, k2, k3, k4)]
    return np.array(rows)


def run_mujoco(out, start, torque, steps, friction):
    model = mujoco.MjModel.from_xml_path(str(out / "mujoco" / "pendulum.xml"))
    if not friction:
        model.dof_damping[:] = 0
        model.dof_frictionloss[:] = 0
    data = mujoco.MjData(model)
    data.qpos[:], data.ctrl[0] = start, torque
    rows = []
    for _ in range(steps):
        rows.append(tuple(data.qpos))
        mujoco.mj_step(model, data)
    return np.array(rows)


def run_gazebo(out, start, torque, steps, friction):
    folder = out / "gazebo"
    model = folder / "models" / "pendulum" / "model.sdf"
    text = model.read_text()
    env = os.environ | {"GZ_SIM_RESOURCE_PATH": str(folder / "models"),
                        "GZ_PARTITION": f"pendulum_test_{os.getpid()}"}
    try:
        if not friction:
            frictionless = re.sub(r"<dynamics>.*?</dynamics>", "", text)
            assert frictionless.count("<dynamics>") == 0 and frictionless != text
            model.write_text(frictionless)
        result = subprocess.run(
            [GAZEBO_PYTHON, str(Path(__file__).with_name("gazebo_swing.py")),
             str(folder / "world.sdf"), *map(str, start), str(torque),
             str(steps * GAZEBO_STEPS)],
            env=env, capture_output=True, text=True, timeout=120)
    finally:
        model.write_text(text)
    lines = [r for r in result.stdout.splitlines() if re.match(r"\d+ \S+ \S+$", r)]
    assert lines, result.stdout + result.stderr
    return np.array([[float(x) for x in r.split()[1:]] for r in lines])


gazebo = pytest.mark.skipif(
    subprocess.run([GAZEBO_PYTHON, "-c", "import gz.sim8"], capture_output=True).returncode != 0,
    reason="Gazebo Harmonic Python bindings not found; set GAZEBO_PYTHON")


@pytest.fixture(scope="module")
def d(out):
    return json.loads((out / "plant_parameters.json").read_text())


def test_mujoco_matches_the_parameter_file(out, d):
    """Mass matrix and gravity torques, with both links level and to the right."""
    model = mujoco.MjModel.from_xml_path(str(out / "mujoco" / "pendulum.xml"))
    data = mujoco.MjData(model)
    data.qpos[0] = math.pi / 2
    mujoco.mj_forward(model, data)
    assert data.qfrc_bias[0] == pytest.approx(
        d["shoulder_gravity_torque"] + d["elbow_gravity_torque"], rel=1e-4)
    assert data.qfrc_bias[1] == pytest.approx(d["elbow_gravity_torque"], rel=1e-4)
    columns = []
    for unit in np.eye(2):
        column = np.zeros(2)
        mujoco.mj_mulM(model, data, column, unit)
        columns.append(column)
    up, low = d["upper"], d["lower"]
    m2, l1, l2 = low["mass"], d["upper_length"], low["joint_to_com"]
    m22 = low["inertia_about_com"] + m2 * l2**2
    cross = m2 * l1 * l2 * math.cos(low["com_offset_angle"])
    m11 = (up["inertia_about_com"] + up["mass"] * up["joint_to_com"] ** 2 + d["rotor_inertia"]
           + m2 * l1**2 + m22 + 2 * cross)
    assert np.array(columns) == pytest.approx(
        np.array([[m11, m22 + cross], [m22 + cross, m22]]), rel=1e-6)


# Shoulder and elbow start angles, motor torque, friction on. A double pendulum is
# chaotic, so a long or violent swing would only test how errors grow.
CASES = {
    "small free swing": ((0.2, 0.1), 0.0, False),
    "large free swing": ((1.2, -0.6), 0.0, False),
    "motor torque": ((0.0, 0.0), 0.04, False),
    "swing with friction": ((1.0, 0.5), 0.0, True),
}
STEPS = 2000


@pytest.mark.parametrize("case", CASES)
def test_mujoco_follows_the_equation(out, d, case):
    want = equation(d, *CASES[case][:2], STEPS, CASES[case][2])
    got = run_mujoco(out, *CASES[case][:2], STEPS, CASES[case][2])
    error = np.abs(got - want).max()
    print(f"MuJoCo, {case}: largest angle error {error:.5f} rad")
    assert error < (0.02 if CASES[case][2] else 0.001)


@gazebo
@pytest.mark.parametrize("case", CASES)
def test_gazebo_follows_the_equation(out, d, case):
    """Over 1 s only: Gazebo's integration error, which shrinks in step with the
    time step, grows quickly after that in the large swing."""
    start, torque, friction = CASES[case]
    want = equation(d, start, torque, STEPS // 2, friction)
    got = run_gazebo(out, start, torque, STEPS // 2 + 1, friction)
    # Gazebo may report the first state a few steps early or late.
    error = min(np.abs(row[:len(want) - 2] - want[:len(row)][:len(want) - 2]).max()
                for row in (got[k::GAZEBO_STEPS] for k in range(GAZEBO_STEPS + 1)))
    assert len(got) > GAZEBO_STEPS * (len(want) - 2)
    print(f"Gazebo, {case}: largest angle error {error:.5f} rad")
    assert error < 0.01
