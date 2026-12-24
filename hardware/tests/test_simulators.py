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


def equation(d, start, torque, steps, friction):
    """Fourth-order Runge-Kutta on the pendulum equation, from the parameter file."""
    b = d["friction_viscous"] if friction else 0.0
    fc = d["friction_coulomb"] if friction else 0.0

    def acc(q, v):
        drag = b * v + fc * math.tanh(v / 1e-3)
        return (torque - drag - d["gravity_torque_max"] * math.sin(q)) / d[
            "total_inertia_about_pivot"]

    q, v, rows = start, 0.0, []
    for _ in range(steps):
        rows.append((q, v))
        n = 10
        h = DT / n
        for _ in range(n):
            k1 = acc(q, v)
            k2 = acc(q + h / 2 * v, v + h / 2 * k1)
            k3 = acc(q + h / 2 * (v + h / 2 * k1), v + h / 2 * k2)
            k4 = acc(q + h * (v + h / 2 * k2), v + h * k3)
            q, v = (q + h * v + h * h / 6 * (k1 + k2 + k3),
                    v + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4))
    return np.array(rows)


def run_mujoco(out, start, torque, steps, friction):
    model = mujoco.MjModel.from_xml_path(str(out / "mujoco" / "pendulum.xml"))
    if not friction:
        model.dof_damping[:] = 0
        model.dof_frictionloss[:] = 0
    data = mujoco.MjData(model)
    data.qpos[0], data.ctrl[0] = start, torque
    rows = []
    for _ in range(steps):
        rows.append((data.qpos[0], data.qvel[0]))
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
            assert frictionless != text
            model.write_text(frictionless)
        result = subprocess.run(
            [GAZEBO_PYTHON, str(Path(__file__).with_name("gazebo_swing.py")),
             str(folder / "world.sdf"), str(start), str(torque), str(steps)],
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


def test_mujoco_inertia_matches_the_sheet(out, d):
    model = mujoco.MjModel.from_xml_path(str(out / "mujoco" / "pendulum.xml"))
    model.dof_frictionloss[:] = 0
    data = mujoco.MjData(model)
    data.qpos[0] = math.pi / 2
    mujoco.mj_forward(model, data)
    assert data.qfrc_bias[0] == pytest.approx(d["gravity_torque_max"], rel=1e-6)
    inertia = -data.qfrc_bias[0] / data.qacc[0]
    assert inertia == pytest.approx(d["total_inertia_about_pivot"], rel=1e-6)


# Start angle, motor torque, friction on, largest allowed angle error (rad).
CASES = {
    "small free swing": (0.2, 0.0, False),
    "large free swing": (2.5, 0.0, False),
    "motor torque": (0.0, 0.03, False),
    "swing with friction": (2.0, 0.0, True),
}


@pytest.mark.parametrize("case", CASES)
def test_mujoco_follows_the_equation(out, d, case):
    start, torque, friction = CASES[case]
    want = equation(d, start, torque, 3000, friction)
    got = run_mujoco(out, start, torque, 3000, friction)
    error = np.abs(got - want)[:, 0].max()
    print(f"MuJoCo, {case}: largest angle error {error:.5f} rad")
    assert error < (0.02 if friction else 0.001)


@gazebo
@pytest.mark.parametrize("case", CASES)
def test_gazebo_follows_the_equation(out, d, case):
    start, torque, friction = CASES[case]
    want = equation(d, start, torque, 3000, friction)
    got = run_gazebo(out, start, torque, 3000, friction)
    n = min(len(got), len(want)) - 2
    assert n > 2900
    # Gazebo may report the first state one step early or late.
    error = min(np.abs(got[k:k + n, 0] - want[j:j + n, 0]).max()
                for k, j in ((0, 0), (1, 0), (0, 1)))
    print(f"Gazebo, {case}: largest angle error {error:.5f} rad")
    assert error < 0.02
