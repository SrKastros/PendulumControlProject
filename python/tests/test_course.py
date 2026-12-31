"""What the lessons in ``curso`` say, checked by running their demos."""

import importlib.util
import json

import numpy as np
import pytest
import torch

from pendulum_lab.bench import Bench, Goal, Model
from pendulum_lab.link import Controller
from pendulum_lab.model import DoublePendulum
from pendulum_lab.robot import Robot, repository

pytestmark = pytest.mark.skipif(
    not (repository() / "build/libpendulum_c.so").exists(), reason="the C++ project is not built"
)


def lesson(name: str, file: str = "demo"):
    path = repository() / "curso" / name / f"{file}.py"
    spec = importlib.util.spec_from_file_location(f"{file}_{name[:2]}", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_the_numpy_model_equals_the_one_for_training():
    random, model, other = np.random.default_rng(5), Model(), DoublePendulum(Robot.load())
    for _ in range(50):
        state = random.uniform(-3, 3, 4)
        torque = random.uniform(-0.4, 0.4, 2)
        single = [
            torch.tensor(x, dtype=torch.float32)[None] for x in (state[:2], state[2:], torque)
        ]
        got = model.derivative(state, torque)[2:]
        np.testing.assert_allclose(
            got, other.acceleration(*single)[0].numpy(), rtol=2e-3, atol=2e-3
        )


def test_the_bench_agrees_with_pendulum_sim():
    assert Bench().run(Controller("mpc")).largest_error().max() < 0.6


def test_a_push_on_link_2_leaves_the_shoulder_alone():
    """Motor 2 stands in the tower, and an outside torque enters the equations like its torque."""
    bench = Bench(push=lambda time: (0.0, 0.05), ideal=True)
    run = bench.run(lesson("01-modelo").MotorsOff(), (), 0.05)
    assert run.state[-1, 1] > 20 * abs(run.state[-1, 0])


def test_model():
    equations, mujoco = lesson("01-modelo").experiment()
    assert np.degrees(np.abs(equations - mujoco.state)[:, :2]).max() < 3.0


def test_pid():
    demo = lesson("02-pid")
    jumps, saturated, tours = demo.terms(), demo.windup(), demo.tour()
    assert np.ptp(jumps["P"].error[-250:, 0]) > 100.0
    assert -11.0 < jumps["PD"].error[-1, 0] < -9.0
    assert abs(jumps["PID"].error[-1, 0]) < 0.5
    beyond = [np.degrees(run.state[:, 0].max()) - 170.0 for run in saturated.values()]
    assert beyond[0] > 150.0 and beyond[1] < 20.0
    assert tours["PID"].largest_error().max() > 3.0
    assert tours["PID + modelo"].largest_error().max() < 0.4


def test_observer():
    run, speeds, without = lesson("03-observador").experiment()
    rms = {
        name: np.sqrt(np.mean((speed - run.state[:, 2:]) ** 2)) for name, speed in speeds.items()
    }
    assert rms["Kalman"] < 0.5 * rms["resta"] < 0.5 * rms["resta filtrada"]
    assert without.roughness()[0] > 2.0 * run.roughness()[0]


def test_lqr():
    demo = lesson("04-lqr")
    gain, a, b = demo.lqr_gain(demo.UPRIGHT, 25.0)
    assert demo.poles(a).real.max() > 8.0
    assert demo.poles(a - b @ gain).real.max() < -15.0
    runs = demo.tradeoff((8.0, 25.0))
    assert runs[25.0].largest_error()[0] < 0.5 < 1.0 < runs[8.0].largest_error()[0]
    assert runs[25.0].roughness()[0] > runs[8.0].roughness()[0]


def test_mpc():
    demo = lesson("05-mpc")
    free, limited = demo.experiment().values()
    assert free.state[:, 2].max() > 12.0
    assert limited.state[:, 2].max() < 6.3
    assert abs(limited.error[-1, 0]) < 1.0
    short = Bench().run(demo.Mpc(1, terminal=False), seconds=1.5).largest_error().max()
    riccati = Bench().run(demo.Mpc(1), seconds=1.5).largest_error().max()
    assert short > 5.0 and riccati < 1.0


def test_imitation():
    demo = lesson("06-imitacion")
    random, data = np.random.default_rng(0), ([], [])
    demo.collect(Bench(), Controller("mpc"), demo.Expert(), random, data)
    run = Bench().run(demo.Student().learn(*data, steps=1000))
    assert run.largest_error().max() < 10.0


def test_reinforcement():
    runs = lesson("07-refuerzo").experiment()
    early, later, trained, mpc = runs.values()
    assert early.largest_error().max() > later.largest_error().max() > trained.largest_error().max()
    assert trained.largest_error().max() < 1.0
    # The policy that the rl controller ships with is about as quiet as the MPC.
    assert (trained.roughness() < 2.0 * mpc.roughness()).all()


def test_ppo_learns_something(tmp_path):
    policy = lesson("07-refuerzo", "ppo").train(robots=64, updates=2)
    policy.save(tmp_path / "policy.json")
    assert json.loads((tmp_path / "policy.json").read_text())["mode"] == "torque"
    command = Controller("rl", tmp_path / "policy.json").compute(np.zeros(4), np.zeros(6))
    assert np.isfinite(command[1]).all()


def test_identification():
    demo = lesson("08-robot-real")
    parameters, condition, before, after = demo.experiment()
    real = demo.true_parameters()
    assert condition < 20.0
    known = [0, 1, 2, 3, 4, 7, 8]  # Viscous friction is too small to be found.
    np.testing.assert_allclose(parameters[known], real[known], rtol=0.06)
    assert after.largest_error().max() < 0.3 * before.largest_error().max()


def test_a_goal_can_spin_a_link():
    run = Bench().run(Controller("pid"), (Goal(0.1, 1, 5.0, spin=True),), 2.0)
    assert run.state[-1, 1] > 2.0 * np.pi
    assert abs(run.state[-1, 3] - 5.0) < 0.3
