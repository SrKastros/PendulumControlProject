"""Isaac Lab against the equations of motion. Skipped where Isaac Lab is not installed."""

import json

import numpy as np
import pytest
import torch

pytest.importorskip("isaaclab", reason="Isaac Lab is not installed")

from pendulum_lab.robot import PERIOD, SUBSTEPS, repository
from pendulum_lab.task import OBSERVATIONS, PRIVILEGED, Randomization, TaskConfig
from pendulum_lab.train import make_env

ROBOTS = 8
STEP = PERIOD / SUBSTEPS
CONFIG = TaskConfig(randomization=Randomization.none())


@pytest.fixture(scope="module")
def isaac():
    torch.manual_seed(1)
    env = make_env("isaac", ROBOTS, CONFIG, "cpu", 1)
    yield env
    env.close()


def acceleration(state, torque, friction):
    """The equations of motion with the numbers of the 3D model. docs/model.md derives them."""
    plant = json.loads((repository() / "hardware/generated/plant_parameters.json").read_text())
    up, low, length, g = plant["upper"], plant["lower"], plant["upper_length"], plant["gravity"]
    first = up["inertia_about_com"] + up["drive_inertia"]
    first += up["mass"] * up["joint_to_com"] ** 2 + low["mass"] * length**2
    second = low["inertia_about_com"] + low["drive_inertia"]
    second += low["mass"] * low["joint_to_com"] ** 2
    coupling = low["mass"] * length * low["joint_to_com"]
    weight = np.array([up["mass"] * up["joint_to_com"] + low["mass"] * length, coupling / length])
    angle, rate = state[:, :2], state[:, 2:]
    difference = angle[:, 0] - angle[:, 1]
    push = coupling * np.sin(difference)
    load = torque + friction(rate) - g * weight * np.sin(angle)
    load += np.stack((-push * rate[:, 1] ** 2, push * rate[:, 0] ** 2), axis=1)
    mixed = coupling * np.cos(difference)
    both = np.stack(
        (second * load[:, 0] - mixed * load[:, 1], first * load[:, 1] - mixed * load[:, 0]), axis=1
    )
    return both / (first * second - mixed**2)[:, None]


def test_the_links_move_as_the_equations_say(isaac):
    env = isaac.unwrapped
    env.task._coulomb[:] = torch.tensor(env.task.robot.friction_coulomb)
    env.task._viscous[:] = torch.tensor(env.task.robot.friction_viscous)
    spread = torch.linspace(-1.0, 1.0, ROBOTS)[:, None]
    env.place(
        torch.arange(ROBOTS),
        spread * torch.tensor([[2.5, -1.7]]),
        spread * torch.tensor([[-2.0, 4.0]]),
    )
    env.sim.forward()
    env.scene.update(STEP)
    expected = torch.cat(env.state(), dim=1).double().numpy()
    torque = np.array([0.1, 0.02])
    sent = torch.tensor(torque, dtype=torch.float32).repeat(ROBOTS, 1)

    def friction(rate):
        return env.task.friction_torque(torch.from_numpy(rate)).numpy()

    for _ in range(200):
        env.apply(sent, env.state()[1])
        env.scene.write_data_to_sim()
        env.sim.step(render=False)
        env.scene.update(STEP)
        for _ in range(5):
            expected[:, 2:] += 0.2 * STEP * acceleration(expected, torque, friction)
            expected[:, :2] += 0.2 * STEP * expected[:, 2:]
    assert np.abs(expected[:, 2:]).max() > 8.0
    np.testing.assert_allclose(env.state()[0].numpy(), expected[:, :2], atol=0.01)
    np.testing.assert_allclose(env.state()[1].numpy(), expected[:, 2:], atol=0.05)


def test_an_episode_has_the_shapes_and_rewards_of_the_task(isaac):
    observations = isaac.get_observations()
    assert observations["policy"].shape == (ROBOTS, OBSERVATIONS)
    assert observations["critic"].shape == (ROBOTS, OBSERVATIONS + PRIVILEGED)
    lost = 0
    for _ in range(300):
        observations, reward, done, _ = isaac.step(torch.ones(ROBOTS, 2))
        assert torch.isfinite(observations["critic"]).all() and torch.isfinite(reward).all()
        lost += int(done.sum())
    assert lost > 0
