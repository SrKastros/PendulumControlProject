"""Isaac Lab against the equations of motion. Skipped where Isaac Lab is not installed."""

import pytest
import torch

pytest.importorskip("isaaclab", reason="Isaac Lab is not installed")

from pendulum_lab.model import DoublePendulum
from pendulum_lab.robot import PERIOD, SUBSTEPS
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


def test_the_links_move_as_the_equations_say(isaac):
    env = isaac.unwrapped
    spread = torch.linspace(-1.0, 1.0, ROBOTS)[:, None]
    env.place(
        torch.arange(ROBOTS),
        spread * torch.tensor([[2.5, -1.7]]),
        spread * torch.tensor([[-2.0, 4.0]]),
    )
    env.sim.forward()
    env.scene.update(STEP)
    model = DoublePendulum(env.task.robot)
    angle, rate = (x.clone() for x in env.state())
    torque = torch.tensor([[0.1, 0.02]]).repeat(ROBOTS, 1)
    for _ in range(200):
        env.apply(torque, env.state()[1])
        env.scene.write_data_to_sim()
        env.sim.step(render=False)
        env.scene.update(STEP)
        angle, rate = model.step(angle, rate, torque, STEP)
    assert rate.abs().max() > 8.0
    torch.testing.assert_close(env.state()[0], angle, atol=0.01, rtol=0.0)
    torch.testing.assert_close(env.state()[1], rate, atol=0.05, rtol=0.0)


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
