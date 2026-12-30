"""The Python task against the C++ code, which is the reference."""

import itertools

import numpy as np
import pytest
import torch

from pendulum_lab.drive import DriveStage, JointCommand
from pendulum_lab.link import Controller, Drive, Observer
from pendulum_lab.model import StateObserver
from pendulum_lab.mujoco_env import MujocoEnv
from pendulum_lab.policy import Policy
from pendulum_lab.robot import MODES, PERIOD, SUBSTEPS, Robot, repository
from pendulum_lab.task import OBSERVATIONS, Randomization, TaskConfig, TrackingTask

LIBRARY = repository() / "build/libpendulum_c.so"
needs_library = pytest.mark.skipif(not LIBRARY.exists(), reason="the C++ project is not built")


def calm(mode: str = "torque") -> TaskConfig:
    return TaskConfig(mode=mode, randomization=Randomization.none(), start_error=(0.0, 0.0))


def random_policy(mode: str) -> Policy:
    torch.manual_seed(3)
    sizes = (OBSERVATIONS, 8, 2)
    layers = [(0.5 * torch.randn(b, a), 0.1 * torch.randn(b)) for a, b in itertools.pairwise(sizes)]
    return Policy(mode, "elu", torch.zeros(OBSERVATIONS), torch.ones(OBSERVATIONS), layers)


@needs_library
@pytest.mark.parametrize("mode", MODES)
def test_the_drive_equals_the_one_in_cpp(mode):
    random = np.random.default_rng(1)
    stage = DriveStage(Robot.load(), 1)
    largest = 0.0
    with Drive() as expected:
        for _ in range(500):
            state = random.uniform(-1, 1, 4) * [0.2, 0.2, 12.0, 12.0]
            command = random.uniform(-1, 1, 6) * [0.2, 0.2, 8.0, 8.0, 0.5, 0.5]
            sent = JointCommand(
                mode, *(torch.tensor(command[i : i + 2])[None] for i in range(0, 6, 2))
            )
            got = stage.torque(
                sent, torch.tensor(state[:2])[None], torch.tensor(state[2:])[None], 0.0005
            )
            want = expected.torque(mode, command, state)
            largest = max(largest, abs(want).max())
            np.testing.assert_allclose(got[0].numpy(), want, atol=1e-5)
    assert largest > 0.4  # The limits were reached.


@needs_library
def test_the_observer_equals_the_one_in_cpp():
    random = np.random.default_rng(4)
    observer = StateObserver(Robot.load(), 1)
    with Observer() as expected:
        start = np.array([0.3, -0.2])
        expected.reset(start)
        observer.reset(slice(None), torch.tensor(start, dtype=torch.float32)[None])
        for k in range(400):
            angles = start + np.array([0.8 * np.sin(0.02 * k), -0.5 * np.sin(0.05 * k)])
            torque = random.uniform(-0.2, 0.2, 2)
            want = expected.update(angles, torque)
            observer.update(*(torch.tensor(x, dtype=torch.float32)[None] for x in (angles, torque)))
            got = torch.cat((observer.angle, observer.rate), dim=1)[0].numpy()
            np.testing.assert_allclose(got[:2], want[:2], atol=1e-4)
            np.testing.assert_allclose(got[2:], want[2:], atol=5e-3)


@needs_library
@pytest.mark.parametrize("mode", MODES)
def test_a_policy_gives_the_same_commands_in_cpp(mode, tmp_path):
    policy = random_policy(mode)
    policy.save(tmp_path / "policy.json")
    task = TrackingTask(1, config=calm(mode))
    task.reset(torch.arange(1))
    random = np.random.default_rng(2)
    with Controller("rl", tmp_path / "policy.json") as expected:
        for _ in range(300):
            wanted = (task.reference.angle, task.reference.rate, task.reference.acceleration)
            reference = torch.cat(wanted, dim=1)[0].double().numpy()
            angle = task.reference.angle + 0.02 * torch.tensor(random.uniform(-1, 1, (1, 2)))
            angle, rate = angle.float(), task.reference.rate
            action = policy(task.observe(angle, rate)["policy"])
            sent = task.command(action)
            for substep in range(SUBSTEPS):
                task.torque(substep, angle, rate)
            seen = torch.cat((task.observer.angle, task.observer.rate), dim=1)[0]
            got_mode, want = expected.compute(seen.double().numpy(), reference)
            assert got_mode == mode
            got = torch.cat((sent.position, sent.velocity, sent.torque), dim=1)[0]
            if mode != "position":
                want[:2] = 0.0
            np.testing.assert_allclose(got.numpy(), want, atol=2e-4)
            task.advance(angle, rate)


def test_the_reference_arrives_and_respects_the_limits():
    task = TrackingTask(64, config=calm())
    ref, robot = task.reference, task.robot
    target = 6.0 * torch.rand(64, 2) - 3.0
    everyone = torch.ones(64, 2, dtype=torch.bool)
    ref.set_goal(everyone, ~everyone, target)
    for _ in range(round(2.5 / PERIOD)):
        before = ref.rate
        ref.step()
        assert ref.rate.abs().max() <= robot.motion_speed * 1.0001
        assert (ref.rate - before).abs().max() <= robot.motion_acceleration * PERIOD * 1.001
    assert torch.allclose(torch.cos(ref.angle - target), torch.ones(64, 2), atol=1e-6)
    assert ref.rate.abs().max() == 0.0


def test_a_new_command_arrives_after_its_delay():
    config = calm()
    config.randomization.delay = (3, 3)
    task = TrackingTask(1, config=config)
    task.reset(torch.arange(1))
    zero = torch.zeros(1, 2)
    task.command(torch.full((1, 2), 0.5))
    torques = [float(task.torque(k, zero, zero)[0, 0]) for k in range(SUBSTEPS)]
    assert torques == pytest.approx([0.0] * 3 + [0.2] * 5)
    task._delay[:] = 10
    task.command(torch.full((1, 2), -0.5))
    torques = [float(task.torque(k, zero, zero)[0, 0]) for k in range(SUBSTEPS)]
    assert torques == pytest.approx([0.0] * 2 + [0.2] * 6)


def test_the_policy_file_keeps_the_numbers(tmp_path):
    policy = random_policy("velocity")
    policy.save(tmp_path / "policy.json")
    seen = torch.randn(5, OBSERVATIONS)
    torch.testing.assert_close(Policy.load(tmp_path / "policy.json")(seen), policy(seen))
    broken = (tmp_path / "policy.json").read_text().replace("policy-1", "policy-0")
    (tmp_path / "policy.json").write_text(broken)
    with pytest.raises(ValueError):
        Policy.load(tmp_path / "policy.json")


def test_mujoco_holds_the_links_with_the_torque_against_gravity():
    env = MujocoEnv(4, calm())
    level = torch.tensor([[torch.pi / 2, torch.pi / 2]]).repeat(4, 1)
    env.set_state(torch.arange(4), level, torch.zeros(4, 2))
    env.task.place(torch.arange(4), level)
    env.task._clock[:] = 10.0
    for _ in range(50):
        env.step(torch.tensor([[0.2028, 0.0099]]).repeat(4, 1) / env.task.robot.torque_limit)
    assert env.task.tracking_error().abs().max() < 0.01
    env.close()


def test_robots_differ_and_a_lost_robot_starts_again():
    torch.manual_seed(1)
    env = MujocoEnv(32)
    masses = {float(m.body("upper").mass[0]) for m in env._models}
    assert len(masses) == 32
    ended = torch.zeros(32, dtype=torch.long)
    for _ in range(400):
        observations, reward, done, extras = env.step(torch.ones(32, 2))
        assert torch.isfinite(observations["critic"]).all() and torch.isfinite(reward).all()
        assert not (extras["time_outs"] & (reward < -1.0)).any()
        ended += done
    assert (ended > 0).all()
    env.close()


def test_gymnasium_accepts_the_environment():
    gym = pytest.importorskip("gymnasium")
    from gymnasium.utils.env_checker import check_env

    from pendulum_lab import gym_env  # noqa: F401

    env = gym.make("PendulumTracking-v0")
    check_env(env.unwrapped, skip_render_check=True)
    env.close()
