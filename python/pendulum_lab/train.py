"""Training with PPO (RSL-RL), and a check of a policy on many robots."""

import json
import time
from dataclasses import asdict
from pathlib import Path

import torch

from .policy import Policy
from .robot import PERIOD, repository
from .task import Randomization, TaskConfig

SIMULATORS = ("mujoco", "isaac")
"""Simulators that can train."""

HIDDEN = (64, 64)
"""Hidden layers of the policy; small, because it also runs on the Raspberry Pi."""


def ppo_config(seed: int = 1, save_interval: int = 100) -> dict:
    """Returns the settings of RSL-RL, the same for both simulators."""
    return {
        "class_name": "OnPolicyRunner",
        "seed": seed,
        "num_steps_per_env": 32,
        "save_interval": save_interval,
        "run_name": "",
        "logger": "tensorboard",
        "obs_groups": {"actor": ["policy"], "critic": ["critic"]},
        "actor": {
            "class_name": "MLPModel",
            "hidden_dims": list(HIDDEN),
            "activation": "elu",
            "obs_normalization": True,
            "distribution_cfg": {
                "class_name": "GaussianDistribution",
                "init_std": 0.5,
                "std_type": "scalar",
                # Below some 0.03 a policy hardly changes any more, however much it could improve.
                "std_range": (0.03, 1.0),
            },
        },
        "critic": {
            "class_name": "MLPModel",
            "hidden_dims": [128, 128],
            "activation": "elu",
            "obs_normalization": True,
        },
        "algorithm": {
            "class_name": "PPO",
            "num_learning_epochs": 5,
            "num_mini_batches": 4,
            "clip_param": 0.2,
            "gamma": 0.995,
            # A link answers within some 40 control periods, longer than the usual 0.95 looks.
            "lam": 0.98,
            "value_loss_coef": 1.0,
            "entropy_coef": 0.003,
            "learning_rate": 1.0e-3,
            "max_grad_norm": 1.0,
            "use_clipped_value_loss": True,
            "schedule": "adaptive",
            "desired_kl": 0.01,
        },
    }


def make_env(simulator: str, robots: int, config: TaskConfig, device: str, seed: int):
    """Creates the task in one of the ``SIMULATORS``, with the interface of RSL-RL."""
    if simulator == "mujoco":
        from .mujoco_env import MujocoEnv

        return MujocoEnv(robots, config, device)
    if simulator == "isaac":
        from .isaac_env import make_isaac_env

        return make_isaac_env(robots, config, device, seed)
    raise ValueError(f"unknown simulator {simulator}")


def train(
    simulator: str = "mujoco",
    robots: int = 2048,
    iterations: int = 500,
    mode: str = "torque",
    seed: int = 1,
    device: str = "cpu",
    output: Path | None = None,
    resume: Path | None = None,
) -> Path:
    """Trains a policy and writes it as a policy file.

    Args:
        simulator: One of ``SIMULATORS``.
        robots: Robots that are simulated at once.
        iterations: Updates of the network.
        mode: Control mode of the commands.
        seed: Seed of all random numbers.
        device: Device of the networks, and of the physics in Isaac Lab.
        output: Folder of the run; ``logs/<simulator>_<mode>_<time>`` by default.
        resume: Checkpoint to go on from.

    Returns:
        The policy file, ``policy.json`` in the folder of the run.
    """
    from rsl_rl.runners import OnPolicyRunner

    torch.manual_seed(seed)
    output = output or repository() / f"logs/{simulator}_{mode}_{time.strftime('%Y%m%d_%H%M%S')}"
    output.mkdir(parents=True, exist_ok=True)
    config = TaskConfig(mode=mode)
    settings = ppo_config(seed)
    (output / "settings.json").write_text(
        json.dumps({"task": asdict(config), "ppo": settings, "robots": robots}, indent=2)
    )
    env = make_env(simulator, robots, config, device, seed)
    activation = settings["actor"]["activation"]
    runner = OnPolicyRunner(env, settings, log_dir=str(output), device=device)
    if resume is not None:
        runner.load(str(resume), map_location=device)
    runner.learn(iterations, init_at_random_ep_len=True)
    policy = Policy.from_state(runner.alg.get_policy().state_dict(), mode, activation)
    samples = robots * iterations * settings["num_steps_per_env"]
    note = f"Trained in {simulator} with {samples:.3g} samples, seed {seed}."
    policy.save(output / "policy.json", note)
    env.close()
    return output / "policy.json"


@torch.inference_mode()
def evaluate(
    policy: Policy,
    simulator: str = "mujoco",
    robots: int = 256,
    seconds: float = 10.0,
    nominal: bool = False,
    device: str = "cpu",
    seed: int = 100,
) -> dict[str, list[float] | float]:
    """Lets a policy control many robots with goals it has not seen.

    Args:
        policy: Policy to check.
        simulator: One of ``SIMULATORS``.
        robots: Number of robots.
        seconds: Simulated time.
        nominal: All robots equal the model, instead of differing at random.
        device: Device of the task.
        seed: Seed of the robots and goals.

    Returns:
        Median and 99th percentile of the angle error of both links [deg], after the first second
        of each episode, and the share of episodes that lost the motion.
    """
    torch.manual_seed(seed)
    config = TaskConfig(mode=policy.mode)
    if nominal:
        config.randomization = Randomization.none()
    env = make_env(simulator, robots, config, device, seed)
    policy = policy.to(device)
    observations = env.get_observations()
    errors, lost, started = [], 0.0, robots
    for _ in range(round(seconds / PERIOD)):
        observations, _, done, extras = env.step(policy(observations["policy"]))
        ended = done.bool() & ~extras["time_outs"].bool()
        lost += float(ended.sum())
        started += int(done.sum())
        settled = env.episode_length_buf > round(1.0 / PERIOD)
        errors.append(task_of(env).tracking_error()[settled].abs())
    env.close()
    error = torch.cat(errors) * 180.0 / torch.pi
    return {
        "median_deg": [float(x) for x in error.median(dim=0).values],
        "percentile_99_deg": [
            float(column.kthvalue(max(1, int(0.99 * len(column)))).values) for column in error.T
        ],
        "lost": lost / started,
    }


def task_of(env):
    """Returns the ``TrackingTask`` inside an environment."""
    return env.task if hasattr(env, "task") else env.unwrapped.task
