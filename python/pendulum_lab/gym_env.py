"""One robot in MuJoCo as a Gymnasium environment, to try other learning libraries.

Importing this module registers ``PendulumTracking-v0``. For speed, use ``MujocoEnv``, which steps
thousands of robots at once.
"""

import gymnasium as gym
import numpy as np
import torch

from .mujoco_env import MujocoEnv
from .task import OBSERVATIONS, TaskConfig


class PendulumGymEnv(gym.Env):
    """The task for one robot, with arrays instead of tensors."""

    def __init__(self, config: TaskConfig | None = None) -> None:
        """Creates the robot. Each environment draws its own masses and friction."""
        self._env = MujocoEnv(1, config, threads=1)
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, (OBSERVATIONS,), np.float32)
        self.action_space = gym.spaces.Box(-1.0, 1.0, (2,), np.float32)

    def reset(self, *, seed: int | None = None, options: dict | None = None):
        """Starts an episode. The seed sets the random numbers of the whole package."""
        super().reset(seed=seed)
        if seed is not None:
            torch.manual_seed(seed)
        observations, _ = self._env.reset()
        return observations["policy"][0].numpy(), {}

    def step(self, action: np.ndarray):
        """Runs one control period."""
        sent = torch.as_tensor(np.asarray(action, np.float32)).unsqueeze(0)
        observations, reward, done, extras = self._env.step(sent)
        late = bool(extras["time_outs"][0])
        # The robot has already started again; Gymnasium wants to see where the episode ended.
        last = extras.get("final_obs", observations)
        return (
            last["policy"][0].numpy(),
            float(reward[0]),
            bool(done[0]) and not late,
            late,
            {},
        )

    def close(self) -> None:
        """Stops the physics."""
        self._env.close()


gym.register(id="PendulumTracking-v0", entry_point=PendulumGymEnv)
