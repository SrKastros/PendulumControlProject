"""The task in MuJoCo, for many robots on the cores of the processor."""

import copy as copying
import os

import mujoco
import numpy as np
import torch
from mujoco import rollout

from .robot import MJCF, PERIOD, SUBSTEPS, repository
from .task import TaskConfig, TrackingTask


class MujocoEnv:
    """Robots in MuJoCo with the interface of ``rsl_rl.env.VecEnv``.

    MuJoCo integrates every robot with its own masses and friction. The torques come from the task.

    Attributes:
        task: Motion, observations, rewards and drives.
    """

    num_actions = 2

    def __init__(
        self,
        robots: int = 1024,
        config: TaskConfig | None = None,
        device: str = "cpu",
        threads: int | None = None,
    ) -> None:
        """Creates the robots.

        Args:
            robots: Number of robots.
            config: Settings of the task.
            device: Device of the tensors. The physics always runs on the processor.
            threads: Threads of the physics; all cores by default.
        """
        self.num_envs = robots
        self.device = device
        self.task = TrackingTask(robots, device, config)
        self.cfg = self.task.config
        self.max_episode_length = round(self.cfg.episode_length / PERIOD)
        self.episode_length_buf = torch.zeros(robots, dtype=torch.long, device=device)
        self.extras: dict = {}

        # Without the shapes, which weigh nothing, a robot takes kilobytes instead of megabytes.
        spec = mujoco.MjSpec.from_file(str(repository() / MJCF))
        for shape in (*spec.geoms, *spec.meshes):
            spec.delete(shape)
        base = spec.compile()
        base.opt.timestep = PERIOD / SUBSTEPS
        self._models = [
            self._vary(base, mass, friction)
            for mass, friction in zip(
                self.task.mass.tolist(), self.task.friction.tolist(), strict=True
            )
        ]
        threads = threads or len(os.sched_getaffinity(0))
        self._data = [mujoco.MjData(base) for _ in range(threads)]
        self._pool = rollout.Rollout(nthread=threads)
        self._spec = mujoco.mjtState.mjSTATE_FULLPHYSICS
        self._state = np.zeros((robots, 1, mujoco.mj_stateSize(base, self._spec)))
        self._control = np.zeros((robots, 1, 2))
        self.reset()

    @staticmethod
    def _vary(base: mujoco.MjModel, mass: list[float], friction: list[float]) -> mujoco.MjModel:
        copy = copying.copy(base)
        for body, factor in zip(("upper", "lower"), mass, strict=True):
            copy.body(body).mass *= factor
            copy.body(body).inertia *= factor
        copy.dof_frictionloss[0] *= friction[0]
        copy.dof_damping[0] *= friction[0]
        copy.tendon_frictionloss[0] *= friction[1]
        copy.tendon_damping[0] *= friction[1]
        mujoco.mj_setConst(copy, mujoco.MjData(copy))
        return copy

    def close(self) -> None:
        """Stops the threads of the physics."""
        self._pool.close()

    def state(self) -> tuple[torch.Tensor, torch.Tensor]:
        """Returns the absolute angles [rad] and speeds [rad/s] of all links."""
        # The state holds the time, then the joint angles and speeds. The elbow is relative.
        joint = torch.from_numpy(self._state[:, 0, 1:5].astype(np.float32)).to(self.device)
        return joint[:, 0:2].cumsum(dim=1), joint[:, 2:4].cumsum(dim=1)

    def set_state(self, robots: torch.Tensor, angle: torch.Tensor, rate: torch.Tensor) -> None:
        """Places the links of some robots."""
        index = robots.cpu().numpy()
        joint = torch.cat((angle, rate), dim=1).double().cpu().numpy()
        joint[:, 1] -= joint[:, 0]
        joint[:, 3] -= joint[:, 2]
        self._state[index, 0, 0] = 0.0
        self._state[index, 0, 1:5] = joint

    def reset(self) -> tuple[dict[str, torch.Tensor], dict]:
        """Starts new episodes for all robots."""
        self._reset(torch.arange(self.num_envs, device=self.device))
        self._observations = self.task.observe(*self.state())
        return self.get_observations(), {}

    def _reset(self, robots: torch.Tensor) -> None:
        self.set_state(robots, *self.task.reset(robots))
        self.episode_length_buf[robots] = 0

    def get_observations(self):
        """Returns the latest observations as a TensorDict."""
        from tensordict import TensorDict

        return TensorDict(self._observations, batch_size=[self.num_envs])

    def step(self, actions: torch.Tensor):
        """Runs one control period.

        Args:
            actions: Output of the policy, shape (robots, 2).

        Returns:
            Observations, rewards, whether each episode ended, and extra information.
        """
        self.task.command(actions.to(self.device))
        for substep in range(SUBSTEPS):
            torque = self.task.torque(substep, *self.state())
            self._control[:, 0] = torque.double().cpu().numpy()
            self._pool.rollout(
                self._models,
                self._data,
                self._state[:, 0].copy(),
                self._control,
                skip_checks=True,
                nstep=1,
                state=self._state,
            )
        self.episode_length_buf += 1
        reward, lost = self.task.advance(*self.state())
        late = self.episode_length_buf >= self.max_episode_length
        done = lost | late
        error = self.task.tracking_error().abs().mean(dim=0) * 180.0 / torch.pi
        self.extras = {
            "time_outs": late & ~lost,
            "log": {
                "/upper_error_deg": error[0],
                "/lower_error_deg": error[1],
                "/lost": lost.float().mean(),
            },
        }
        self._observations = self.task.observe(*self.state())
        ended = done.nonzero().squeeze(-1)
        if len(ended) > 0:
            self.extras["final_obs"] = self.get_observations().clone()
            self._reset(ended)
            fresh = self.task.observe(*self.state(), ended)
            for name, values in fresh.items():
                self._observations[name][ended] = values
        return self.get_observations(), reward, done.long(), self.extras
