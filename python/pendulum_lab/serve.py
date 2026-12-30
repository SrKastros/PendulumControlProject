"""MuJoCo or Isaac Lab as the robot of ``pendulum_rig --backend link``.

The program sends its CAN frames here, and the simulated ODrive of the C++ library turns them into
torques, exactly as with ``--backend sim``. Only the motion comes from the simulator.
"""

import contextlib
import time
from collections.abc import Iterator
from pathlib import Path

import numpy as np

from .link import Server
from .robot import MJCF, PERIOD, SUBSTEPS, repository

STEP = PERIOD / SUBSTEPS
"""Physics step [s]."""


class MujocoRobot:
    """The robot in MuJoCo, with a window if asked for."""

    def __init__(self, view: bool) -> None:
        """Loads the model."""
        import mujoco

        self._mujoco = mujoco
        self._model = mujoco.MjModel.from_xml_path(str(repository() / MJCF))
        self._model.opt.timestep = STEP
        self._data = mujoco.MjData(self._model)
        self._window = None
        if view:
            import mujoco.viewer

            self._window = mujoco.viewer.launch_passive(self._model, self._data)

    def restart(self) -> None:
        """Places both links hanging and at rest."""
        self._mujoco.mj_resetData(self._model, self._data)

    def state(self) -> np.ndarray:
        """Returns absolute angles [rad] and speeds [rad/s]."""
        return np.concatenate((np.cumsum(self._data.qpos), np.cumsum(self._data.qvel)))

    def step(self, torque: np.ndarray) -> None:
        """Applies the torques at both links [N m] for one physics step."""
        self._data.ctrl[:] = torque
        self._mujoco.mj_step(self._model, self._data)

    def show(self) -> bool:
        """Draws the robot. Returns False once the window is closed."""
        if self._window is None:
            return True
        self._window.sync()
        return self._window.is_running()

    def close(self) -> None:
        """Closes the window."""
        if self._window is not None:
            self._window.close()


class IsaacRobot:
    """One robot in Isaac Lab, driven step by step without the training loop."""

    def __init__(self, view: bool, device: str) -> None:
        """Starts Isaac Lab."""
        import torch

        from .isaac_env import make_isaac_env
        from .task import Randomization, TaskConfig

        self._torch = torch
        self._outer = make_isaac_env(
            1, TaskConfig(randomization=Randomization.none()), device, 1, view
        )
        self._env = self._outer.unwrapped
        self.restart()

    def restart(self) -> None:
        """Places both links hanging and at rest."""
        zero = self._torch.zeros(1, 2, device=self._env.device)
        self._env.place(self._torch.zeros(1, dtype=self._torch.long), zero, zero)
        self._env.sim.forward()
        self._env.scene.update(STEP)

    def state(self) -> np.ndarray:
        """Returns absolute angles [rad] and speeds [rad/s]."""
        return self._torch.cat(self._env.state(), dim=1)[0].double().cpu().numpy()

    def step(self, torque: np.ndarray) -> None:
        """Applies the torques at both links [N m] for one physics step."""
        links = self._torch.tensor(torque, dtype=self._torch.float32, device=self._env.device)
        self._env.apply(links.unsqueeze(0), self._env.state()[1])
        self._env.scene.write_data_to_sim()
        self._env.sim.step(render=False)
        self._env.scene.update(STEP)

    def show(self) -> bool:
        """Draws the robot."""
        if self._env.sim.is_rendering:
            self._env.sim.render()
        return True

    def close(self) -> None:
        """Stops Isaac Lab."""
        self._outer.close()


@contextlib.contextmanager
def _open(simulator: str, view: bool, device: str) -> Iterator[MujocoRobot | IsaacRobot]:
    robot = MujocoRobot(view) if simulator == "mujoco" else IsaacRobot(view, device)
    try:
        yield robot
    finally:
        robot.close()


def serve(
    simulator: str = "mujoco",
    port: int = 47360,
    view: bool = False,
    device: str = "cpu",
    library: Path | None = None,
) -> None:
    """Answers ``pendulum_rig`` until the window is closed or Ctrl+C is pressed.

    Args:
        simulator: ``mujoco`` or ``isaac``.
        port: UDP port on this computer; the same as ``--link-port``.
        view: Show the robot in a window.
        device: Device of the physics of Isaac Lab.
        library: Path of ``libpendulum_c.so`` if it is not in ``build``.
    """
    with (
        contextlib.suppress(KeyboardInterrupt),
        _open(simulator, view, device) as robot,
        Server(port, library) as server,
    ):
        print(f"Ready. Now start: pendulum_rig --backend link --link-port {port}", flush=True)
        shown = 0.0
        while True:
            now = time.monotonic()
            if now - shown > 1.0 / 60.0:
                shown = now
                if not robot.show():
                    return
            if server.waiting():
                request = server.poll(0.02)
                if request == "none":
                    continue
                if request == "restart":
                    robot.restart()
            robot.step(server.tick(robot.state(), STEP))
            server.finish(robot.state())
