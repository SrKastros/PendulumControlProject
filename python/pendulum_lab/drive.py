"""The command sent to the drive and the control law inside the ODrive, for many robots at once.

``JointCommand`` and ``DriveStage`` do the same as the C++ classes of these names; a test compares
both step by step.
"""

from dataclasses import dataclass

import torch

from .robot import TURN, Robot


@dataclass
class JointCommand:
    """One command for both links, the same for a simulator and for the ODrive.

    Attributes:
        mode: ``torque``, ``velocity`` or ``position``.
        position: Wanted absolute angles [rad], shape (robots, 2). Used in position mode.
        velocity: Wanted speeds [rad/s]; feedforward in position mode.
        torque: Wanted torques [N m]; feedforward in the other modes.
    """

    mode: str
    position: torch.Tensor
    velocity: torch.Tensor
    torque: torch.Tensor

    @staticmethod
    def zeros(mode: str, robots: int, device: str | torch.device = "cpu") -> "JointCommand":
        """Returns a command of zeros."""
        return JointCommand(mode, *(torch.zeros(robots, 2, device=device) for _ in range(3)))

    def where(self, mask: torch.Tensor, other: "JointCommand") -> "JointCommand":
        """Takes this command where the mask is true and another one elsewhere."""
        pick = mask.unsqueeze(-1)
        return JointCommand(
            self.mode,
            torch.where(pick, self.position, other.position),
            torch.where(pick, self.velocity, other.velocity),
            torch.where(pick, self.torque, other.torque),
        )


class DriveStage:
    """Turns commands into torques at the links, as the loops of the ODrive do."""

    def __init__(self, robot: Robot, robots: int, device: str | torch.device = "cpu") -> None:
        """Creates the drives of all robots.

        Args:
            robot: Settings of the drive.
            robots: Number of robots.
            device: Device of all tensors.
        """

        def gains(name: str) -> torch.Tensor:
            return torch.tensor([getattr(axis, name) for axis in robot.axes], device=device)

        self._ratio = robot.gear_ratio
        self._position_gain = gains("position_gain")
        self._velocity_gain = gains("velocity_gain")
        self._integrator_gain = gains("integrator_gain")
        self._speed_limit = gains("speed_limit")
        self._torque_limit = gains("torque_limit")
        self._integral = torch.zeros(robots, 2, device=device)

    def reset(self, robots: torch.Tensor | slice = slice(None)) -> None:
        """Clears the integrals of some robots."""
        self._integral[robots] = 0.0

    def torque(
        self, command: JointCommand, angle: torch.Tensor, rate: torch.Tensor, step: float
    ) -> torch.Tensor:
        """Computes the torque of the drives for one step.

        Args:
            command: Command being held.
            angle: Absolute angles of the links [rad].
            rate: Their speeds [rad/s].
            step: Time since the last call [s].

        Returns:
            Torque at the links [N m], shape (robots, 2).
        """
        turns = self._ratio / TURN
        rate = turns * rate
        torque = command.torque / self._ratio
        if command.mode == "torque":
            top = self._speed_limit
            torque = torch.clamp(
                torque, (-top - rate) * self._velocity_gain, (top - rate) * self._velocity_gain
            )
            limited = torch.clamp(torque, -self._torque_limit, self._torque_limit)
            self._integral.zero_()
            return self._ratio * limited
        wanted = turns * command.velocity
        if command.mode == "position":
            wanted = wanted + self._position_gain * turns * (command.position - angle)
        error = torch.clamp(wanted, -self._speed_limit, self._speed_limit) - rate
        torque = torque + self._velocity_gain * error + self._integral
        limited = torch.clamp(torque, -self._torque_limit, self._torque_limit)
        self._integral = torch.where(
            limited != torque,
            self._integral * max(0.0, 1.0 - 80.0 * step),
            self._integral + self._integrator_gain * step * error,
        )
        return self._ratio * limited
