"""Equations of motion and state observer, for many robots at once.

``DoublePendulum`` and ``StateObserver`` do the same as the C++ classes of these names. A policy
trains with the observer because the robot has it: the encoders give angles, and the speeds that the
policy sees are estimates with their own lag and errors.
"""

import torch

from .robot import PERIOD, Robot


class DoublePendulum:
    """The equations of ``docs/model.md`` with the values of the 3D model."""

    def __init__(self, robot: Robot, device: str | torch.device = "cpu") -> None:
        """Computes the constants of the equations."""
        up, low, length = robot.upper, robot.lower, robot.upper_length
        self.inertia = (
            up["inertia_about_com"]
            + up["drive_inertia"]
            + up["mass"] * up["joint_to_com"] ** 2
            + low["mass"] * length**2,
            low["inertia_about_com"]
            + low["drive_inertia"]
            + low["mass"] * low["joint_to_com"] ** 2,
        )
        self.coupling = low["mass"] * length * low["joint_to_com"]
        self.weight = robot.gravity * torch.tensor(
            [
                up["mass"] * up["joint_to_com"] + low["mass"] * length,
                low["mass"] * low["joint_to_com"],
            ],
            device=device,
        )
        self.coulomb = torch.tensor(robot.friction_coulomb, device=device)
        self.viscous = torch.tensor(robot.friction_viscous, device=device)

    def friction(self, rate: torch.Tensor) -> torch.Tensor:
        """Friction of both drives [N m]."""
        return self.viscous * rate + self.coulomb * torch.tanh(rate / 0.05)

    def acceleration(
        self, angle: torch.Tensor, rate: torch.Tensor, torque: torch.Tensor
    ) -> torch.Tensor:
        """Accelerations of both links [rad/s^2] for torques at the links [N m]."""
        difference = angle[:, 0] - angle[:, 1]
        push = self.coupling * torch.sin(difference)
        square = rate.square()
        load = torque - self.friction(rate) - self.weight * torch.sin(angle)
        load = load + torch.stack((-push * square[:, 1], push * square[:, 0]), dim=1)
        mixed = self.coupling * torch.cos(difference)
        first, second = self.inertia
        determinant = first * second - mixed.square()
        return torch.stack(
            (
                (second * load[:, 0] - mixed * load[:, 1]) / determinant,
                (first * load[:, 1] - mixed * load[:, 0]) / determinant,
            ),
            dim=1,
        )

    def mass_times(self, angle: torch.Tensor, acceleration: torch.Tensor) -> torch.Tensor:
        """Torque [N m] that gives an acceleration [rad/s^2] when nothing else acts."""
        mixed = self.coupling * torch.cos(angle[:, :1] - angle[:, 1:])
        inertia = acceleration.new_tensor(self.inertia)
        return inertia * acceleration + mixed * acceleration.flip(1)

    def step(
        self, angle: torch.Tensor, rate: torch.Tensor, torque: torch.Tensor, step: float
    ) -> tuple[torch.Tensor, torch.Tensor]:
        """Moves ahead by one Runge-Kutta step [s] with a constant torque."""
        rate1, slope1 = rate, self.acceleration(angle, rate, torque)
        rate2 = rate + 0.5 * step * slope1
        slope2 = self.acceleration(angle + 0.5 * step * rate1, rate2, torque)
        rate3 = rate + 0.5 * step * slope2
        slope3 = self.acceleration(angle + 0.5 * step * rate2, rate3, torque)
        rate4 = rate + step * slope3
        slope4 = self.acceleration(angle + step * rate3, rate4, torque)
        return (
            angle + step / 6.0 * (rate1 + 2.0 * rate2 + 2.0 * rate3 + rate4),
            rate + step / 6.0 * (slope1 + 2.0 * slope2 + 2.0 * slope3 + slope4),
        )


class StateObserver:
    """Kalman filter with a constant gain and the full model as its prediction."""

    ANGLE_NOISE = 0.0004
    ACCELERATION_NOISE = 1.0
    LOAD_NOISE = 100.0

    def __init__(self, robot: Robot, robots: int, device: str | torch.device = "cpu") -> None:
        """Computes the gain and starts all robots hanging and at rest."""
        self.model = DoublePendulum(robot, device)
        self._gain = self._compute_gain().to(device)
        self.angle = torch.zeros(robots, 2, device=device)
        self.rate = torch.zeros(robots, 2, device=device)
        self.unexplained = torch.zeros(robots, 2, device=device)

    def _compute_gain(self) -> torch.Tensor:
        """Solves the Riccati equation of the filter about the hanging pose."""
        model, real = self.model, torch.float64
        first, second = model.inertia
        mass = torch.tensor([[first, model.coupling], [model.coupling, second]], dtype=real)
        a = torch.zeros(6, 6, dtype=real)
        a[0:2, 2:4] = a[2:4, 4:6] = torch.eye(2, dtype=real)
        a[2:4, 0:2] = -torch.linalg.solve(mass, torch.diag(model.weight.cpu().to(real)))
        a[2:4, 2:4] = -torch.linalg.solve(mass, torch.diag(model.viscous.cpu().to(real)))
        augmented = torch.zeros(10, 10, dtype=real)
        augmented[0:6, 0:6] = a * PERIOD
        augmented[2:6, 6:10] = torch.eye(4, dtype=real) * PERIOD
        exponential = torch.linalg.matrix_exp(augmented)
        a, b = exponential[0:6, 0:6], exponential[0:6, 6:10]
        # White noise of density s held over a period T has the variance s^2 / T.
        variance = torch.tensor([self.ACCELERATION_NOISE] * 2 + [self.LOAD_NOISE] * 2, dtype=real)
        q = b @ torch.diag(variance.square() / PERIOD) @ b.T
        r = self.ANGLE_NOISE**2 * torch.eye(2, dtype=real)
        covariance = q
        for _ in range(5000):
            gain = covariance[:, 0:2] @ torch.linalg.inv(covariance[0:2, 0:2] + r)
            following = a @ (covariance - gain @ covariance[0:2]) @ a.T + q
            settled = (following - covariance).norm() <= 1e-13 * following.norm()
            covariance = following
            if settled:
                break
        gain = covariance[:, 0:2] @ torch.linalg.inv(covariance[0:2, 0:2] + r)
        return gain.float()

    def reset(self, robots: torch.Tensor | slice, angle: torch.Tensor) -> None:
        """Starts some robots again at measured angles [rad] with zero speed."""
        self.angle[robots] = angle
        self.rate[robots] = 0.0
        self.unexplained[robots] = 0.0

    def update(self, measured: torch.Tensor, torque: torch.Tensor) -> None:
        """Moves one control period ahead and takes in new readings.

        Args:
            measured: Measured absolute angles [rad].
            torque: Torque of each drive at its link since the last update [N m].
        """
        load = self.model.mass_times(self.angle, self.unexplained)
        angle, rate = self.model.step(self.angle, self.rate, torque + load, PERIOD)
        correction = (measured - angle) @ self._gain.T
        self.angle = angle + correction[:, 0:2]
        self.rate = rate + correction[:, 2:4]
        self.unexplained = self.unexplained + correction[:, 4:6]
