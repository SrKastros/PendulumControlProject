"""The task: follow a motion with both links. It is the same in every simulator.

A simulator only moves the links. This module gives it the torques and computes everything else:
the motion to follow, the observations, the rewards and the differences between robots. The
observations and the meaning of an action are those of ``PolicyController`` in C++.
"""

import math
from dataclasses import dataclass, field

import torch

from .drive import DriveStage, JointCommand
from .model import StateObserver
from .robot import MODES, PERIOD, SUBSTEPS, Robot

OBSERVATIONS = 16
"""Numbers that the policy sees."""

PRIVILEGED = 16
"""Numbers that only the critic sees during training."""

ANGLE_SCALE = 0.25
RATE_SCALE = 4.0
INTEGRAL_LIMIT = 0.05
VELOCITY_ACTION = 3.0
POSITION_ACTION = 0.25


@dataclass
class Randomization:
    """Ranges of what differs between two robots or two episodes.

    They are centred on the model. ``mass`` and ``friction`` are drawn once per robot, the rest at
    every reset.
    """

    mass: tuple[float, float] = (0.85, 1.15)
    """Factor for mass and inertia of each link."""
    friction: tuple[float, float] = (0.4, 2.0)
    """Factor for the friction of each drive."""
    torque: tuple[float, float] = (0.9, 1.1)
    """Factor for the torque of each motor."""
    delay: tuple[int, int] = (0, 12)
    """Physics steps until a new command arrives, at most ``2 * SUBSTEPS``. One control period is
    the worst case expected; the policies need room beyond it, or they shake just there."""
    push: tuple[float, float] = (0.03, 0.01)
    """Largest constant outside torque on each link [N m]."""
    zero: float = 0.005
    """Largest error of the zero of an encoder, at the link [rad]."""
    angle_noise: float = 0.0003
    """Noise of the measured angles, RMS [rad]."""

    @staticmethod
    def none() -> "Randomization":
        """Returns the settings of a robot that equals the model."""
        one = (1.0, 1.0)
        return Randomization(one, one, one, (0, 0), (0.0, 0.0), 0.0, 0.0)


@dataclass
class Rewards:
    """Weights of the reward, per second."""

    coarse: float = 1.0
    """Cost of the angle error, in proportion to it, so that it always pays to reduce it."""
    fine: float = 2.0
    """Gain for being within a fraction of a degree."""
    rate: float = 0.1
    """Cost of the squared error of the speed [1/(rad/s)^2]."""
    change: tuple[float, float] = (3.0, 3.0)
    """Cost of the squared change of the action of each link at the start, small so that the policy
    dares to move while it learns to follow."""
    quiet: tuple[float, float] = (80.0, 400.0)
    """The same cost at the end; keeps the motors quiet. Link 2 is lighter and needs less torque."""
    quiet_periods: tuple[int, int] = (3200, 6400)
    """Control periods of training between which the cost grows from ``change`` to ``quiet``."""
    lost: float = 10.0
    """Cost of losing the motion, once."""
    coarse_width: float = 0.1
    """Angle error that costs ``coarse`` [rad]."""
    fine_width: float = 0.015
    """Angle error where the fine gain has fallen to 1/e [rad]."""


@dataclass
class TaskConfig:
    """Settings of the task."""

    mode: str = "torque"
    """Control mode that the policy uses: ``torque``, ``velocity`` or ``position``."""
    episode_length: float = 10.0
    """[s]"""
    lost_angle: float = 0.6
    """Angle error that ends an episode [rad]."""
    goal_time: tuple[float, float] = (0.5, 3.5)
    """Time between two goals of one link [s]."""
    spin_share: float = 0.35
    """Share of goals that turn a link without end."""
    start_error: tuple[float, float] = (0.1, 0.5)
    """Largest error at the start, angle [rad] and speed [rad/s]."""
    randomization: Randomization = field(default_factory=Randomization)
    rewards: Rewards = field(default_factory=Rewards)


class ReferenceGenerator:
    """Moves the reference of each link with limited speed and acceleration, as in C++."""

    def __init__(self, robot: Robot, robots: int, device: str | torch.device) -> None:
        """Starts all robots hanging and at rest."""
        self._speed = robot.motion_speed
        self._acceleration = robot.motion_acceleration
        self.angle = torch.zeros(robots, 2, device=device)
        self.rate = torch.zeros(robots, 2, device=device)
        self.acceleration = torch.zeros(robots, 2, device=device)
        self.goal = torch.zeros(robots, 2, device=device)
        self.spinning = torch.zeros(robots, 2, dtype=torch.bool, device=device)

    def set_goal(self, mask: torch.Tensor, spinning: torch.Tensor, value: torch.Tensor) -> None:
        """Gives the links of a mask a speed [rad/s] if they spin, else an angle [rad]."""
        way = torch.remainder(value - self.angle + math.pi, 2.0 * math.pi) - math.pi
        goal = torch.where(spinning, value.clamp(-self._speed, self._speed), self.angle + way)
        self.goal = torch.where(mask, goal, self.goal)
        self.spinning = torch.where(mask, spinning, self.spinning)

    def step(self) -> None:
        """Moves one control period ahead."""
        change = self._acceleration * PERIOD
        left = self.goal - self.angle
        half = 0.5 * change
        brake = torch.sqrt(half * half + 2.0 * self._acceleration * left.abs()) - half
        wanted = torch.where(
            self.spinning, self.goal, torch.copysign(brake.clamp(max=self._speed), left)
        )
        following = self.rate + (wanted - self.rate).clamp(-change, change)
        angle = self.angle + 0.5 * (self.rate + following) * PERIOD
        resting = ~self.spinning & (left.abs() <= change * PERIOD) & (self.rate.abs() <= change)
        self.acceleration = torch.where(resting, 0.0, (following - self.rate) / PERIOD)
        self.angle = torch.where(resting, self.goal, angle)
        self.rate = torch.where(resting, 0.0, following)


class TrackingTask:
    """State of the task for many robots.

    A simulator calls, in this order: ``command`` once per control period, ``torque`` before each of
    the ``SUBSTEPS`` physics steps, ``advance`` with the new state, ``reset`` for the robots whose
    episode ended, and ``observe``.
    """

    def __init__(
        self,
        robots: int,
        device: str | torch.device = "cpu",
        config: TaskConfig | None = None,
        robot: Robot | None = None,
    ) -> None:
        """Creates the task and draws the mass and friction of each robot."""
        self.config = config or TaskConfig()
        self.robot = robot or Robot.load()
        if self.config.mode not in MODES:
            raise ValueError(f"unknown mode {self.config.mode}")
        self.robots = robots
        self.device = device
        self.reference = ReferenceGenerator(self.robot, robots, device)
        self.drive = DriveStage(self.robot, robots, device)
        self.observer = StateObserver(self.robot, robots, device)
        draw = self.config.randomization
        self.mass = self._uniform(draw.mass, robots)
        self.friction = self._uniform(draw.friction, robots)
        self._coulomb = self.friction * torch.tensor(self.robot.friction_coulomb, device=device)
        self._viscous = self.friction * torch.tensor(self.robot.friction_viscous, device=device)
        self._gain = torch.ones(robots, 2, device=device)
        self._push = torch.zeros(robots, 2, device=device)
        self._zero = torch.zeros(robots, 2, device=device)
        self._delay = torch.zeros(robots, dtype=torch.long, device=device)
        self._integral = torch.zeros(robots, 2, device=device)
        self._clock = torch.zeros(robots, 2, device=device)
        self.action = torch.zeros(robots, 2, device=device)
        self._change = torch.zeros(robots, 2, device=device)
        self._periods = 0
        # The command of this period and the two before it, newest first.
        self._sent = [JointCommand.zeros(self.config.mode, robots, device) for _ in range(3)]
        self._started = torch.ones(robots, dtype=torch.bool, device=device)
        self._drive_torque = torch.zeros(robots, 2, device=device)
        self._error = torch.zeros(robots, 2, device=device)
        self._rate_error = torch.zeros(robots, 2, device=device)

    def _uniform(self, limits: tuple[float, float], count: int, columns: int = 2) -> torch.Tensor:
        low, high = limits
        return low + (high - low) * torch.rand(count, columns, device=self.device)

    def reset(self, robots: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
        """Starts new episodes.

        Args:
            robots: Indices of the robots.

        Returns:
            Absolute angles [rad] and speeds [rad/s] to place their links at.
        """
        count, draw, ref = len(robots), self.config.randomization, self.reference
        ref.angle[robots] = self._uniform((-math.pi, math.pi), count)
        ref.rate[robots] = 0.0
        ref.acceleration[robots] = 0.0
        ref.goal[robots] = ref.angle[robots]
        ref.spinning[robots] = False
        self._clock[robots] = self._uniform((0.0, 1.0), count)
        self.drive.reset(robots)
        self._gain[robots] = self._uniform(draw.torque, count)
        self._push[robots] = self._uniform((-1.0, 1.0), count) * torch.tensor(
            draw.push, device=self.device
        )
        self._zero[robots] = self._uniform((-draw.zero, draw.zero), count)
        self._delay[robots] = torch.randint(
            draw.delay[0], draw.delay[1] + 1, (count,), device=self.device
        )
        self._integral[robots] = 0.0
        self.action[robots] = 0.0
        self._change[robots] = 0.0
        self._started[robots] = True
        for command in self._sent:
            command.position[robots] = ref.angle[robots]
            command.velocity[robots] = 0.0
            command.torque[robots] = 0.0
        far, fast = self.config.start_error
        return (
            ref.angle[robots] + self._uniform((-far, far), count),
            self._uniform((-fast, fast), count),
        )

    def place(self, robots: torch.Tensor, angle: torch.Tensor) -> None:
        """Lets the reference of some robots rest at given angles [rad] until their next goal."""
        self.reference.angle[robots] = angle
        self.reference.goal[robots] = angle

    def command(self, action: torch.Tensor) -> JointCommand:
        """Turns the output of the policy into the command that the drives will receive."""
        action = action.clamp(-1.0, 1.0)
        self._change = action - self.action
        self.action = action
        command = JointCommand.zeros(self.config.mode, self.robots, self.device)
        if self.config.mode == "torque":
            command.torque = action * self.robot.torque_limit
        elif self.config.mode == "velocity":
            command.velocity = self.reference.rate + VELOCITY_ACTION * action
        else:
            command.position = self.reference.angle + POSITION_ACTION * action
            command.velocity = self.reference.rate
        self._sent = [command, *self._sent[:2]]
        self._drive_torque = torch.zeros_like(action)
        return command

    def torque(self, substep: int, angle: torch.Tensor, rate: torch.Tensor) -> torch.Tensor:
        """Computes the torque of motors and pushes on both links for one physics step [N m]."""
        newest, previous, oldest = self._sent
        command = newest.where(
            self._delay <= substep, previous.where(self._delay <= substep + SUBSTEPS, oldest)
        )
        # The drive measures with the same wrong zero as the program.
        torque = self.drive.torque(command, angle + self._zero, rate, PERIOD / SUBSTEPS)
        self._drive_torque = self._drive_torque + torque / SUBSTEPS
        return self._gain * torque + self._push

    def friction_torque(self, rate: torch.Tensor) -> torch.Tensor:
        """Friction of both drives [N m], for simulators that cannot compute it themselves."""
        return -self._coulomb * torch.tanh(rate / 0.05) - self._viscous * rate

    def advance(self, angle: torch.Tensor, rate: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
        """Ends a control period.

        Args:
            angle: Absolute angles of the links now [rad].
            rate: Their speeds [rad/s].

        Returns:
            Reward of each robot, and whether it lost the motion.
        """
        self.reference.step()
        self._error = angle - self.reference.angle
        self._rate_error = rate - self.reference.rate
        w = self.config.rewards
        self._periods += 1
        begin, end = w.quiet_periods
        grown = min(max((self._periods - begin) / (end - begin), 0.0), 1.0)
        change = torch.tensor(w.change, device=self.device).lerp(
            torch.tensor(w.quiet, device=self.device), grown
        )
        gain = w.fine * torch.exp(-self._error.square() / w.fine_width**2)
        cost = (
            w.coarse * self._error.abs() / w.coarse_width
            + w.rate * self._rate_error.square().clamp(max=25.0)
            + change * self._change.square()
        )
        lost = (self._error.abs() > self.config.lost_angle).any(dim=1) | (
            rate.abs() > self.robot.velocity_limit
        ).any(dim=1)
        reward = PERIOD * (gain - cost).mean(dim=1) - w.lost * lost

        self._clock -= PERIOD
        due = self._clock <= 0.0
        spinning = torch.rand_like(self._clock) < self.config.spin_share
        value = 2.0 * torch.rand_like(self._clock) - 1.0
        speed = self.robot.motion_speed
        self.reference.set_goal(due, spinning, torch.where(spinning, speed, math.pi) * value)
        self._clock = torch.where(
            due, self._uniform(self.config.goal_time, self.robots), self._clock
        )
        return reward, lost

    def tracking_error(self) -> torch.Tensor:
        """Error of both angles after the last ``advance`` [rad]."""
        return self._error

    def _measure(self, angle: torch.Tensor, everyone: bool) -> None:
        """Reads the encoders and lets the observer estimate the state from them."""
        noise = self.config.randomization.angle_noise * torch.randn_like(angle)
        seen = angle + self._zero + noise
        if everyone:
            # Like the program, which knows its torque command, and otherwise the motor current.
            known = self._sent[0].torque if self.config.mode == "torque" else self._drive_torque
            self.observer.update(seen, known)
        self.observer.reset(self._started, seen[self._started])
        self._started = torch.zeros_like(self._started)

    def observe(
        self, angle: torch.Tensor, rate: torch.Tensor, robots: torch.Tensor | None = None
    ) -> dict[str, torch.Tensor]:
        """Computes what the policy and the critic see. Call it once per control period.

        Args:
            angle: Absolute angles of all links [rad].
            rate: Their speeds [rad/s].
            robots: Only these, which have just been reset; all by default.

        Returns:
            ``policy`` with ``OBSERVATIONS`` numbers per robot and ``critic`` with those plus
            ``PRIVILEGED`` numbers that a real robot cannot know.
        """
        self._measure(angle, robots is None)
        robots = slice(None) if robots is None else robots
        ref = self.reference
        seen, speed = self.observer.angle[robots], self.observer.rate[robots]
        angle, rate, zero = angle[robots], rate[robots], self._zero[robots]
        wanted, wanted_rate = ref.angle[robots], ref.rate[robots]
        error = seen - wanted
        integral = self._integral[robots] + PERIOD * error
        integral = integral.clamp(-INTEGRAL_LIMIT, INTEGRAL_LIMIT)
        self._integral[robots] = integral
        policy = torch.cat(
            (
                error / ANGLE_SCALE,
                (speed - wanted_rate) / RATE_SCALE,
                torch.stack((seen.sin(), seen.cos()), dim=2).flatten(1),
                wanted_rate / 6.0,
                ref.acceleration[robots] / 18.0,
                integral / INTEGRAL_LIMIT,
                self.action[robots],
            ),
            dim=1,
        )
        hidden = torch.cat(
            (
                (angle - wanted) / ANGLE_SCALE,
                (rate - wanted_rate) / RATE_SCALE,
                self.mass[robots] - 1.0,
                self.friction[robots] - 1.0,
                self._gain[robots] - 1.0,
                self._push[robots] * 30.0,
                zero * 100.0,
                self._delay[robots].unsqueeze(1) / SUBSTEPS - 0.75,
                ref.spinning[robots].float().mean(dim=1, keepdim=True),
            ),
            dim=1,
        )
        return {"policy": policy, "critic": torch.cat((policy, hidden), dim=1)}
