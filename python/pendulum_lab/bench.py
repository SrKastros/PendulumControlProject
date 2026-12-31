"""One robot on a test bench: the closed loop of the course, a few lines per experiment.

The bench runs any object with ``reset()`` and ``compute(state, reference)``, which is the interface
of ``pendulum_lab.link.Controller`` and of the C++ class ``Controller``. The command goes through
the drive of the C++ library, MuJoCo moves the links, and the controller sees what the encoders and
the state observer give, one period late, as in ``pendulum_sim``.
"""

import copy
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
from typing import Protocol

import mujoco
import numpy as np
import torch

from .link import Drive, Observer
from .model import DoublePendulum
from .robot import MJCF, PERIOD, SUBSTEPS, Robot, repository
from .task import ReferenceGenerator

GEAR_RATIO = Robot.load().gear_ratio
"""Turns of a motor for one turn of its link."""

ENCODER_COUNT = 2.0 * np.pi / 16384.0
"""One count of an AS5048A, at the motor [rad]."""

ENCODER_NOISE = 0.001
"""Random error of an encoder, RMS, at the motor [rad]."""


class Law(Protocol):
    """What the bench asks of a controller."""

    def reset(self) -> None:
        """Clears its memory."""

    def compute(self, state: np.ndarray, reference: np.ndarray) -> tuple[str, np.ndarray]:
        """Returns the mode, and the angles, speeds and torques of one ``JointCommand``."""


def torque_command(torque: np.ndarray) -> tuple[str, np.ndarray]:
    """Turns the torques at both links [N m] into a command."""
    return "torque", np.concatenate((np.zeros(4), torque))


class Model:
    """The equations of ``docs/model.md`` for one robot, in NumPy.

    ``M(q) a + n(q, w) = torque``, with both angles absolute and the state ``[q1, q2, w1, w2]``.

    Attributes:
        parameters: ``J1, J2, h, G1, G2, b1, b2, c1, c2``: inertias and coupling [kg m^2], largest
            weight torques [N m], viscous [N m s/rad] and dry friction [N m].
    """

    def __init__(self, parameters: Sequence[float] | None = None) -> None:
        """Takes the parameters, by default those of the 3D model."""
        if parameters is None:
            m = DoublePendulum(Robot.load())
            parameters = (*m.inertia, m.coupling, *m.weight, *m.viscous, *m.coulomb)
        self.parameters = np.array([float(x) for x in parameters])

    def mass(self, angle: np.ndarray) -> np.ndarray:
        """Mass matrix [kg m^2]."""
        first, second, coupling = self.parameters[:3]
        mixed = coupling * np.cos(angle[0] - angle[1])
        return np.array([[first, mixed], [mixed, second]])

    def bias(self, state: np.ndarray, friction: bool = True) -> np.ndarray:
        """Torque of weight, centrifugal effects and friction [N m]."""
        angle, rate = state[:2], state[2:]
        push = self.parameters[2] * np.sin(angle[0] - angle[1])
        torque = np.array([push * rate[1] ** 2, -push * rate[0] ** 2])
        torque += self.parameters[3:5] * np.sin(angle)
        if friction:
            torque += self.parameters[5:7] * rate + self.parameters[7:9] * np.tanh(rate / 0.05)
        return torque

    def inverse(self, reference: np.ndarray) -> np.ndarray:
        """Torque that a motion needs [N m], from its angles, speeds and accelerations."""
        return self.mass(reference[:2]) @ reference[4:6] + self.bias(reference[:4])

    def derivative(
        self, state: np.ndarray, torque: np.ndarray, friction: bool = True
    ) -> np.ndarray:
        """Speeds [rad/s] and accelerations [rad/s^2] of the links."""
        load = torque - self.bias(state, friction)
        return np.concatenate((state[2:], np.linalg.solve(self.mass(state[:2]), load)))

    def linearize(self, state: np.ndarray, torque: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Matrices A and B of the model near a point, by central differences.

        Dry friction is left out, because it jumps at rest and has no useful slope.
        """
        step = 1e-5
        a = np.empty((4, 4))
        for i, delta in enumerate(step * np.eye(4)):
            ahead = self.derivative(state + delta, torque, friction=False)
            a[:, i] = (ahead - self.derivative(state - delta, torque, friction=False)) / (2 * step)
        b = np.vstack((np.zeros((2, 2)), np.linalg.inv(self.mass(state[:2]))))
        return a, b


@dataclass(frozen=True)
class Goal:
    """An order for one link: go to an angle [rad], or turn without end at a speed [rad/s]."""

    time: float
    link: int
    value: float
    spin: bool = False


TOUR = (
    Goal(0.5, 0, np.pi),
    Goal(0.5, 1, np.pi),
    Goal(2.5, 1, 0.0),
    Goal(4.5, 0, np.pi / 2),
    Goal(4.5, 1, np.pi / 2),
    Goal(6.5, 0, 5.0, spin=True),
    Goal(6.5, 1, -5.0, spin=True),
    Goal(10.5, 0, 0.0),
    Goal(10.5, 1, 0.0),
)
"""The tour of ``src/tour.cpp``, which every controller of the repository is compared on."""


@dataclass
class Bench:
    """The robot and its surroundings."""

    mass: float = 1.0
    """Real mass of both links over the modelled one."""
    friction: float = 1.0
    """Real friction over the modelled one."""
    delay: bool = True
    """Every command arrives one control period late."""
    ideal: bool = False
    """The controller sees the exact state instead of encoders and observer."""
    jump: bool = False
    """The reference jumps to each goal instead of moving there smoothly."""
    torque_limit: float = 0.4
    """Torque that each motor can give at its link [N m]; at most that of the drive."""
    push: Callable[[float], Sequence[float]] | None = None
    """Outside torque on both links at a time [N m]."""
    seed: int = 1
    """Seed of the noise of the encoders."""
    _base: mujoco.MjModel = field(init=False, repr=False)

    def __post_init__(self) -> None:
        """Loads the MuJoCo model and changes its masses and friction."""
        base = mujoco.MjModel.from_xml_path(str(repository() / MJCF))
        base.opt.timestep = PERIOD / SUBSTEPS
        self._base = vary(base, [self.mass] * 2, [self.friction] * 2)

    def run(
        self,
        law: Law,
        goals: Sequence[Goal] = TOUR,
        seconds: float = 14.0,
        start: Sequence[float] = (0.0, 0.0, 0.0, 0.0),
    ) -> "Run":
        """Lets a controller move the robot.

        Args:
            law: The controller.
            goals: Orders during the run. Before the first one the links rest where they start.
            seconds: Simulated time.
            start: Absolute angles [rad] and speeds [rad/s] at the start.

        Returns:
            What happened, one row per control period.
        """
        data = mujoco.MjData(self._base)
        data.qpos[:] = start[0], start[1] - start[0]
        data.qvel[:] = start[2], start[3] - start[2]
        random = np.random.default_rng(self.seed)
        reference = _Motion(start[:2], self.jump)
        pending = sorted(goals, key=lambda goal: goal.time)
        waiting, torque = torque_command(np.zeros(2)), np.zeros(2)
        rows = []
        law.reset()
        with Drive() as drive, Drive() as expected, Observer() as observer:
            for k in range(round(seconds / PERIOD)):
                time = k * PERIOD
                while pending and pending[0].time <= time + 0.5 * PERIOD:
                    reference.order(pending.pop(0))
                state = np.concatenate((np.cumsum(data.qpos), np.cumsum(data.qvel)))
                measured = _read_encoders(state[:2], random)
                if k == 0:
                    observer.reset(measured)
                    estimate = np.concatenate((measured, np.zeros(2)))
                else:
                    estimate = observer.update(measured, torque)
                seen = state if self.ideal else estimate
                wanted = reference.now()
                mode, numbers = law.compute(seen, wanted)
                numbers = np.array(numbers, dtype=np.float64)
                if mode == "torque":
                    numbers[4:] = numbers[4:].clip(-self.torque_limit, self.torque_limit)
                    torque = numbers[4:].copy()
                else:
                    torque = expected.torque(mode, numbers, seen, PERIOD)
                applied, waiting = (
                    (waiting, (mode, numbers)) if self.delay else ((mode, numbers),) * 2
                )
                push = np.zeros(2) if self.push is None else np.asarray(self.push(time), float)
                for _ in range(SUBSTEPS):
                    now = np.concatenate((np.cumsum(data.qpos), np.cumsum(data.qvel)))
                    motor = drive.torque(*applied, now)
                    data.ctrl[:] = motor
                    # A push on the absolute angle of link 2 also acts on the shoulder joint.
                    data.qfrc_applied[:] = push[0] + push[1], push[1]
                    mujoco.mj_step(self._base, data)
                rows.append((time, state, wanted, motor, measured, estimate))
                reference.step()
        return Run(*(np.array(column) for column in zip(*rows, strict=True)))


@dataclass
class Run:
    """What happened on the bench, one row per control period."""

    time: np.ndarray
    """[s]"""
    state: np.ndarray
    """True absolute angles [rad] and speeds [rad/s]."""
    reference: np.ndarray
    """Wanted angles, speeds and accelerations."""
    torque: np.ndarray
    """Torque of the motors at the links [N m]."""
    measured: np.ndarray
    """Angles from the encoders [rad]."""
    estimate: np.ndarray
    """State from the observer."""

    @property
    def error(self) -> np.ndarray:
        """Angle error of both links [deg]."""
        return np.degrees(self.state[:, :2] - self.reference[:, :2])

    def largest_error(self) -> np.ndarray:
        """Largest angle error of each link [deg]."""
        return np.abs(self.error).max(axis=0)

    def roughness(self) -> np.ndarray:
        """RMS change of the torque of each motor between two periods [mN m]."""
        return 1e3 * np.sqrt(np.mean(np.diff(self.torque, axis=0) ** 2, axis=0))


class _Motion:
    """The reference of one robot."""

    def __init__(self, angle: Sequence[float], jump: bool) -> None:
        self._jump = jump
        self._generator = ReferenceGenerator(Robot.load(), 1, "cpu")
        for tensor in (self._generator.angle, self._generator.goal):
            tensor[0] = torch.tensor(np.asarray(angle, dtype=np.float32))

    def order(self, goal: Goal) -> None:
        link = torch.zeros(1, 2, dtype=torch.bool)
        link[0, goal.link] = True
        if self._jump and not goal.spin:
            self._generator.angle[0, goal.link] = goal.value
        self._generator.set_goal(link, link & goal.spin, torch.full((1, 2), float(goal.value)))

    def now(self) -> np.ndarray:
        g = self._generator
        return torch.cat((g.angle, g.rate, g.acceleration), dim=1)[0].double().numpy()

    def step(self) -> None:
        self._generator.step()


def _read_encoders(angle: np.ndarray, random: np.random.Generator) -> np.ndarray:
    motor = GEAR_RATIO * angle + random.normal(0.0, ENCODER_NOISE, 2)
    return ENCODER_COUNT * np.round(motor / ENCODER_COUNT) / GEAR_RATIO


def vary(base: mujoco.MjModel, mass: Sequence[float], friction: Sequence[float]) -> mujoco.MjModel:
    """Copies a model of the robot with the masses and the friction of each link multiplied."""
    model = copy.copy(base)
    for body, factor in zip(("upper", "lower"), mass, strict=True):
        model.body(body).mass *= factor
        model.body(body).inertia *= factor
    model.dof_frictionloss[0] *= friction[0]
    model.dof_damping[0] *= friction[0]
    model.tendon_frictionloss[0] *= friction[1]
    model.tendon_damping[0] *= friction[1]
    mujoco.mj_setConst(model, mujoco.MjData(model))
    return model
