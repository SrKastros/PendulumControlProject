"""Masses, friction and drive settings of the robot.

Everything comes from ``hardware/generated/plant_parameters.json`` and ``config/drive.json``, the
files that the C++ program reads.
"""

import json
import math
import os
from dataclasses import dataclass
from pathlib import Path


def repository() -> Path:
    """Returns the root of the repository. ``PENDULUM_ROOT`` replaces the default."""
    return Path(os.environ.get("PENDULUM_ROOT", Path(__file__).resolve().parents[2]))


@dataclass(frozen=True)
class DriveAxis:
    """Gains and limits of one axis of the ODrive, in turns of the motor and N m of the motor."""

    position_gain: float
    velocity_gain: float
    integrator_gain: float
    speed_limit: float
    torque_limit: float


@dataclass(frozen=True)
class Robot:
    """What the simulations need to know. SI units, at the links, unless a name says otherwise."""

    gear_ratio: float
    torque_limit: float
    velocity_limit: float
    motion_speed: float
    motion_acceleration: float
    gravity: float
    upper_length: float
    upper: dict[str, float]
    lower: dict[str, float]
    friction_coulomb: tuple[float, float]
    friction_viscous: tuple[float, float]
    axes: tuple[DriveAxis, DriveAxis]

    @staticmethod
    def load() -> "Robot":
        """Reads the files of the repository."""
        plant = json.loads((repository() / "hardware/generated/plant_parameters.json").read_text())
        drive = json.loads((repository() / "config/drive.json").read_text())
        limits, loops = drive["limits"], drive["drive_loops"]
        motor_torque = limits["current_a"] * plant["motor"]["torque_constant"]
        links = (plant["upper"], plant["lower"])
        return Robot(
            gear_ratio=plant["gear_ratio"],
            torque_limit=plant["torque_limit"],
            velocity_limit=plant["velocity_limit"],
            motion_speed=limits["motion_speed_rad_s"],
            motion_acceleration=limits["motion_acceleration_rad_s2"],
            gravity=plant["gravity"],
            upper_length=plant["upper_length"],
            upper=plant["upper"],
            lower=plant["lower"],
            friction_coulomb=tuple(link["friction_coulomb"] for link in links),
            friction_viscous=tuple(link["friction_viscous"] for link in links),
            axes=tuple(
                DriveAxis(
                    axis["pos_gain"],
                    axis["vel_gain"],
                    axis["vel_integrator_gain"],
                    loops["vel_limit_turn_s"],
                    motor_torque,
                )
                for axis in loops["axes"]
            ),
        )


MODES = ("torque", "velocity", "position")
"""Control modes that a command can use, as the C++ program names them."""

MJCF = Path("hardware/generated/mujoco/pendulum.xml")
"""MuJoCo model, from the root of the repository."""

USD = Path("hardware/generated/isaac/double_pendulum.usda")
"""Isaac Lab model, from the root of the repository."""

PERIOD = 0.004
"""Control period [s]."""

SUBSTEPS = 8
"""Physics steps in one control period."""

TURN = 2.0 * math.pi
"""One turn [rad]."""
