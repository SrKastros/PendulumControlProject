"""The C++ library in Python: controllers, control law of the drive and simulated ODrive.

Build it once: ``cmake -S . -B build -G Ninja && cmake --build build``.
"""

import ctypes
from pathlib import Path

import numpy as np

from .robot import MODES, PERIOD, SUBSTEPS, repository

_POINTER = ctypes.c_void_p
_TEXT = ctypes.c_char_p
_PAIR, _STATE, _SIX = (
    np.ctypeslib.ndpointer(np.float64, shape=(size,), flags=("C_CONTIGUOUS", "ALIGNED"))
    for size in (2, 4, 6)
)
_SIGNATURES = {
    "pendulum_error": (_TEXT, []),
    "pendulum_period_us": (ctypes.c_long, []),
    "pendulum_mode_name": (_TEXT, [ctypes.c_int]),
    "pendulum_server_open": (_POINTER, [_TEXT, _TEXT, ctypes.c_int]),
    "pendulum_server_close": (None, [_POINTER]),
    "pendulum_server_waiting": (ctypes.c_int, [_POINTER]),
    "pendulum_server_poll": (ctypes.c_int, [_POINTER, ctypes.c_long]),
    "pendulum_server_tick": (ctypes.c_int, [_POINTER, _STATE, ctypes.c_long, _PAIR]),
    "pendulum_server_finish": (ctypes.c_int, [_POINTER, _STATE]),
    "pendulum_controller_open": (_POINTER, [_TEXT, _TEXT, _TEXT, _TEXT]),
    "pendulum_controller_close": (None, [_POINTER]),
    "pendulum_controller_reset": (ctypes.c_int, [_POINTER]),
    "pendulum_controller_compute": (ctypes.c_int, [_POINTER, _STATE, _SIX, _SIX]),
    "pendulum_observer_open": (_POINTER, [_TEXT]),
    "pendulum_observer_close": (None, [_POINTER]),
    "pendulum_observer_reset": (ctypes.c_int, [_POINTER, _PAIR]),
    "pendulum_observer_update": (ctypes.c_int, [_POINTER, _PAIR, _PAIR, _STATE]),
    "pendulum_drive_open": (_POINTER, [_TEXT, _TEXT]),
    "pendulum_drive_close": (None, [_POINTER]),
    "pendulum_drive_torque": (
        ctypes.c_int,
        [_POINTER, ctypes.c_int, _SIX, _STATE, ctypes.c_double, _PAIR],
    ),
}


def load_library(path: Path | None = None) -> ctypes.CDLL:
    """Loads ``libpendulum_c.so``, by default from the folder ``build`` of the repository."""
    path = path or repository() / "build/libpendulum_c.so"
    if not path.exists():
        raise FileNotFoundError(f"{path} does not exist. Build the C++ project first.")
    library = ctypes.CDLL(str(path))
    for name, (result, arguments) in _SIGNATURES.items():
        function = getattr(library, name)
        function.restype, function.argtypes = result, arguments
    names = tuple(library.pendulum_mode_name(i).decode() for i in range(1, 4))
    if names != MODES or library.pendulum_period_us() != PERIOD * 1e6:
        raise RuntimeError("control modes or period differ from the C++ library")
    return library


def _file(name: str) -> bytes:
    return str(repository() / name).encode()


class _Handle:
    """Owner of one C++ object."""

    _kind = ""

    def __init__(self, library: Path | None, *arguments) -> None:
        self._library = load_library(library)
        self._pointer = getattr(self._library, f"pendulum_{self._kind}_open")(*arguments)
        if not self._pointer:
            raise RuntimeError(self._library.pendulum_error().decode())

    def _call(self, function: str, *arguments) -> int:
        if not self._pointer:
            raise RuntimeError(f"{self._kind} has been closed")
        result = getattr(self._library, f"pendulum_{self._kind}_{function}")(
            self._pointer, *arguments
        )
        if result < 0:
            raise RuntimeError(self._library.pendulum_error().decode())
        return result

    def close(self) -> None:
        """Deletes the C++ object."""
        if self._pointer:
            getattr(self._library, f"pendulum_{self._kind}_close")(self._pointer)
            self._pointer = None

    def __enter__(self):
        """Returns itself, so that ``with`` closes it."""
        return self

    def __exit__(self, *_) -> None:
        """Closes it."""
        self.close()


class Server(_Handle):
    """Robot of ``pendulum_rig --backend link``: a simulated ODrive behind a simulated CAN cable."""

    _kind = "server"

    def __init__(self, port: int = 47360, library: Path | None = None) -> None:
        """Listens on a UDP port of this computer."""
        if not 0 <= port <= 65535:
            raise ValueError("port must be between 0 and 65535")
        super().__init__(
            library,
            _file("hardware/generated/plant_parameters.json"),
            _file("config/drive.json"),
            port,
        )

    def waiting(self) -> bool:
        """Tells whether the program has yet to ask for more simulated time."""
        return self._call("waiting") == 1

    def poll(self, timeout: float) -> str:
        """Waits up to a time [s] for a request. Returns ``none``, ``step`` or ``restart``.

        After ``restart``, place both links hanging and at rest.
        """
        return ("none", "step", "restart")[self._call("poll", round(timeout * 1e6))]

    def tick(self, state: np.ndarray, step: float) -> np.ndarray:
        """Runs the drive during one physics step [s] and returns the torque at both links [N m]."""
        torque = np.zeros(2)
        micros = round(step * 1e6)
        if step != micros / 1e6:
            raise ValueError("the physics step must be a whole number of microseconds")
        self._call("tick", np.ascontiguousarray(state, np.float64), micros, torque)
        return torque

    def finish(self, state: np.ndarray) -> None:
        """Ends a physics step with the new state."""
        self._call("finish", np.ascontiguousarray(state, np.float64))


class Controller(_Handle):
    """A controller of the C++ program: ``pid``, ``mpc``, ``neural``, ``cascade`` or ``rl``."""

    _kind = "controller"

    def __init__(
        self, name: str, rl_policy: Path | None = None, library: Path | None = None
    ) -> None:
        """Creates the controller. ``rl_policy`` replaces ``config/policy_rl.json``."""
        super().__init__(
            library,
            name.encode(),
            _file("hardware/generated/plant_parameters.json"),
            _file("config/policy.json"),
            str(rl_policy).encode() if rl_policy else _file("config/policy_rl.json"),
        )

    def reset(self) -> None:
        """Clears its memory."""
        self._call("reset")

    def compute(self, state: np.ndarray, reference: np.ndarray) -> tuple[str, np.ndarray]:
        """Computes one command.

        Args:
            state: Absolute angles [rad] and speeds [rad/s].
            reference: Wanted angles, speeds and accelerations.

        Returns:
            Mode, and angles, speeds and torques of the command.
        """
        command = np.zeros(6)
        mode = self._call(
            "compute",
            np.ascontiguousarray(state, np.float64),
            np.ascontiguousarray(reference, np.float64),
            command,
        )
        return MODES[mode - 1], command


class Observer(_Handle):
    """State observer of the C++ program."""

    _kind = "observer"

    def __init__(self, library: Path | None = None) -> None:
        """Creates the observer with the model of the robot."""
        super().__init__(library, _file("hardware/generated/plant_parameters.json"))

    def reset(self, angles: np.ndarray) -> None:
        """Starts again at measured angles [rad] with zero speed."""
        self._call("reset", np.ascontiguousarray(angles, np.float64))

    def update(self, angles: np.ndarray, torque: np.ndarray) -> np.ndarray:
        """Moves one period ahead. Returns the estimated angles [rad] and speeds [rad/s]."""
        state = np.zeros(4)
        self._call(
            "update",
            np.ascontiguousarray(angles, np.float64),
            np.ascontiguousarray(torque, np.float64),
            state,
        )
        return state


class Drive(_Handle):
    """Control law of both drives in C++."""

    _kind = "drive"

    def __init__(self, library: Path | None = None) -> None:
        """Creates the drives with the settings of ``config/drive.json``."""
        super().__init__(
            library, _file("hardware/generated/plant_parameters.json"), _file("config/drive.json")
        )

    def torque(
        self, mode: str, command: np.ndarray, state: np.ndarray, step: float = PERIOD / SUBSTEPS
    ) -> np.ndarray:
        """Computes the torque at both links for one step [N m]."""
        torque = np.zeros(2)
        self._call(
            "torque",
            MODES.index(mode) + 1,
            np.ascontiguousarray(command, np.float64),
            np.ascontiguousarray(state, np.float64),
            step,
            torque,
        )
        return torque
