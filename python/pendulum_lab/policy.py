"""The policy file: a small network with its scaling, as the ``rl`` controller in C++ loads it."""

import json
from dataclasses import dataclass
from pathlib import Path

import torch

from .robot import MODES, PERIOD
from .task import OBSERVATIONS

FORMAT = "pendulum-policy-1"
"""Name of the file format, as in ``policy_controller.cpp``. Change both with the observations."""

_NORMALIZER_OFFSET = 1e-2
"""RSL-RL adds it to every deviation (``EmpiricalNormalization.eps``)."""

_ACTIVATIONS = {
    "elu": torch.nn.functional.elu,
    "tanh": torch.tanh,
    "relu": torch.nn.functional.relu,
}


@dataclass
class Policy:
    """A multilayer perceptron from observations to actions.

    Attributes:
        mode: Control mode of the commands: ``torque``, ``velocity`` or ``position``.
        activation: ``elu``, ``tanh`` or ``relu``, after every layer but the last.
        mean: Subtracted from the observations.
        deviation: The observations are divided by it.
        layers: Weight and bias of each layer.
    """

    mode: str
    activation: str
    mean: torch.Tensor
    deviation: torch.Tensor
    layers: list[tuple[torch.Tensor, torch.Tensor]]

    def __post_init__(self) -> None:
        """Checks that the numbers fit together."""
        if self.mode not in MODES or self.activation not in _ACTIVATIONS:
            raise ValueError(f"unknown mode or activation: {self.mode}, {self.activation}")
        size = OBSERVATIONS
        for weight, bias in self.layers:
            if weight.shape != (len(bias), size):
                raise ValueError("the layers do not fit together")
            size = len(bias)
        if size != 2 or len(self.mean) != OBSERVATIONS or len(self.deviation) != OBSERVATIONS:
            raise ValueError("the policy does not fit this robot")

    def __call__(self, observation: torch.Tensor) -> torch.Tensor:
        """Computes the actions for observations of shape (robots, ``OBSERVATIONS``)."""
        x = (observation - self.mean) / self.deviation
        for i, (weight, bias) in enumerate(self.layers):
            x = x @ weight.T + bias
            if i + 1 < len(self.layers):
                x = _ACTIVATIONS[self.activation](x)
        return x

    @staticmethod
    def from_state(state: dict[str, torch.Tensor], mode: str, activation: str = "elu") -> "Policy":
        """Takes the network and the scaling out of the ``state_dict`` of an actor of RSL-RL.

        A checkpoint of RSL-RL holds it as ``actor_state_dict``.
        """
        weights = sorted(
            (name for name in state if name.startswith("mlp.") and name.endswith(".weight")),
            key=lambda name: int(name.split(".")[1]),
        )
        mean, deviation = torch.zeros(OBSERVATIONS), torch.ones(OBSERVATIONS)
        if "obs_normalizer._mean" in state:
            mean = state["obs_normalizer._mean"].squeeze(0).cpu()
            deviation = state["obs_normalizer._std"].squeeze(0).cpu() + _NORMALIZER_OFFSET
        return Policy(
            mode,
            activation,
            mean,
            deviation,
            [(state[w].cpu(), state[w.replace("weight", "bias")].cpu()) for w in weights],
        )

    def to(self, device: str | torch.device) -> "Policy":
        """Returns a copy on another device."""
        return Policy(
            self.mode,
            self.activation,
            self.mean.to(device),
            self.deviation.to(device),
            [(weight.to(device), bias.to(device)) for weight, bias in self.layers],
        )

    def save(self, path: str | Path, note: str = "") -> None:
        """Writes the file."""

        def numbers(values: torch.Tensor) -> list:
            if values.dim() > 1:
                return [numbers(row) for row in values]
            return [float(f"{value:.7g}") for value in values.tolist()]

        content = {
            "format": FORMAT,
            "note": note,
            "mode": self.mode,
            "period": PERIOD,
            "activation": self.activation,
            "observation_mean": numbers(self.mean),
            "observation_deviation": numbers(self.deviation),
            "layers": [{"weight": numbers(w), "bias": numbers(b)} for w, b in self.layers],
        }
        Path(path).write_text(json.dumps(content) + "\n")

    @staticmethod
    def load(path: str | Path) -> "Policy":
        """Reads a file.

        Raises:
            ValueError: If it is not a policy for this robot and control period.
        """
        content = json.loads(Path(path).read_text())
        if content.get("format") != FORMAT or content["period"] != PERIOD:
            raise ValueError(f"{path} is not a policy for this robot")
        return Policy(
            content["mode"],
            content["activation"],
            torch.tensor(content["observation_mean"]),
            torch.tensor(content["observation_deviation"]),
            [(torch.tensor(x["weight"]), torch.tensor(x["bias"])) for x in content["layers"]],
        )
