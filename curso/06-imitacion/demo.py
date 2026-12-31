"""Capítulo 6: aprender por imitación. Una red copia al MPC, con y sin DAgger.

python curso/06-imitacion/demo.py
"""

from pathlib import Path

import numpy as np
import torch

from pendulum_lab.bench import Bench, Goal, torque_command
from pendulum_lab.link import Controller
from pendulum_lab.plot import chart, legend, limit

TORQUE_LIMIT = 0.4
SCALE = np.array([0.4, 0.1])  # Par típico de cada motor [N m], para que ambos pesen igual.


def features(state, reference):
    """Lo que ve la red: errores, postura y movimiento deseados, en números cercanos a 1."""
    error = state - reference[:4]
    pose = np.concatenate((np.sin(reference[:2]), np.cos(reference[:2])))
    return np.concatenate(
        (error[:2] / 0.1, error[2:] / 2.0, pose, reference[2:4] / 6.0, reference[4:6] / 18.0)
    )


class Expert:
    """El MPC en C++, al que se le pregunta qué haría en un estado."""

    def __init__(self):
        """Abre el controlador."""
        self.mpc = Controller("mpc")

    def torque(self, state, reference):
        """Par que daría, sin memoria de lo anterior."""
        self.mpc.reset()
        return self.mpc.compute(state, reference)[1][4:]


class Student:
    """Una red de dos capas de 64 neuronas."""

    def __init__(self, seed=0):
        """Empieza con pesos al azar."""
        torch.manual_seed(seed)
        self.network = torch.nn.Sequential(
            torch.nn.Linear(12, 64),
            torch.nn.Tanh(),
            torch.nn.Linear(64, 64),
            torch.nn.Tanh(),
            torch.nn.Linear(64, 2),
        )

    def learn(self, inputs, torques, steps=2000):
        """Aprendizaje supervisado: acercar la salida al par del experto."""
        x = torch.tensor(np.array(inputs), dtype=torch.float32)
        y = torch.tensor(np.array(torques) / SCALE, dtype=torch.float32)
        optimizer = torch.optim.Adam(self.network.parameters(), 3e-3)
        schedule = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, steps)
        for _ in range(steps):
            batch = torch.randint(len(x), (256,))
            loss = (self.network(x[batch]) - y[batch]).square().mean()
            optimizer.zero_grad()
            loss.backward()
            optimizer.step()
            schedule.step()
        return self

    def reset(self):
        """No tiene memoria."""

    @torch.inference_mode()
    def compute(self, state, reference):
        """Par que da la red."""
        x = torch.from_numpy(features(state, reference)).float()
        torque = self.network(x).double().numpy() * SCALE
        return torque_command(torque.clip(-TORQUE_LIMIT, TORQUE_LIMIT))


def random_goals(random, seconds):
    """Órdenes al azar para los dos brazos."""
    goals = []
    for link in (0, 1):
        time = 0.3
        while time < seconds:
            spin = random.random() < 0.35
            value = random.uniform(-6.0, 6.0) if spin else random.uniform(-np.pi, np.pi)
            goals.append(Goal(time, link, value, spin))
            time += random.uniform(0.5, 3.0)
    return goals


def collect(bench, driver, expert, random, data, seconds=10.0):
    """``driver`` mueve el robot y el experto anota qué habría hecho en cada estado."""
    run = bench.run(driver, random_goals(random, seconds), seconds)
    seen = run.state if bench.ideal else run.estimate
    for state, reference in zip(seen, run.reference, strict=True):
        if np.abs(state[:2] - reference[:2]).max() > 1.0:
            break  # Ya se perdió: lo que sigue no enseña nada.
        data[0].append(features(state, reference))
        data[1].append(expert.torque(state, reference))


def experiment(rounds=4, seed=1):
    """Clonar frente a DAgger, con los mismos segundos de datos.

    Returns:
        Segundos de datos y mayor error en el recorrido de cada método, y los dos últimos alumnos.
    """
    random, expert = np.random.default_rng(seed), Expert()
    perfect, real = Bench(ideal=True, delay=False), Bench()
    cloning, dagger = ([], []), ([], [])
    for _ in range(2):
        collect(perfect, Controller("mpc"), expert, random, cloning)
    dagger[0].extend(cloning[0])
    dagger[1].extend(cloning[1])
    seconds, errors = [], {"clonar": [], "DAgger": []}
    for k in range(rounds + 1):
        students = {"clonar": Student(seed).learn(*cloning), "DAgger": Student(seed).learn(*dagger)}
        seconds.append(20 + 10 * k)
        runs = {name: real.run(student) for name, student in students.items()}
        for name, run in runs.items():
            errors[name].append(run.largest_error().max())
        if k < rounds:
            collect(perfect, Controller("mpc"), expert, random, cloning)
            collect(real, students["DAgger"], expert, random, dagger)
    return seconds, errors, runs


def main():
    """Escribe los números y dibuja los gráficos."""
    results = {seed: experiment(seed=seed) for seed in (0, 1)}
    for seed, (seconds, errors, _) in results.items():
        for name, values in errors.items():
            print(
                f"semilla {seed}, {name:7} con {seconds} s de datos: {np.round(values, 1)} grados"
            )
    ready = {name: Bench().run(Controller(name)) for name in ("mpc", "neural")}
    for name, run in ready.items():
        print(f"{name:7} en C++: mayor error {run.largest_error().round(2)} grados")

    def draw(axes, colours):
        for axis, (seed, (seconds, errors, _)) in zip(axes, results.items(), strict=True):
            for name, values in errors.items():
                axis.plot(seconds, values, "o-", ms=7, label=name)
            axis.set(title=f"Intento {seed + 1}", xlabel="datos, s", yscale="log", ylim=(0.3, 1500))
            axis.set_yticks([1, 10, 100, 1000], ["1", "10", "100", "1000"])
            limit(axis, ready["mpc"].largest_error().max(), colours, "el experto")
        axes[0].set_ylabel("mayor error en el recorrido, grados")
        legend(axes[0])

    chart(Path(__file__).parent / "figuras/dagger", draw, columns=2, sharey=True)


if __name__ == "__main__":
    main()
