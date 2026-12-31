"""Capítulo 4: LQR. Linealizar, resolver Riccati y elegir pesos.

python curso/04-lqr/demo.py
"""

from pathlib import Path

import numpy as np
from scipy.linalg import expm, solve_discrete_are

from pendulum_lab.bench import PERIOD, Bench, Model, torque_command
from pendulum_lab.plot import chart, legend, limit

MODEL = Model()
INERTIA = MODEL.parameters[:2]
TORQUE_LIMIT = 0.4
UPRIGHT = np.array([np.pi, np.pi, 0.0, 0.0])


def discretize(a, b, period):
    """Modelo exacto de un periodo con el par constante: x' = A x + B u."""
    block = np.zeros((6, 6))
    block[:4, :4], block[:4, 4:] = a * period, b * period
    result = expm(block)
    return result[:4, :4], result[:4, 4:]


def weights(bandwidth):
    """Pesos Q y R con los que un brazo solo volvería sin rebote a esta velocidad [rad/s]."""
    stiffness = INERTIA * bandwidth**2
    q = np.diag(np.concatenate((stiffness**2, 2 * stiffness * INERTIA)))
    return q / TORQUE_LIMIT**2, np.eye(2) / TORQUE_LIMIT**2


def lqr_gain(state, bandwidth, period=PERIOD):
    """Ganancia K de u = -K e cerca de una postura."""
    a, b = MODEL.linearize(state, MODEL.bias(state))
    a, b = discretize(a, b, period)
    q, r = weights(bandwidth)
    p = solve_discrete_are(a, b, q, r)
    return np.linalg.solve(r + b.T @ p @ b, b.T @ p @ a), a, b


class Lqr:
    """LQR alrededor del movimiento deseado."""

    def __init__(self, bandwidth):
        """Guarda la rapidez con la que debe corregir [rad/s]."""
        self.bandwidth = bandwidth

    def reset(self):
        """Empieza a contar periodos."""
        self.count = 0

    def compute(self, state, reference):
        """Par del movimiento menos K por el error."""
        if self.count % 5 == 0:  # La postura cambia despacio: basta recalcular K cada 20 ms.
            self.gain = lqr_gain(reference[:4], self.bandwidth)[0]
        self.count += 1
        torque = MODEL.inverse(reference) - self.gain @ (state - reference[:4])
        return torque_command(torque.clip(-TORQUE_LIMIT, TORQUE_LIMIT))


def poles(matrix):
    """Pasa los polos de un periodo a tiempo continuo [rad/s]."""
    return np.log(np.linalg.eigvals(matrix).astype(complex)) / PERIOD


def upright():
    """Suelta los brazos a 10 grados de la vertical, hacia lados contrarios."""
    start = UPRIGHT + np.radians([10, -10, 0, 0])
    runs = {}
    for bandwidth in (8.0, 25.0):
        law = Lqr(bandwidth)
        # La referencia es la vertical, aunque los brazos empiecen fuera de ella.
        runs[bandwidth] = Bench().run(_Hold(law, UPRIGHT), (), 1.0, start)
    return runs


class _Hold:
    """Cambia la referencia por una postura fija."""

    def __init__(self, law, pose):
        self.law, self.reference = law, np.concatenate((pose, np.zeros(2)))

    def reset(self):
        self.law.reset()

    def compute(self, state, reference):
        return self.law.compute(state, self.reference)


def tradeoff(bandwidths=(8.0, 15.0, 25.0, 40.0, 60.0)):
    """El recorrido completo con pesos cada vez más exigentes."""
    return {bandwidth: Bench().run(Lqr(bandwidth)) for bandwidth in bandwidths}


def main():
    """Escribe los números y dibuja los gráficos."""
    gain, a, b = lqr_gain(UPRIGHT, 25.0)
    print("Polos arriba, sin control:", poles(a).real.round(1), "rad/s")
    print("Polos arriba, con LQR:    ", poles(a - b @ gain).round(1), "rad/s")
    print("K =", gain.round(3).tolist())
    held, runs = upright(), tradeoff()
    for bandwidth, run in runs.items():
        print(
            f"{bandwidth:3.0f} rad/s: error {run.largest_error().round(2)} grados, "
            f"cambio del par {run.roughness().round(1)} mN m"
        )

    def draw_upright(axes, colours):
        for bandwidth, run in held.items():
            axes[0].plot(
                run.time, np.degrees(run.state[:, 0]) - 180, label=f"{bandwidth:.0f} rad/s"
            )
            axes[1].plot(run.time, run.torque[:, 0], lw=1.4)
        axes[0].set(title="Brazo 1, desde la vertical", xlabel="tiempo, s", ylabel="grados")
        axes[1].set(title="Par del motor 1", xlabel="tiempo, s", ylabel="N m", ylim=(-0.5, 0.5))
        limit(axes[1], TORQUE_LIMIT, colours)
        limit(axes[1], -TORQUE_LIMIT, colours, "límite")
        legend(axes[0])

    def draw_tradeoff(axes, colours):
        error = [run.largest_error()[0] for run in runs.values()]
        rough = [run.roughness()[0] for run in runs.values()]
        axes[0].plot(rough, error, "o-", ms=7)
        for x, y, bandwidth in zip(rough, error, runs, strict=True):
            axes[0].annotate(
                f"{bandwidth:.0f} rad/s", (x, y), xytext=(6, 6), textcoords="offset points"
            )
        axes[0].set(
            title="Más exigente: menos error, más ruido en el motor",
            xlabel="cambio del par entre periodos, mN m RMS",
            ylabel="mayor error, grados",
            ylim=(0, 1.6),
            xlim=(5, 25),
        )

    folder = Path(__file__).parent / "figuras"
    chart(folder / "vertical", draw_upright, columns=2)
    chart(folder / "pesos", draw_tradeoff)


if __name__ == "__main__":
    main()
