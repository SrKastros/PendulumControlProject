"""Capítulo 1: las ecuaciones del doble péndulo contra MuJoCo.

python curso/01-modelo/demo.py
"""

from pathlib import Path

import numpy as np

from pendulum_lab.bench import Bench, Model, torque_command
from pendulum_lab.plot import chart, legend, limit

J1, J2, H, G1, G2, B1, B2, C1, C2 = Model().parameters  # Del modelo 3D, revisión L.


def acceleration(q1, q2, w1, w2, tau1, tau2):
    """Despeja las aceleraciones de M(q) a + n(q, w) = tau."""
    difference = q1 - q2
    mixed = H * np.cos(difference)
    # Lo que queda del par después de vencer peso, giro del otro brazo y rozamiento.
    load1 = (
        tau1 - G1 * np.sin(q1) - H * np.sin(difference) * w2**2 - B1 * w1 - C1 * np.tanh(w1 / 0.05)
    )
    load2 = (
        tau2 - G2 * np.sin(q2) + H * np.sin(difference) * w1**2 - B2 * w2 - C2 * np.tanh(w2 / 0.05)
    )
    determinant = J1 * J2 - mixed**2
    return (J2 * load1 - mixed * load2) / determinant, (J1 * load2 - mixed * load1) / determinant


def simulate(state, seconds, step=0.0005):
    """Integra las ecuaciones con Runge-Kutta de orden 4, sin par en los motores."""

    def slope(x):
        return np.array([x[2], x[3], *acceleration(*x, 0.0, 0.0)])

    states = [np.array(state, dtype=float)]
    for _ in range(round(seconds / step)):
        x = states[-1]
        k1 = slope(x)
        k2 = slope(x + step / 2 * k1)
        k3 = slope(x + step / 2 * k2)
        k4 = slope(x + step * k3)
        states.append(x + step / 6 * (k1 + 2 * k2 + 2 * k3 + k4))
    return np.array(states)[:-1:8]  # Una fila cada 4 ms, como el banco.


def energy(state):
    """Energía cinética más potencial [J]; cero colgando en reposo."""
    q1, q2, w1, w2 = state.T
    kinetic = J1 / 2 * w1**2 + J2 / 2 * w2**2 + H * w1 * w2 * np.cos(q1 - q2)
    return kinetic + G1 * (1 - np.cos(q1)) + G2 * (1 - np.cos(q2))


class MotorsOff:
    """Un controlador que no hace nada."""

    def reset(self):
        """No recuerda nada."""

    def compute(self, state, reference):
        """Par cero en los dos brazos."""
        return torque_command(np.zeros(2))


def experiment():
    """Suelta los brazos desde la horizontal en las ecuaciones y en MuJoCo."""
    start, seconds = (np.pi / 2, np.pi / 2, 0.0, 0.0), 2.0
    return simulate(start, seconds), Bench().run(MotorsOff(), (), seconds, start)


def main():
    """Escribe los números y dibuja los gráficos."""
    equations, mujoco = experiment()
    difference = np.degrees(np.abs(equations - mujoco.state)[:, :2]).max(axis=0)
    print(f"Par para sostener el brazo 1 en horizontal: {G1:.3f} N m, el brazo 2: {G2:.4f} N m")
    print(f"Mayor diferencia entre ecuaciones y MuJoCo en 2 s: {difference.round(2)} grados")

    def fall(axes, colours):
        for link, colour in enumerate(colours["series"][:2]):
            axes[0].plot(
                mujoco.time,
                np.degrees(mujoco.state[:, link]),
                color=colour,
                label=f"brazo {link + 1}",
            )
            axes[0].plot(
                mujoco.time[::25],
                np.degrees(equations[::25, link]),
                "o",
                ms=4,
                color=colours["ink"],
                label="ecuaciones" if link else None,
            )
        axes[0].set(title="Caída libre", xlabel="tiempo, s", ylabel="ángulo, grados")
        legend(axes[0])
        axes[1].plot(mujoco.time, 1e3 * energy(mujoco.state))
        axes[1].set(
            title="El rozamiento se come la energía",
            xlabel="tiempo, s",
            ylabel="energía, mJ",
            ylim=0,
        )

    def weight(axes, colours):
        angle = np.linspace(-180, 180, 200)
        for link, largest in enumerate((G1, G2)):
            axes[0].plot(angle, largest * np.sin(np.radians(angle)), label=f"brazo {link + 1}")
        limit(axes[0], 0.4, colours, "límite del motor")
        limit(axes[0], -0.4, colours)
        axes[0].set(
            title="Par que hace falta para sostener cada brazo",
            xlabel="ángulo desde abajo, grados",
            ylabel="par, N m",
            xticks=range(-180, 181, 90),
            ylim=(-0.5, 0.5),
        )
        legend(axes[0])

    folder = Path(__file__).parent / "figuras"
    chart(folder / "caida", fall, columns=2)
    chart(folder / "peso", weight, height=2.8)


if __name__ == "__main__":
    main()
