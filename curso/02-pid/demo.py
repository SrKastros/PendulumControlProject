"""Capítulo 2: PID, término a término.

python curso/02-pid/demo.py
"""

from pathlib import Path

import numpy as np

from pendulum_lab.bench import PERIOD, Bench, Goal, Model, torque_command
from pendulum_lab.link import Controller
from pendulum_lab.plot import chart, legend, limit

MODEL = Model()
INERTIA = MODEL.parameters[:2]
TORQUE_LIMIT = 0.4


class Pid:
    """Un PID por brazo. Sus ganancias son aceleraciones; la inercia las convierte en par."""

    def __init__(self, kp, ki=0.0, kd=0.0, antiwindup=True, feedforward=False):
        """Guarda las ganancias y las opciones."""
        self.kp, self.ki, self.kd = kp, ki, kd
        self.antiwindup, self.feedforward = antiwindup, feedforward

    @classmethod
    def with_poles(cls, w, **options):
        """Pone los tres polos en -w: (s + w)^3 = s^3 + 3w s^2 + 3w^2 s + w^3."""
        return cls(3 * w**2, w**3, 3 * w, **options)

    def reset(self):
        """Vacía la integral."""
        self.integral = np.zeros(2)

    def compute(self, state, reference):
        """Calcula el par de los dos motores."""
        error = state[:2] - reference[:2]
        speed_error = state[2:] - reference[2:4]
        acceleration = -(self.kp * error + self.ki * self.integral + self.kd * speed_error)
        torque = INERTIA * acceleration
        if self.feedforward:
            torque = torque + MODEL.inverse(reference)  # El par que el movimiento ya necesita.
        limited = torque.clip(-TORQUE_LIMIT, TORQUE_LIMIT)
        # Si el motor está al límite, seguir sumando error solo carga la integral.
        free = (torque == limited) | (not self.antiwindup)
        self.integral += PERIOD * error * free
        return torque_command(limited)


def terms(w=10.0):
    """Salto de 0 a 60 grados del brazo 1 con P, con PD y con PID."""
    laws = {
        "P": Pid(3 * w**2),
        "PD": Pid(3 * w**2, 0.0, 3 * w),
        "PID": Pid.with_poles(w),
    }
    goal = (Goal(0.2, 0, np.radians(60)),)
    return {name: Bench(jump=True).run(law, goal, 2.5) for name, law in laws.items()}


def windup(w=15.0):
    """Salto de 0 a 170 grados, donde el motor llega a su límite."""
    goal = (Goal(0.2, 0, np.radians(170)),)
    return {
        name: Bench(jump=True).run(Pid.with_poles(w, antiwindup=on), goal, 2.5)
        for name, on in (("sin anti-windup", False), ("con anti-windup", True))
    }


def tour(w=20.0):
    """El recorrido completo, sin y con el par del modelo, y el PID en C++."""
    return {
        "PID": Bench().run(Pid.with_poles(w)),
        "PID + modelo": Bench().run(Pid.with_poles(w, feedforward=True)),
        "pid en C++": Bench().run(Controller("pid")),
    }


def main():
    """Escribe los números y dibuja los gráficos."""
    jumps, saturated, tours = terms(), windup(), tour()
    for name, run in jumps.items():
        print(f"{name:16} error al final {run.error[-1, 0]:7.2f} grados")
    for name, run in saturated.items():
        print(f"{name:16} se pasa {np.degrees(run.state[:, 0].max()) - 170:6.1f} grados")
    for name, run in tours.items():
        print(f"{name:16} mayor error en el recorrido {run.largest_error().round(2)} grados")

    def draw_terms(axes, colours):
        for axis, (name, run) in zip(axes, jumps.items(), strict=True):
            axis.plot(
                run.time,
                np.degrees(run.reference[:, 0]),
                color=colours["quiet"],
                lw=1,
                label="deseado",
            )
            axis.plot(
                run.time, np.degrees(run.state[:, 0]), color=colours["series"][0], label="brazo 1"
            )
            axis.set(title=name, xlabel="tiempo, s")
        axes[0].set_ylabel("ángulo, grados")
        legend(axes[2])

    def draw_windup(axes, colours):
        for name, run in reversed(saturated.items()):
            axes[0].plot(run.time, np.degrees(run.state[:, 0]), label=name)
            axes[1].plot(run.time, run.torque[:, 0], lw=1.4)
        axes[0].plot(run.time, np.degrees(run.reference[:, 0]), color=colours["quiet"], lw=1)
        axes[0].set(title="Ángulo del brazo 1", xlabel="tiempo, s", ylabel="grados")
        legend(axes[0])
        axes[1].set(title="Par del motor 1", xlabel="tiempo, s", ylabel="N m", ylim=(-0.5, 0.5))
        limit(axes[1], TORQUE_LIMIT, colours, "límite")
        limit(axes[1], -TORQUE_LIMIT, colours)

    def draw_tour(axes, colours):
        for link, axis in enumerate(axes):
            for name in ("PID", "PID + modelo"):
                axis.plot(tours[name].time, tours[name].error[:, link], lw=1.4, label=name)
            axis.set(title=f"Error del brazo {link + 1}", xlabel="tiempo, s")
        axes[0].set_ylabel("grados")
        legend(axes[0])

    folder = Path(__file__).parent / "figuras"
    chart(folder / "terminos", draw_terms, columns=3, sharey=True)
    chart(folder / "windup", draw_windup, columns=2)
    chart(folder / "recorrido", draw_tour, columns=2, sharey=True)


if __name__ == "__main__":
    main()
