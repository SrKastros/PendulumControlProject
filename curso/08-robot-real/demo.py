"""Capítulo 8: del simulador al robot. Medir los parámetros reales y corregir el modelo.

    python curso/08-robot-real/demo.py

El "robot real" de esta demo también es simulado, con masas y rozamiento distintos del modelo.
"""

from pathlib import Path

import numpy as np

from pendulum_lab.bench import PERIOD, Bench, Goal, Model, torque_command
from pendulum_lab.link import Controller
from pendulum_lab.plot import chart, legend

NAMES = ("J1", "J2", "h", "G1", "G2", "b1", "b2", "c1", "c2")
TORQUE_LIMIT = 0.4
CONTROLLERS = ("pid", "mpc", "neural", "cascade", "rl")


def smooth(signal, half):
    """Media móvil centrada, dos veces: no retrasa la señal."""
    window = np.ones(2 * half + 1) / (2 * half + 1)
    for _ in range(2):
        signal = np.apply_along_axis(lambda x: np.convolve(x, window, mode="same"), 0, signal)
    return signal


def regressor(angle, speed, acceleration):
    """Matriz Y de Y p = par: el modelo es lineal en sus nueve parámetros."""
    (q1, q2), (w1, w2), (a1, a2) = angle.T, speed.T, acceleration.T
    zero = np.zeros_like(q1)
    cos, sin = np.cos(q1 - q2), np.sin(q1 - q2)
    dry1, dry2 = np.tanh(w1 / 0.05), np.tanh(w2 / 0.05)
    first = (a1, zero, cos * a2 + sin * w2**2, np.sin(q1), zero, w1, zero, dry1, zero)
    second = (zero, a2, cos * a1 - sin * w1**2, zero, np.sin(q2), zero, w2, zero, dry2)
    return np.stack((np.stack(first, axis=1), np.stack(second, axis=1)))


def identify(run):
    """Ajusta los parámetros a un registro de ángulos y par, por mínimos cuadrados."""
    speed = np.gradient(smooth(run.measured, 4), PERIOD, axis=0)
    acceleration = np.gradient(speed, PERIOD, axis=0)
    columns = regressor(run.measured, speed, acceleration)
    # El mismo filtro a los dos lados de la ecuación: quita ruido sin cambiar la relación.
    y = np.concatenate([smooth(column, 12) for column in columns])
    torque = smooth(run.torque, 12)
    target = np.concatenate((torque[:, 0], torque[:, 1]))
    # Casi parado, el rozamiento seco puede valer cualquier cosa: esas filas no enseñan.
    moving = smooth((np.abs(speed) > 0.3).astype(float), 12) > 0.999
    moving[:50] = moving[-50:] = False  # Los bordes del filtro tampoco valen.
    keep = np.concatenate((moving[:, 0], moving[:, 1]))
    y, target = y[keep], target[keep]
    scale = np.abs(y).max(axis=0)
    scale[scale == 0.0] = 1.0  # Un parámetro que ningún movimiento hace notar.
    # Con columnas de tamaño parecido el ajuste es estable.
    parameters = np.linalg.lstsq(y / scale, target, rcond=None)[0] / scale
    return parameters, np.linalg.cond(y / scale)


def excitation(seconds=24.0, seed=3):
    """Muchos movimientos distintos de los dos brazos: sin ellos no hay nada que medir."""
    random = np.random.default_rng(seed)
    goals = []
    for link in (0, 1):
        time = 0.2
        while time < seconds:
            spin = random.random() < 0.3
            value = random.uniform(-6.0, 6.0) if spin else random.uniform(-np.pi, np.pi)
            goals.append(Goal(time, link, value, spin))
            time += random.uniform(0.3, 1.2)
    return goals


class ComputedTorque:
    """El par del modelo más un PD. Sin integral, para que se note si el modelo es bueno."""

    def __init__(self, model, w=20.0):
        """Guarda el modelo y la rapidez [rad/s]."""
        self.model, self.w = model, w

    def reset(self):
        """No tiene memoria."""

    def compute(self, state, reference):
        """Par del movimiento deseado y corrección del error."""
        error = state - reference[:4]
        correction = -(self.w**2 * error[:2] + 2 * self.w * error[2:])
        torque = self.model.inverse(reference) + self.model.mass(reference[:2]) @ correction
        return torque_command(torque.clip(-TORQUE_LIMIT, TORQUE_LIMIT))


def experiment(mass=1.2, friction=1.5):
    """Identifica un robot distinto del modelo y compara el control con cada modelo."""
    robot = Bench(mass=mass, friction=friction)
    log = robot.run(Controller("pid"), excitation(), 24.0)
    parameters, condition = identify(log)
    before = robot.run(ComputedTorque(Model()))
    after = robot.run(ComputedTorque(Model(parameters)))
    return parameters, condition, before, after


def true_parameters(mass=1.2, friction=1.5):
    """Los parámetros del robot simulado, que en la realidad nadie conoce."""
    from pendulum_lab.robot import Robot

    robot = Robot.load()
    result = Model().parameters
    # El rotor y las poleas no cambian con la masa de los brazos.
    drive = np.array([robot.upper["drive_inertia"], robot.lower["drive_inertia"]])
    result[:2] = drive + mass * (result[:2] - drive)
    result[2:5] *= mass
    result[5:] *= friction
    return result


def robustness():
    """Los cinco controladores en C++ sobre el robot del modelo y sobre otro más pesado."""
    return {
        name: [
            Bench(mass=m, friction=m).run(Controller(name)).largest_error().max()
            for m in (1.0, 1.2)
        ]
        for name in CONTROLLERS
    }


def main():
    """Escribe los números y dibuja los gráficos."""
    parameters, condition, before, after = experiment()
    print(f"Número de condición {condition:.0f}")
    print("          modelo 3D   medido      real")
    for name, *values in zip(NAMES, Model().parameters, parameters, true_parameters(), strict=True):
        print(f"  {name}   " + "  ".join(f"{1e3 * value:9.4f}" for value in values) + "  (x 1e-3)")
    print(f"Mayor error con el modelo 3D {before.largest_error().round(2)} grados")
    print(f"Mayor error con el medido    {after.largest_error().round(2)} grados")
    errors = robustness()
    for name, (nominal, heavy) in errors.items():
        print(f"{name:8} {nominal:.2f} grados; con 20 % más de masa y rozamiento {heavy:.2f}")

    def draw_models(axes, colours):
        for link, axis in enumerate(axes):
            for name, run in (("modelo 3D", before), ("modelo medido", after)):
                axis.plot(run.time, run.error[:, link], lw=1.4, label=name)
            axis.set(title=f"Error del brazo {link + 1}", xlabel="tiempo, s")
        axes[0].set_ylabel("grados")
        legend(axes[0])

    def draw_robustness(axes, colours):
        place = np.arange(len(errors))
        for k, name in enumerate(("robot del modelo", "20 % más de masa y rozamiento")):
            values = [pair[k] for pair in errors.values()]
            bars = axes[0].bar(place + (k - 0.5) * 0.36, values, 0.34, label=name)
            axes[0].bar_label(bars, fmt="%.1f", padding=2, color=colours["ink"], fontsize=8.5)
        axes[0].set_xticks(place, errors)
        axes[0].grid(axis="x", visible=False)
        axes[0].set(title="Los cinco en C++", ylabel="mayor error, grados")
        legend(axes[0])

    folder = Path(__file__).parent / "figuras"
    chart(folder / "modelo-medido", draw_models, columns=2, sharey=True)
    chart(folder / "comparacion", draw_robustness, height=2.8)


if __name__ == "__main__":
    main()
