"""Capítulo 3: estimar la velocidad con encoders que solo miden ángulos.

python curso/03-observador/demo.py
"""

from pathlib import Path

import numpy as np
from scipy.linalg import solve_discrete_are

from pendulum_lab.bench import ENCODER_NOISE, PERIOD, Bench, Model
from pendulum_lab.link import Controller
from pendulum_lab.plot import chart, legend

MODEL = Model()
SUBSTEPS = 16
STEP = PERIOD / SUBSTEPS


def difference(angle):
    """Resta dos lecturas seguidas y divide por el periodo."""
    return np.diff(angle, axis=0, prepend=angle[:1]) / PERIOD


def low_pass(signal, bandwidth=30.0):
    """Filtro de primer orden: menos ruido a cambio de retraso."""
    share = 1.0 - np.exp(-bandwidth * PERIOD)
    result = np.zeros_like(signal)
    for k in range(1, len(signal)):
        result[k] = result[k - 1] + share * (signal[k] - result[k - 1])
    return result


def kalman_gain(angle_noise=0.0004, load_noise=100.0):
    """Ganancia fija de un filtro de Kalman para un brazo.

    Estima el ángulo, la velocidad y una aceleración que el modelo no explica.
    """
    a = np.array([[1, PERIOD, PERIOD**2 / 2], [0, 1, PERIOD], [0, 0, 1]])
    c = np.array([[1.0, 0.0, 0.0]])
    # Lo desconocido entra como cambios al azar de esa aceleración.
    entry = np.array([PERIOD**3 / 6, PERIOD**2 / 2, PERIOD])
    process = np.outer(entry, entry) * load_noise**2 / PERIOD + 1e-14 * np.eye(3)
    # Es la misma ecuación de Riccati que la del LQR, con las matrices traspuestas.
    p = solve_discrete_are(a.T, c.T, process, [[angle_noise**2]])
    return p[:, 0] / (p[0, 0] + angle_noise**2)


def kalman(measured, torque):
    """Predice con el modelo y corrige con el encoder."""
    gain = kalman_gain()
    angle, speed, unknown = measured[0].copy(), np.zeros(2), np.zeros(2)
    speeds = [speed]
    for k in range(1, len(measured)):
        for _ in range(SUBSTEPS):  # Pasos cortos: el rozamiento seco cambia muy deprisa.
            state = np.concatenate((angle, speed))
            speed = speed + STEP * (MODEL.derivative(state, torque[k - 1])[2:] + unknown)
            angle = angle + STEP * speed
        surprise = measured[k] - angle
        angle = angle + gain[0] * surprise
        speed = speed + gain[1] * surprise
        unknown = unknown + gain[2] * surprise
        speeds.append(speed)
    return np.array(speeds)


class WithoutObserver:
    """Un controlador que recibe la velocidad de restar lecturas."""

    def __init__(self, law):
        """Guarda el controlador."""
        self.law = law

    def reset(self):
        """Olvida la última lectura."""
        self.law.reset()
        self.last = None
        self.random = np.random.default_rng(1)

    def compute(self, state, reference):
        """Cambia la velocidad del estado y llama al controlador."""
        # Aquí el estado es el real; se le añade el ruido de los encoders.
        angle = state[:2] + self.random.normal(0.0, ENCODER_NOISE / 3.75, 2)
        speed = np.zeros(2) if self.last is None else (angle - self.last) / PERIOD
        self.last = angle
        return self.law.compute(np.concatenate((angle, speed)), reference)


def experiment():
    """Compara los estimadores con la velocidad real y el par que resulta de cada uno."""
    run = Bench().run(Controller("pid"))
    raw = difference(run.measured)
    speeds = {
        "resta": raw,
        "resta filtrada": low_pass(raw),
        "Kalman": kalman(run.measured, run.torque),
        "observador en C++": run.estimate[:, 2:],
    }
    without = Bench(ideal=True).run(WithoutObserver(Controller("pid")))
    return run, speeds, without


def main():
    """Escribe los números y dibuja los gráficos."""
    run, speeds, without = experiment()
    for name, speed in speeds.items():
        rms = np.sqrt(np.mean((speed - run.state[:, 2:]) ** 2, axis=0))
        print(f"{name:18} error de velocidad {rms.round(3)} rad/s RMS")
    print(f"Cambio del par entre periodos con observador {run.roughness().round(1)} mN m RMS")
    print(f"                              con la resta   {without.roughness().round(1)} mN m RMS")

    def draw_speed(axes, colours):
        window = (run.time > 0.45) & (run.time < 1.45)
        for axis, names in zip(axes, (("resta",), ("resta filtrada", "Kalman")), strict=True):
            axis.plot(
                run.time[window], run.state[window, 2], color=colours["ink"], lw=1, label="real"
            )
            for name in names:
                colour = colours["series"][list(speeds).index(name)]
                axis.plot(
                    run.time[window], speeds[name][window, 0], color=colour, lw=1.4, label=name
                )
            axis.set(title="Velocidad, brazo 1", xlabel="tiempo, s")
            legend(axis)
        axes[0].set_ylabel("rad/s")

    def draw_torque(axes, colours):
        window = run.time > 12.0
        pairs = (("con la resta", without), ("con el observador", run))
        for axis, colour, (name, result) in zip(axes, colours["series"][::2], pairs, strict=True):
            axis.plot(result.time[window], 1e3 * result.torque[window, 0], color=colour, lw=1)
            axis.set(title=f"Par del motor 1 en reposo, {name}", xlabel="tiempo, s")
        axes[0].set_ylabel("mN m")

    folder = Path(__file__).parent / "figuras"
    chart(folder / "velocidad", draw_speed, columns=2, sharey=True)
    chart(folder / "par", draw_torque, columns=2, height=2.6, sharey=True)


if __name__ == "__main__":
    main()
