"""Capítulo 5: MPC. Prever, optimizar con límites y aplicar solo el primer paso.

python curso/05-mpc/demo.py
"""

from pathlib import Path

import numpy as np
from scipy.linalg import block_diag, solve_discrete_are

from pendulum_lab.bench import Bench, Goal, Model, torque_command
from pendulum_lab.link import Controller
from pendulum_lab.plot import chart, legend, limit

MODEL = Model()
INERTIA = MODEL.parameters[:2]
TORQUE_LIMIT = 0.4
STEP = 0.010  # Duración de un paso de la predicción [s].


def weights(bandwidth=25.0):
    """Los mismos pesos Q y R del capítulo 4."""
    stiffness = INERTIA * bandwidth**2
    q = np.diag(np.concatenate((stiffness**2, 2 * stiffness * INERTIA)))
    return q / TORQUE_LIMIT**2, np.eye(2) / TORQUE_LIMIT**2


def solve(hessian, gradient, low, high, plan, rows, free_speed, top_speed, penalty=100.0):
    """Minimiza v'Hv/2 + g'v con low <= v <= high, y castiga pasar de una velocidad.

    Newton proyectado: resuelve sin límites en las variables libres y recorta el resto.
    """

    def excess(v):
        speed = rows @ v + free_speed
        return speed - speed.clip(-top_speed, top_speed)

    def cost(v):
        return v @ hessian @ v / 2 + gradient @ v + penalty / 2 * np.sum(excess(v) ** 2)

    plan = plan.clip(low, high)
    for _ in range(40):
        over = excess(plan)
        slope = hessian @ plan + gradient + penalty * rows.T @ over
        stuck = ((plan <= low) & (slope > 0)) | ((plan >= high) & (slope < 0))
        free = ~stuck
        if np.abs(slope[free]).max(initial=0.0) < 1e-6:
            break
        active = rows[over != 0]
        curvature = hessian + penalty * active.T @ active
        move = np.zeros_like(plan)
        move[free] = -np.linalg.solve(curvature[np.ix_(free, free)], slope[free])
        size, now = 1.0, cost(plan)
        while size > 1e-6 and cost((plan + size * move).clip(low, high)) > now:
            size /= 2
        plan = (plan + size * move).clip(low, high)
    return plan


def advance(state, torque):
    """Un paso de Runge-Kutta sin rozamiento."""

    def slope(x):
        return MODEL.derivative(x, torque, friction=False)

    k1 = slope(state)
    k2 = slope(state + STEP / 2 * k1)
    k3 = slope(state + STEP / 2 * k2)
    k4 = slope(state + STEP * k3)
    return state + STEP / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


class Mpc:
    """MPC no lineal: cada periodo mejora una vez el plan del periodo anterior."""

    def __init__(self, horizon=10, top_speed=np.inf, terminal=True):
        """Guarda los pasos que mira hacia delante y la velocidad máxima [rad/s]."""
        self.horizon, self.top_speed, self.terminal = horizon, top_speed, terminal
        self.q, self.r = weights()

    def reset(self):
        """Olvida el plan anterior."""
        self.plan = np.zeros((self.horizon, 2))

    def compute(self, state, reference):
        """Resuelve el problema y devuelve el primer par del plan."""
        n = self.horizon
        # 1. El movimiento deseado de los próximos pasos, si la aceleración no cambia,
        #    y el par que necesita.
        time = STEP * np.arange(n + 1)[:, None]
        angle, speed, acceleration = reference[:2], reference[2:4], reference[4:6]
        path = np.hstack(
            (angle + time * speed + time**2 / 2 * acceleration, speed + time * acceleration)
        )
        rubbing = MODEL.bias(reference[:4]) - MODEL.bias(reference[:4], friction=False)
        needed = np.array(
            [MODEL.mass(x[:2]) @ acceleration + MODEL.bias(x, friction=False) for x in path[:n]]
        )

        # 2. Qué pasa si se sigue el plan anterior, y cuánto cambia con cada par: effect @ cambio.
        effect, future = np.zeros((4 * n, 2 * n)), np.zeros((n, 4))
        now = state
        for k in range(n):
            a, b = MODEL.linearize(now, self.plan[k])
            b = STEP * b + STEP**2 / 2 * a @ b
            a = np.eye(4) + STEP * a + STEP**2 / 2 * a @ a
            here = slice(4 * k, 4 * k + 4)
            if k:
                effect[here] = a @ effect[4 * k - 4 : 4 * k]
            effect[here, 2 * k : 2 * k + 2] = b
            now = future[k] = advance(now, self.plan[k])

        # 3. Coste: error contra el movimiento deseado y par de más.
        last = solve_discrete_are(a, b, self.q, self.r) if self.terminal else self.q
        q = block_diag(*[self.q] * (n - 1), last)
        r = np.kron(np.eye(n), self.r)
        hessian = effect.T @ q @ effect + r
        gradient = effect.T @ q @ (future - path[1:]).ravel()
        gradient += r @ (self.plan - needed).ravel()

        # 4. Límites del motor, y velocidad máxima en cada paso.
        motor = (self.plan + rubbing).ravel()
        speeds = (np.arange(4 * n) % 4) >= 2
        change = solve(
            hessian,
            gradient,
            -TORQUE_LIMIT - motor,
            TORQUE_LIMIT - motor,
            np.zeros(2 * n),
            effect[speeds],
            future.ravel()[speeds],
            self.top_speed,
        )
        self.plan = self.plan + change.reshape(n, 2)
        return torque_command(self.plan[0] + rubbing)


def jump(law, degrees=120.0, seconds=1.2):
    """Salto del brazo 1, sin que nadie suavice el movimiento."""
    return Bench(jump=True).run(law, (Goal(0.2, 0, np.radians(degrees)),), seconds)


def experiment():
    """El mismo salto sin y con un límite de velocidad de 6 rad/s."""
    return {
        "sin límite de velocidad": jump(Mpc()),
        "con límite de 6 rad/s": jump(Mpc(top_speed=6.0)),
    }


STEPS = (1, 2, 3, 5, 10, 20)


def horizons():
    """Error del recorrido según lo lejos que mira, con y sin coste final de Riccati."""
    return {
        name: [
            Bench().run(Mpc(n, terminal=terminal), seconds=3.0).largest_error().max() for n in STEPS
        ]
        for name, terminal in (("con coste final P", True), ("sin P", False))
    }


def main():
    """Escribe los números y dibuja los gráficos."""
    jumps = experiment()
    for name, run in jumps.items():
        print(
            f"{name:24} velocidad máxima {run.state[:, 2].max():5.2f} rad/s, "
            f"error al final {run.error[-1, 0]:.2f} grados"
        )
    laws = {"MPC del curso": Mpc(), "mpc en C++": Controller("mpc")}
    for name, law in laws.items():
        run = Bench().run(law)
        print(f"{name:24} mayor error en el recorrido {run.largest_error().round(2)} grados")
    reach = horizons()
    for name, errors in reach.items():
        print(f"{name:24} error con {STEPS} pasos: {np.round(errors, 2)}")

    def draw_jump(axes, colours):
        for name, run in jumps.items():
            axes[0].plot(run.time, np.degrees(run.state[:, 0]))
            axes[1].plot(run.time, run.state[:, 2], label=name)
            axes[2].plot(run.time, run.torque[:, 0], lw=1.4)
        axes[0].set(title="Ángulo, grados", xlabel="tiempo, s")
        axes[1].set(title="Velocidad, rad/s", xlabel="tiempo, s")
        axes[2].set(title="Par del motor 1, N m", xlabel="tiempo, s", ylim=(-0.5, 0.5))
        limit(axes[1], 6.0, colours, "6 rad/s")
        limit(axes[2], TORQUE_LIMIT, colours, "límite")
        limit(axes[2], -TORQUE_LIMIT, colours)
        axes[0].figure.legend(
            *axes[1].get_legend_handles_labels(), loc="outside upper right", ncols=2
        )

    def draw_horizon(axes, colours):
        for name, errors in reach.items():
            axes[0].plot([1e3 * STEP * n for n in STEPS], errors, "o-", ms=7, label=name)
        axes[0].set(
            title="Cuánto hay que mirar hacia delante",
            xlabel="horizonte, ms",
            ylabel="mayor error, grados",
            ylim=0,
        )
        legend(axes[0])

    folder = Path(__file__).parent / "figuras"
    chart(folder / "salto", draw_jump, columns=3)
    chart(folder / "horizonte", draw_horizon, height=2.6)


if __name__ == "__main__":
    main()
