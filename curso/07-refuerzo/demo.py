"""Capítulo 7: aprender por refuerzo. Qué sabe hacer la red en cada etapa del entrenamiento.

python curso/07-refuerzo/demo.py
python curso/07-refuerzo/demo.py --red mi_red.json   # la que entrenes con ppo.py
    MUJOCO_GL=egl python curso/07-refuerzo/demo.py --pelicula   # también la animación
"""

import argparse
import json
from pathlib import Path

import numpy as np

from pendulum_lab.bench import PERIOD, Bench
from pendulum_lab.link import Controller
from pendulum_lab.plot import chart, legend
from pendulum_lab.robot import MJCF, repository

HERE = Path(__file__).parent
STAGES = (0, 20)
"""Iteraciones guardadas en ``etapas``; la última es la red del robot, ``config/policy_rl.json``."""


def experiment(policy=None):
    """El recorrido con la red en tres etapas, y con el MPC para comparar.

    Args:
        policy: Archivo de otra red, en vez de la del robot.
    """
    runs = {}
    for iteration in STAGES:
        law = Controller("rl", HERE / f"etapas/iteracion-{iteration}.json")
        runs[f"{iteration} iteraciones" if iteration else "al azar"] = Bench().run(law)
    runs["entrenada"] = Bench().run(Controller("rl", policy))
    runs["MPC"] = Bench().run(Controller("mpc"))
    return runs


def film(runs, path, seconds=9.0):
    """Dibuja las tres etapas una al lado de otra, a la velocidad real."""
    import mujoco
    from PIL import Image, ImageDraw, ImageFont

    spec = mujoco.MjSpec.from_file(str(repository() / MJCF))
    spec.visual.global_.offwidth = spec.visual.global_.offheight = 1200
    spec.visual.headlight.ambient = spec.visual.headlight.diffuse = [0.35] * 3
    grey = {"rgb1": [0.95, 0.96, 0.97], "rgb2": [0.95, 0.96, 0.97]}
    flat = mujoco.mjtBuiltin.mjBUILTIN_FLAT
    spec.add_texture(
        name="sky",
        type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
        width=64,
        height=64,
        builtin=flat,
        **grey,
    )
    model = spec.compile()
    data, camera = mujoco.MjData(model), mujoco.MjvCamera()
    camera.lookat = [-0.02, 0.0, -0.02]
    camera.distance, camera.azimuth, camera.elevation = 1.05, 152, -10
    width, height, rate = 280, 330, 20
    font, frames = ImageFont.load_default(15), []
    with mujoco.Renderer(model, 2 * height, 2 * width) as renderer:
        for k in range(int(seconds * rate)):
            frame = Image.new("RGB", (3 * width, height))
            for place, (name, run) in enumerate(list(runs.items())[:3]):
                angle = run.state[int(k / rate / PERIOD), :2]
                data.qpos[:] = angle[0], angle[1] - angle[0]
                mujoco.mj_forward(model, data)
                renderer.update_scene(data, camera)
                picture = Image.fromarray(renderer.render()).resize((width, height))
                ImageDraw.Draw(picture).text((12, 10), name, "#1f2328", font)
                frame.paste(picture, (place * width, 0))
            frames.append(frame)
    palette = frames[len(frames) // 2].quantize(64)
    frames = [frame.quantize(palette=palette, dither=Image.Dither.NONE) for frame in frames]
    frames[0].save(path, save_all=True, append_images=frames[1:], duration=1000 // rate, loop=0)


def main():
    """Escribe los números y dibuja los gráficos."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--red", type=Path, help="otra red, en vez de la del robot")
    parser.add_argument("--pelicula", action="store_true", help="dibujar también la animación")
    arguments = parser.parse_args()
    policy = arguments.red
    runs = experiment(policy)
    for name, run in runs.items():
        error, rough = run.largest_error(), run.roughness()
        print(
            f"{name:16} mayor error {error.round(2)} grados, cambio del par {rough.round(1)} mN m"
        )
    if policy is not None:
        return  # Los gráficos de la clase son los de la red del robot.
    curve = json.loads((HERE / "etapas/curva.json").read_text())

    def draw_stages(axes, colours):
        for axis, name in zip(axes, list(runs)[:3], strict=True):
            run = runs[name]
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
            axis.set(title=name.capitalize(), xlabel="tiempo, s", xlim=(0, 6.4), ylim=(-320, 90))
        axes[0].set_ylabel("ángulo, grados")
        legend(axes[2])

    def draw_curve(axes, colours):
        for link in (0, 1):
            axes[0].plot(
                curve["iteracion"], curve["error"][link], lw=1.4, label=f"brazo {link + 1}"
            )
        axes[0].set(
            title="Error medio mientras aprende", xlabel="iteración", ylabel="grados", yscale="log"
        )
        axes[0].set_yticks([0.1, 1, 10], ["0,1", "1", "10"])
        legend(axes[0])

    def draw_torque(axes, colours):
        window = runs["MPC"].time > 13.0
        before = Bench().run(Controller("rl", HERE / "etapas/castigo-pequeno.json"))
        rows = (
            ("Castigo pequeño", before),
            ("Castigo que crece", runs["entrenada"]),
            ("MPC", runs["MPC"]),
        )
        for axis, colour, (name, run) in zip(axes, colours["series"], rows, strict=True):
            axis.plot(run.time[window], 1e3 * run.torque[window, 1], color=colour, lw=1)
            axis.set(title=name, xlabel="tiempo, s")
        axes[0].set_ylabel("par del motor 2, mN m")

    folder = HERE / "figuras"
    chart(folder / "etapas", draw_stages, columns=3, sharey=True)
    chart(folder / "curva", draw_curve, height=2.6)
    chart(folder / "par", draw_torque, columns=3, height=2.6, sharey=True)
    if arguments.pelicula:
        film(runs, folder / "aprender.gif")


if __name__ == "__main__":
    main()
