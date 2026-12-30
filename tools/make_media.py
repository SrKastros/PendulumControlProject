#!/usr/bin/env python3
"""Draw the film and the charts of the README from the MuJoCo runs.

    ./build/pendulum_mujoco RUNS          # writes one CSV per controller
    python tools/make_media.py RUNS       # writes docs/media

Needs the packages of hardware/requirements.txt.
"""
import argparse
import csv
import os
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
MODEL = ROOT / "hardware/generated/mujoco/pendulum.xml"
TITLES = {"pid": "PID", "mpc": "MPC", "neural": "Imitation",
          "cascade": "Drive loops", "rl": "Reinforcement"}
TORQUE_LIMIT = 0.4
THEMES = {
    "light": {"upper": "#0077a3", "lower": "#c2410c", "ink": "#1f2328", "quiet": "#59636e", "grid": "#d1d9e0"},
    "dark": {"upper": "#2f9fc0", "lower": "#e0702c", "ink": "#f0f6fc", "quiet": "#9198a1", "grid": "#3d444d"},
}


def read_run(path):
    with open(path, newline="", encoding="utf-8") as file:
        return np.array([[float(x) for x in row] for row in list(csv.reader(file))[1:]]).T


def scene():
    """The robot on a table, lit for a picture. The physics is not used, only the poses."""
    spec = mujoco.MjSpec.from_file(str(MODEL))
    spec.visual.global_.offwidth = 1600
    spec.visual.global_.offheight = 1600
    spec.visual.quality.shadowsize = 4096
    spec.visual.headlight.ambient = [0.3, 0.3, 0.3]
    spec.visual.headlight.diffuse = [0.3, 0.3, 0.3]
    spec.add_texture(name="sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
                     builtin=mujoco.mjtBuiltin.mjBUILTIN_FLAT, rgb1=[0.95, 0.96, 0.97],
                     rgb2=[0.95, 0.96, 0.97], width=64, height=64)
    return spec.compile()


def film(run, out):
    """The MPC follows the tour at the real speed."""
    model = scene()
    data = mujoco.MjData(model)
    camera = mujoco.MjvCamera()
    camera.lookat = [-0.02, 0, -0.02]
    camera.distance, camera.azimuth, camera.elevation = 1.05, 152, -10
    width, height, fps, seconds = 400, 460, 20, 13.0
    time, shoulder, elbow = run[:3]
    frames = []
    with mujoco.Renderer(model, 2 * height, 2 * width) as renderer:
        for k in range(int(seconds * fps)):
            data.qpos[:] = [np.interp(k / fps, time, joint) for joint in (shoulder, elbow)]
            mujoco.mj_forward(model, data)
            renderer.update_scene(data, camera)
            frames.append(Image.fromarray(renderer.render()).resize((width, height), Image.LANCZOS))
    palette = frames[len(frames) // 2].quantize(64)
    frames = [f.quantize(palette=palette, dither=Image.Dither.NONE) for f in frames]
    frames[0].save(out / "tour.gif", save_all=True, append_images=frames[1:],
                   duration=1000 // fps, loop=0)


def plot(runs, out):
    """Angles and torques of every controller, for light and dark pages."""
    for theme, c in THEMES.items():
        plt.rcParams.update({"font.size": 9, "text.color": c["ink"], "axes.labelcolor": c["quiet"],
                             "xtick.color": c["quiet"], "ytick.color": c["quiet"],
                             "svg.hashsalt": "pendulum", "svg.fonttype": "path"})
        figure, axes = plt.subplots(2, len(TITLES), figsize=(12, 4.4), sharex=True, sharey="row")
        for column, (name, title) in enumerate(TITLES.items()):
            time, _, _, *angles, upper_torque, lower_torque = runs[name]
            top, bottom = axes[:, column]
            links = ("upper", "lower")
            for link, angle in zip(links, angles, strict=True):
                top.plot(time, np.degrees(angle), color=c[link], lw=1.8,
                         label=f"link {links.index(link) + 1}")
            for link, torque in zip(links, (upper_torque, lower_torque), strict=True):
                bottom.plot(time, torque, color=c[link], lw=1.0)
            for limit in (-TORQUE_LIMIT, TORQUE_LIMIT):
                bottom.axhline(limit, color=c["quiet"], lw=1, ls=(0, (4, 3)))
            top.set_title(title, loc="left", fontsize=10, fontweight="bold")
            bottom.set_xlabel("time, s")
        axes[0, 0].set_ylabel("angle, degrees")
        axes[0, 0].yaxis.set_major_locator(plt.MultipleLocator(360))
        axes[0, 0].legend(loc="upper left", frameon=False, fontsize=8, labelcolor=c["ink"])
        axes[1, 0].set_ylabel("torque at the link, N m")
        axes[1, 0].set_yticks([-TORQUE_LIMIT, 0, TORQUE_LIMIT])
        axes[1, 0].set_ylim(-0.52, 0.52)
        axes[1, 0].text(0.2, 0.43, "limit", color=c["quiet"], fontsize=8)
        for ax in axes.flat:
            ax.set_facecolor("none")
            ax.grid(color=c["grid"], lw=0.6)
            ax.tick_params(length=0)
            for side in ax.spines.values():
                side.set_visible(False)
        figure.tight_layout()
        figure.savefig(out / f"controllers-{theme}.svg", transparent=True,
                       metadata={"Date": None})
        plt.close(figure)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("runs", type=Path, help="folder written by pendulum_mujoco")
    parser.add_argument("--out", type=Path, default=ROOT / "docs/media")
    arguments = parser.parse_args()
    runs = {name: read_run(arguments.runs / f"{name}.csv") for name in TITLES}
    arguments.out.mkdir(parents=True, exist_ok=True)
    plot(runs, arguments.out)
    film(runs["mpc"], arguments.out)


if __name__ == "__main__":
    main()
