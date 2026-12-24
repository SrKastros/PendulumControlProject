#!/usr/bin/env python3
"""Draw the pictures of the README from the MuJoCo runs.

    ./build/pendulum_mujoco RUNS          # writes one CSV per controller
    python tools/make_media.py RUNS       # writes docs/media

Needs the packages of hardware/requirements.txt, matplotlib and Pillow.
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
TITLES = {"pid": "PID", "mpc": "MPC", "neural": "Neural network"}
THEMES = {
    "light": {"upper": "#c2410c", "lower": "#0077a3", "ink": "#1f2328", "quiet": "#59636e", "grid": "#d1d9e0"},
    "dark": {"upper": "#e0702c", "lower": "#2f9fc0", "ink": "#f0f6fc", "quiet": "#9198a1", "grid": "#3d444d"},
}


def read_run(path):
    with open(path, newline="") as file:
        rows = np.array([[float(x) for x in row] for row in list(csv.reader(file))[1:]])
    return rows.T  # time, shoulder, elbow, upper, lower, torque


def scene():
    """The rig on a table, lit for a picture. The physics is not used, only the poses."""
    spec = mujoco.MjSpec.from_file(str(MODEL))
    spec.visual.global_.offwidth = 1600
    spec.visual.global_.offheight = 1600
    spec.visual.quality.shadowsize = 4096
    spec.visual.headlight.ambient = [0.45, 0.45, 0.45]
    spec.visual.headlight.diffuse = [0.35, 0.35, 0.35]
    spec.add_texture(name="sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
                     builtin=mujoco.mjtBuiltin.mjBUILTIN_FLAT, rgb1=[0.95, 0.96, 0.97],
                     rgb2=[0.95, 0.96, 0.97], width=64, height=64)
    spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.24, 0.45, 0.012],
                            pos=[-0.3052, 0, -0.1355], rgba=[0.62, 0.65, 0.69, 1])
    return spec.compile()


def film(run, out):
    """The MPC swings both links up and holds them, at the real speed."""
    model = scene()
    data = mujoco.MjData(model)
    camera = mujoco.MjvCamera()
    camera.lookat = [0.0, 0, 0.0]
    camera.distance, camera.azimuth, camera.elevation = 1.05, 150, -14
    size, fps, seconds = 480, 25, 5.0
    time, shoulder, elbow, *_ = run
    frames = []
    with mujoco.Renderer(model, 2 * size, 2 * size) as renderer:
        for k in range(int(seconds * fps)):
            data.qpos[:] = [np.interp(k / fps, time, joint) for joint in (shoulder, elbow)]
            mujoco.mj_forward(model, data)
            renderer.update_scene(data, camera)
            frames.append(Image.fromarray(renderer.render()).resize((size, size), Image.LANCZOS))
    palette = frames[len(frames) // 2].quantize(128)
    frames = [f.quantize(palette=palette, dither=Image.Dither.NONE) for f in frames]
    frames[0].save(out / "balance.gif", save_all=True, append_images=frames[1:],
                   duration=1000 // fps, loop=0)


def plot(runs, out):
    """Angles and torque of every controller, for light and dark pages."""
    for theme, c in THEMES.items():
        plt.rcParams.update({"font.size": 9, "text.color": c["ink"], "axes.labelcolor": c["quiet"],
                             "xtick.color": c["quiet"], "ytick.color": c["quiet"],
                             "svg.hashsalt": "pendulum", "svg.fonttype": "path"})
        figure, axes = plt.subplots(2, len(TITLES), figsize=(9, 4.1), sharex=True, sharey="row")
        for column, (name, title) in enumerate(TITLES.items()):
            time, _, _, upper, lower, torque = runs[name]
            shown = time <= 5.0
            top, bottom = axes[:, column]
            for label, angle in (("upper link", upper), ("lower link", lower)):
                top.plot(time[shown], np.degrees(angle[shown]), color=c[label.split()[0]], lw=1.8,
                         label=label)
            for upright in (-180, 180):
                top.axhline(upright, color=c["quiet"], lw=1, ls=(0, (4, 3)))
            bottom.plot(time[shown], torque[shown], color=c["ink"], lw=0.8)
            for limit in (-0.1, 0.1):
                bottom.axhline(limit, color=c["quiet"], lw=1, ls=(0, (4, 3)))
            top.set_title(title, loc="left", fontsize=10, fontweight="bold")
            bottom.set_xlabel("time, s")
        axes[0, 0].set_ylabel("angle, degrees")
        axes[0, 0].set_yticks([-180, 0, 180])
        axes[0, 0].set_ylim(-290, 290)
        axes[0, 0].text(0.05, 192, "upright", color=c["quiet"], fontsize=8)
        axes[0, 0].legend(loc="lower right", frameon=False, fontsize=8, labelcolor=c["ink"])
        axes[1, 0].set_ylabel("torque, N m")
        axes[1, 0].set_yticks([-0.1, 0, 0.1])
        axes[1, 0].set_ylim(-0.15, 0.15)
        axes[1, 0].text(3.4, 0.112, "motor limit", color=c["quiet"], fontsize=8)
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
    film(runs["mpc"], arguments.out)
    plot(runs, arguments.out)


if __name__ == "__main__":
    main()
