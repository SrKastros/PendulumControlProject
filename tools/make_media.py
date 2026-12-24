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
from PIL import Image, ImageDraw, ImageFont  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
MODEL = ROOT / "hardware/generated/mujoco/pendulum.xml"
TITLES = {"pid": "PID", "mpc": "MPC", "neural": "Neural network", "swingup": "Energy swing-up"}
THEMES = {
    "light": {"line": "#257de0", "ink": "#1f2328", "quiet": "#59636e", "grid": "#d1d9e0"},
    "dark": {"line": "#338ced", "ink": "#f0f6fc", "quiet": "#9198a1", "grid": "#3d444d"},
}


def read_run(path):
    with open(path, newline="") as file:
        rows = np.array([[float(x) for x in row] for row in list(csv.reader(file))[1:]])
    return rows.T  # time, angle, rate, torque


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
    spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.09, 0.21, 0.012],
                            pos=[-0.0905, 0, -0.0525], rgba=[0.80, 0.70, 0.57, 1])
    return spec.compile()


def film(runs, out):
    """Two ways up, side by side, at the real speed."""
    model = scene()
    data = mujoco.MjData(model)
    camera = mujoco.MjvCamera()
    camera.lookat = [0.0, 0, 0.0]
    camera.distance, camera.azimuth, camera.elevation = 0.70, 160, -8
    size, fps, seconds = 400, 25, 3.2
    font = ImageFont.truetype(matplotlib.get_data_path() + "/fonts/ttf/DejaVuSans-Bold.ttf", 17)
    small = ImageFont.truetype(matplotlib.get_data_path() + "/fonts/ttf/DejaVuSans.ttf", 14)
    names = ("mpc", "swingup")
    notes = {"mpc": "full torque, 0.10 N m", "swingup": "40% torque, then a catch"}
    frames = []
    with mujoco.Renderer(model, 2 * size, 2 * size) as renderer:
        for k in range(int(seconds * fps)):
            canvas = Image.new("RGB", (2 * size, size))
            draw = ImageDraw.Draw(canvas)
            for i, name in enumerate(names):
                time, angle, *_ = runs[name]
                data.qpos[0] = np.interp(max(0.0, k / fps - 0.3), time, angle)
                mujoco.mj_forward(model, data)
                renderer.update_scene(data, camera)
                view = Image.fromarray(renderer.render()).resize((size, size), Image.LANCZOS)
                canvas.paste(view, (i * size, 0))
                draw.text((i * size + 16, 14), TITLES[name], font=font, fill="#1f2328")
                draw.text((i * size + 16, 36), notes[name], font=small, fill="#59636e")
            frames.append(canvas)
    palette = frames[len(frames) // 2].quantize(128)
    frames = [f.quantize(palette=palette, dither=Image.Dither.NONE) for f in frames]
    frames[0].save(out / "balance.gif", save_all=True, append_images=frames[1:],
                   duration=1000 // fps, loop=0)


def plot(runs, out):
    """Angle and torque of every controller, for light and dark pages."""
    for theme, c in THEMES.items():
        plt.rcParams.update({"font.size": 9, "text.color": c["ink"], "axes.labelcolor": c["quiet"],
                             "xtick.color": c["quiet"], "ytick.color": c["quiet"],
                             "svg.hashsalt": "pendulum", "svg.fonttype": "path"})
        figure, axes = plt.subplots(2, 4, figsize=(9, 4.1), sharex=True, sharey="row")
        for column, (name, title) in enumerate(TITLES.items()):
            time, angle, _, torque = runs[name]
            shown = time <= 3.0
            top, bottom = axes[:, column]
            top.plot(time[shown], np.degrees(angle[shown]), color=c["line"], lw=2)
            for upright in (-180, 180):
                top.axhline(upright, color=c["quiet"], lw=1, ls=(0, (4, 3)))
            bottom.plot(time[shown], torque[shown], color=c["line"], lw=1.2)
            for limit in (-0.1, 0.1):
                bottom.axhline(limit, color=c["quiet"], lw=1, ls=(0, (4, 3)))
            top.set_title(title, loc="left", fontsize=10, fontweight="bold")
            bottom.set_xlabel("time, s")
        axes[0, 0].set_ylabel("angle, degrees")
        axes[0, 0].set_yticks([-180, -90, 0, 90, 180])
        axes[0, 0].set_ylim(-215, 250)
        axes[0, 0].text(2.45, 200, "upright", color=c["quiet"], fontsize=8)
        axes[1, 0].set_ylabel("torque, N m")
        axes[1, 0].set_yticks([-0.1, 0, 0.1])
        axes[1, 0].set_ylim(-0.15, 0.15)
        axes[1, 0].text(1.9, 0.112, "motor limit", color=c["quiet"], fontsize=8)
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
    film(runs, arguments.out)
    plot(runs, arguments.out)


if __name__ == "__main__":
    main()
