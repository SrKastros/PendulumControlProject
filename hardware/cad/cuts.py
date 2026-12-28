"""Draws the pieces that are cut or drilled by hand: both shafts and the board under the base.

Usage: python cuts.py        writes docs/media/build/cuts_en.svg and cuts_es.svg
"""
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

import params as p  # noqa: E402

OUT = Path(__file__).resolve().parent.parent.parent / "docs/media/build"
INK, QUIET, STEEL, FLAT = "#1f2328", "#59636e", "#c9d1d9", "#f26a1b"
TEXT = {
    "en": dict(long="Long shaft, 1 piece. 8 mm rod", short="Short shaft, 1 piece. 8 mm rod", rear="rear", front="front",
               flat="orange: flat 0.7 mm deep, 7.3 mm left, all on the same side",
               board="Board 600 x 500 x 18 mm, from above. Four holes of 6 mm", scale="Lengths in millimetres. Shafts and board have different scales."),
    "es": dict(long="Eje largo, 1 pieza. Varilla de 8 mm", short="Eje corto, 1 pieza. Varilla de 8 mm", rear="atrás", front="delante",
               flat="naranja: plano de 0,7 mm de profundidad, quedan 7,3 mm, todos en el mismo lado",
               board="Tablero 600 x 500 x 18 mm, desde arriba. Cuatro agujeros de 6 mm", scale="Medidas en milímetros. Los ejes y el tablero tienen escalas distintas."),
}


def number(value, language):
    text = f"{value:.1f}".removesuffix(".0")
    return text.replace(".", ",") if language == "es" else text


def dimension(ax, x0, x1, y, text, tick=2.0):
    ax.plot([x0, x0], [y - tick, y + tick], color=QUIET, lw=.8)
    ax.plot([x1, x1], [y - tick, y + tick], color=QUIET, lw=.8)
    ax.annotate("", (x0, y), (x1, y), arrowprops=dict(arrowstyle="<->", color=QUIET, lw=.8, shrinkA=0, shrinkB=0, mutation_scale=7))
    ax.text((x0 + x1) / 2, y + tick * .6, text, ha="center", va="bottom", fontsize=8, color=INK)


def rod(ax, title, ends, flats, words, language):
    length = ends[1] - ends[0]
    ax.add_patch(Rectangle((0, -4), length, 8, fc=STEEL, ec=INK, lw=1))
    ax.text(-16, 27, title, fontsize=10, fontweight="bold", color=INK)
    ax.text(-2, 0, words["rear"], ha="right", va="center", fontsize=8, color=QUIET)
    ax.text(length + 2, 0, words["front"], ha="left", va="center", fontsize=8, color=QUIET)
    dimension(ax, 0, length, -12, number(length, language))
    marks = 0
    for a, b in flats:
        a, b = max(a - ends[0], 0), min(b - ends[0], length)
        ax.add_patch(Rectangle((a, 3.3), b - a, .7, fc="white", ec="none"))
        ax.add_patch(Rectangle((a, 1.6), b - a, 1.7, fc=FLAT, ec="none"))
        for x in sorted({a, b} - {0, length}):
            top = 9 + 6 * (marks % 2)          # neighbours at two heights
            marks += 1
            ax.plot([x, x], [4, top], color=QUIET, lw=.6)
            ax.text(x, top + .5, number(x, language), ha="center", va="bottom", fontsize=8, color=INK)
    ax.set_xlim(-16, 124)
    ax.set_ylim(-16, 34)


def draw(language):
    words = TEXT[language]
    plt.rcParams.update({"font.family": "DejaVu Sans", "svg.fonttype": "path", "svg.hashsalt": "cuts"})
    figure = plt.figure(figsize=(9, 8.4))
    grid = figure.add_gridspec(3, 1, height_ratios=(1.2, 1.2, 2.9), hspace=.12)
    rod(figure.add_subplot(grid[0]), words["long"], p.INNER, ((p.INNER[0], p.BELT_X[2] + 5), (p.PUL0 + 10, p.PUL1)), words, language)
    rod(figure.add_subplot(grid[1]), words["short"], p.ELBOW, ((p.PUL0 + 10, p.PUL1), (p.X_L2[0] - 3, p.ELBOW[1])), words, language)
    ax = figure.add_subplot(grid[2])
    b = p.BOARD
    width, depth = 2 * b["y"], b["x1"] - b["x0"]
    ax.add_patch(Rectangle((0, 0), width, depth, fc="#ead9bd", ec=INK, lw=1))
    ax.add_patch(Rectangle((width / 2 - p.BASE_Y, b["x1"] - p.BASE_X0), 2 * p.BASE_Y, p.BASE_D, fc="none", ec=QUIET, lw=.8, ls="--"))
    for x in p.RAIL_X:
        for y in (-p.BOARD_BOLT_Y, p.BOARD_BOLT_Y):
            ax.plot(width / 2 + y, b["x1"] - x, "o", ms=5, mfc="white", mec=FLAT, mew=1.6)
    left, right = width / 2 - p.BOARD_BOLT_Y, width / 2 + p.BOARD_BOLT_Y
    front, rear = (b["x1"] - x for x in p.RAIL_X)
    dimension(ax, left, right, rear + 18, number(right - left, language), 6)
    dimension(ax, 0, left, front, number(left, language), 6)
    dimension(ax, 0, width, -26, number(width, language), 6)
    for y0, y1, x in ((0, front, right + 45), (front, rear, right + 45), (0, depth, width + 26)):
        ax.annotate("", (x, y0), (x, y1), arrowprops=dict(arrowstyle="<->", color=QUIET, lw=.8, shrinkA=0, shrinkB=0, mutation_scale=7))
        ax.text(x + 7, (y0 + y1) / 2, number(y1 - y0, language), ha="left", va="center", fontsize=8, color=INK)
    ax.text(width / 2, 10, words["front"], ha="center", va="bottom", fontsize=8, color=QUIET)
    ax.text(0, depth + 14, words["board"], fontsize=10, fontweight="bold", color=INK)
    ax.text(0, depth + 52, words["flat"], fontsize=8, color=FLAT)
    ax.text(0, -62, words["scale"], fontsize=8, color=QUIET)
    ax.set_xlim(-60, 760)
    ax.set_ylim(-70, depth + 75)
    for ax in figure.axes:
        ax.set_aspect("equal")
        ax.axis("off")
    OUT.mkdir(parents=True, exist_ok=True)
    figure.savefig(OUT / f"cuts_{language}.svg", facecolor="white", bbox_inches="tight", pad_inches=.15, metadata={"Date": None})
    figure.savefig(f"/tmp/cuts_{language}.png", facecolor="white", bbox_inches="tight", pad_inches=.15, dpi=110)
    plt.close(figure)


if __name__ == "__main__":
    for name in TEXT:
        draw(name)
