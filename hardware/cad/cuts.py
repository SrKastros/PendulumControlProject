"""Draws the pieces that are cut or drilled by hand: both shafts, the clear sheet and the split profile.

Usage: python cuts.py        writes docs/media/build/cuts_en.svg and cuts_es.svg
"""
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle, Rectangle  # noqa: E402

import params as p  # noqa: E402

OUT = Path(__file__).resolve().parent.parent.parent / "docs/media/build"
INK, QUIET, STEEL, FLAT, CLEAR = "#1f2328", "#59636e", "#c9d1d9", "#f26a1b", "#dcecf5"
TEXT = {
    "en": dict(long="Long shaft, 1 piece. 8 mm rod", short="Short shaft, 1 piece. 8 mm rod", rear="rear", front="front",
               flat="orange: flat 0.7 mm deep, 7.3 mm left, all on the same side",
               sheet="Clear sheet, polycarbonate 3 mm, 1 piece. Eight holes of 5.5 mm",
               profile="Profile 20 x 20, 600 mm: cut one of the four in half", scale="Lengths in millimetres. Shafts and sheet have different scales."),
    "es": dict(long="Eje largo, 1 pieza. Varilla de 8 mm", short="Eje corto, 1 pieza. Varilla de 8 mm", rear="atrás", front="delante",
               flat="naranja: plano de 0,7 mm de profundidad, quedan 7,3 mm, todos en el mismo lado",
               sheet="Plancha transparente, policarbonato de 3 mm, 1 pieza. Ocho agujeros de 5,5 mm",
               profile="Perfil 20 x 20, 600 mm: corta uno de los cuatro por la mitad", scale="Medidas en milímetros. Los ejes y la plancha tienen escalas distintas."),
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
    figure = plt.figure(figsize=(9, 9.6))
    grid = figure.add_gridspec(4, 1, height_ratios=(1.2, 1.2, 3.7, .75), hspace=.12)
    rod(figure.add_subplot(grid[0]), words["long"], p.INNER, ((p.INNER[0], p.BELT_X[2] + 5), (p.PUL0 + 10, p.PUL1)), words, language)
    rod(figure.add_subplot(grid[1]), words["short"], p.ELBOW, ((p.PUL0 + 10, p.PUL1), (p.X_L2[0] - 3, p.ELBOW[1])), words, language)
    ax = figure.add_subplot(grid[2])
    side = p.PC_SIDE
    ax.add_patch(Rectangle((-side / 2, 0), side, side, fc=CLEAR, ec=INK, lw=1))
    ax.text(-side / 2 - 160, side + 45, words["sheet"], fontsize=10, fontweight="bold", color=INK)
    ax.text(-side / 2 - 160, side + 95, words["flat"], fontsize=8, color=FLAT)
    low, *heights = p.SHEET_HOLES
    for x, z in [(s * p.POST_Y, h) for s in (-1, 1) for h in heights] + [(-100, low), (100, low)]:
        ax.add_patch(Circle((x, z), 8, fc="white", ec=INK, lw=1))
    dimension(ax, -100, 100, -30, "200", 9)
    dimension(ax, -p.POST_Y, p.POST_Y, -75, number(2 * p.POST_Y, language), 9)
    dimension(ax, -side / 2, side / 2, -120, number(side, language), 9)
    for z in p.SHEET_HOLES:
        ax.plot([side / 2, side / 2 + 25], [z, z], color=QUIET, lw=.6)
        ax.text(side / 2 + 30, z, number(z, language), va="center", fontsize=8, color=INK)
    ax.plot([side / 2, side / 2 + 25], [side, side], color=QUIET, lw=.6)
    ax.text(side / 2 + 30, side, number(side, language), va="center", fontsize=8, color=INK)
    ax.set_xlim(-side / 2 - 165, side / 2 + 165)
    ax.set_ylim(-135, side + 110)
    ax = figure.add_subplot(grid[3])
    for x in (0, 304):
        ax.add_patch(Rectangle((x, 0), 300, 20, fc="#3a4149", ec=INK, lw=1))
        ax.text(x + 150, 10, "300", ha="center", va="center", fontsize=8, color="white")
    ax.text(0, 38, words["profile"], fontsize=10, fontweight="bold", color=INK)
    ax.text(0, -28, words["scale"], fontsize=8, color=QUIET)
    ax.set_xlim(-60, 660)
    ax.set_ylim(-35, 60)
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
