"""Charts in one style, for light and for dark pages."""

from collections.abc import Callable, Sequence
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.axes import Axes

THEMES = {
    "light": {
        "series": ("#257de0", "#f47230", "#00b894"),
        "ink": "#1f2328",
        "quiet": "#59636e",
        "grid": "#d1d9e0",
    },
    "dark": {
        "series": ("#338ced", "#e76624", "#00a888"),
        "ink": "#f0f6fc",
        "quiet": "#9198a1",
        "grid": "#3d444d",
    },
}
"""Colours of the text, the grid and up to three lines."""


def chart(
    path: Path,
    draw: Callable[[Sequence[Axes], dict], None],
    columns: int = 1,
    height: float = 3.0,
    rows: int = 1,
    **options,
) -> None:
    """Draws a chart as ``<path>-light.svg`` and ``<path>-dark.svg``.

    Args:
        path: Path without the ending.
        draw: Receives the axes, row by row, and the colours of the theme.
        columns: Charts side by side.
        height: Height of the whole picture [inches]. Its width is 9.
        rows: Charts below each other.
        options: For ``matplotlib.pyplot.subplots``, such as ``sharex``.
    """
    path.parent.mkdir(parents=True, exist_ok=True)
    for theme, colours in THEMES.items():
        style = {
            "font.size": 9,
            "text.color": colours["ink"],
            "axes.labelcolor": colours["quiet"],
            "axes.titlelocation": "left",
            "axes.titlesize": 10,
            "axes.titleweight": "bold",
            "axes.prop_cycle": plt.cycler(color=colours["series"]),
            "axes.facecolor": "none",
            "axes.grid": True,
            "axes.axisbelow": True,
            "grid.color": colours["grid"],
            "grid.linewidth": 0.6,
            "xtick.color": colours["quiet"],
            "ytick.color": colours["quiet"],
            "xtick.major.size": 0,
            "ytick.major.size": 0,
            "xtick.minor.size": 0,
            "ytick.minor.size": 0,
            "lines.linewidth": 1.8,
            "legend.frameon": False,
            "legend.fontsize": 8.5,
            "legend.labelcolor": colours["ink"],
            "svg.hashsalt": "pendulum",
        }
        with plt.rc_context(style):
            figure, axes = plt.subplots(
                rows, columns, figsize=(9, height), squeeze=False, layout="constrained", **options
            )
            for axis in axes.flat:
                axis.spines[:].set_visible(False)
            draw(axes.flatten(), colours)
            figure.savefig(f"{path}-{theme}.svg", transparent=True, metadata={"Date": None})
            plt.close(figure)


def limit(axis: Axes, value: float, colours: dict, text: str = "") -> None:
    """Marks a limit with a dashed line and its name."""
    axis.axhline(value, color=colours["quiet"], lw=1, ls=(0, (4, 3)))
    if text:
        axis.annotate(
            text,
            (0.01, value),
            xycoords=("axes fraction", "data"),
            xytext=(0, 3),
            textcoords="offset points",
            color=colours["quiet"],
            fontsize=8,
        )


def legend(axis: Axes, columns: int = 3) -> None:
    """Names the lines above the chart, on the right, where they cover nothing."""
    axis.legend(
        loc="lower right",
        bbox_to_anchor=(1.0, 0.985),
        ncols=columns,
        borderaxespad=0.0,
        handlelength=1.4,
        columnspacing=1.2,
    )
