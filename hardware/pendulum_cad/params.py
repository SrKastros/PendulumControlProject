"""Load the parameter sheet, which is the single source of every number."""

from pathlib import Path
from types import SimpleNamespace

import yaml

HARDWARE = Path(__file__).resolve().parent.parent
SHEET = HARDWARE / "parameters.yaml"
CONFIDENCE = {"high", "medium", "low"}


def load_sheet(path=SHEET):
    """Return the raw sheet, after checking that every entry is complete."""
    sheet = yaml.safe_load(Path(path).read_text())
    for name, entry in sheet["parameters"].items():
        missing = {"value", "unit", "source", "confidence"} - entry.keys()
        if missing:
            raise ValueError(f"{name}: missing {sorted(missing)}")
        if entry["confidence"] not in CONFIDENCE:
            raise ValueError(f"{name}: unknown confidence {entry['confidence']!r}")
        # YAML 1.1 reads "1e-4" (no dot) as text, so convert explicitly.
        entry["value"] = float(entry["value"])
    return sheet


def load_params(path=SHEET):
    """Return the values as attributes, in the units the sheet gives (mm, g...)."""
    entries = load_sheet(path)["parameters"]
    return SimpleNamespace(**{name: e["value"] for name, e in entries.items()})
