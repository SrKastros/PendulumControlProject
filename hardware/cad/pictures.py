"""Every picture of the build guide and the manual, made from the real bodies of the assembly.

Usage: python pictures.py mesh.pkl OUT SHARE SHARES [name ...]      mesh.pkl comes from meshdump.py
Pictures with words are written twice, as name_en.png and name_es.png. DRAFT=0.4 in the environment gives quick ones.
"""
import re
import sys
from pathlib import Path

import numpy as np

import params as p
import photo

SRC, OUT = Path(sys.argv[1]), Path(sys.argv[2])
BODIES = photo.load(SRC)

NAME = {  # id: English, Spanish
    "P01": ("tower", "torre"), "P02": ("rear cover", "tapa trasera"), "P03.1": ("cradle 1", "cuna 1"), "P03.2": ("cradle 2", "cuna 2"),
    "P04.1": ("pulley 32T", "polea 32T"), "P04.2": ("pulley 32T", "polea 32T"), "P05": ("quill, 120T", "eje hueco, 120T"),
    "P06": ("pulley 120T", "polea 120T"), "P07": ("case of link 1", "caja del eslabón 1"), "P08": ("lid of link 1", "tapa del eslabón 1"),
    "P09": ("link 2", "eslabón 2"), "P10": ("base housing", "carcasa de la base"), "P11": ("floor", "suelo"),
    "P12.1": ("magnet cap", "tapa del imán"), "P12.2": ("magnet cap", "tapa del imán"), "P13.1": ("encoder clip", "puente del encóder"), "P13.2": ("encoder clip", "puente del encóder"),
    "B01.1": ("bearing 6705", "rodamiento 6705"), "B01.2": ("bearing 6705", "rodamiento 6705"),
    "B02.1": ("belt 300", "correa 300"), "B02.2": ("belt 300", "correa 300"), "B03.1s": ("motor 1", "motor 1"), "B03.2s": ("motor 2", "motor 2"),
    "B03.1r": ("motor 1", "motor 1"), "B03.2r": ("motor 2", "motor 2"),
    "B04.1": ("magnet", "imán"), "B05.1": ("AS5048A", "AS5048A"), "B05.2": ("AS5048A", "AS5048A"), "B06": ("O-ring", "junta tórica"),
    "B07.1": ("bearing 688", "rodamiento 688"), "B07.2": ("bearing 688", "rodamiento 688"), "B07.3": ("bearing 688", "rodamiento 688"),
    "B07.4": ("bearing 688", "rodamiento 688"), "B08": ("shaft 112 mm", "eje 112 mm"), "B13": ("shaft 40 mm", "eje 40 mm"),
    "B09.1": ("pulley 60T", "polea 60T"), "B09.2": ("pulley 60T", "polea 60T"), "B10.1": ("shim 1 mm", "arandela 1 mm"),
    "B10.2": ("shim 1 mm", "arandela 1 mm"), "B08c": ("clip: the stop", "clip: el tope"), "B13c": ("clip: the stop", "clip: el tope"), "B17": ("washer 12 mm", "arandela 12 mm"),
    "B18.1": ("metal hub", "cubo de metal"), "B18.2": ("metal hub", "cubo de metal"),
    "B14": ("idler 623", "tensor 623"), **{f"B11.{k}": ("shim 0.5 mm", "arandela 0,5 mm") for k in (1, 2, 3, 4)}, "B12": ("belt 400", "correa 400"),
    "E01": ("24 V supply", "fuente 24 V"), "E01c": ("coiled lead", "cable enrollado"), "E02": ("ODrive", "ODrive"), "E03": ("Raspberry Pi", "Raspberry Pi"),
    "E04": ("CAN board", "placa CAN"), "E05": ("brake resistor", "resistencia de freno"), "E06": ("80 °C cut-out", "corte a 80 °C"),
    "E07": ("relay", "relé"), "E08": ("5 V converter", "convertidor 5 V"), "E09": ("stop button", "botón de paro"), "E10": ("fuse", "fusible"),
    "E11": ("DC socket", "conector DC"), "E12": ("NTC 5D-20", "NTC 5D-20"), "E13": ("stacking header", "conector alto"),
    "H01": ("brass spacer", "separador de latón"), "H11": ("strap", "cinta"), "H12": ("strap", "cinta"),
    "G01.1": ("rail", "riel"), "G01.2": ("rail", "riel"), "G02.1": ("rubber foot", "goma"),
    "P14.1": ("foot on the rail", "tapa con pata"), "P15.1": ("foot on the rail", "tapa con pata")}
CABLE = {"W1": ("motor 1", "motor 1", "#e4572e"), "W2": ("motor 2", "motor 2", "#f2a541"), "W3": ("encoder 1", "encóder 1", "#2e6fdb"),
         "W4": ("encoder 2", "encóder 2", "#4fa3e3"), "W5": ("24 V in", "entrada 24 V", "#b8860b"), "W6": ("24 V fused", "24 V con fusible", "#d62728"),
         "W7a": ("24 V switched", "24 V conmutados", "#c2185b"), "W7b": ("24 V switched", "24 V conmutados", "#c2185b"), "W8": ("0 V", "0 V", "#222222"),
         "W9": ("brake", "freno", "#e67e22"), "W10": ("relay coil", "bobina del relé", "#8e44ad"), "W11": ("stop to Pi", "paro a la Pi", "#1b9e77"),
         "W12": ("5 V", "5 V", "#ff5a5f"), "W13": ("24 V converter", "24 V convertidor", "#a0522d"), "W14": ("CAN", "CAN", "#0097a7")}


def rx(*patterns, where=None):
    """Bodies whose id matches a pattern, and screws whose place matches `where`."""
    return [i for i in BODIES if any(re.fullmatch(q, i["id"]) for q in patterns) or (where and i["kind"] == "fastener" and re.search(where, i["where"]))]


def lab(*ids):
    table = {**NAME, **CABLE}
    return [(k, tuple(f"{re.sub(r'(?<=[0-9])[src]$|[.][0-9][src]?$', '', k)} {table[k][n]}" for n in (0, 1))) for k in ids]


def draw(name, items, d, labels=(), lens=70, size=(1700, 1150), margin=1.06, samples=18, frame=None, floor=None, **k):
    side = .17 if labels else 0
    pose = {q: k[q] for q in ("q1", "a2", "offset") if q in k}
    cam, target = photo.fit(frame or items, d, lens, size, margin, left=side, right=side, **pose)
    photo.shoot(items, OUT / f"{name}.png", cam, target, lens, size=size, samples=samples, labels=labels, threads=2, floor=floor, white=floor is None, **k)


# --- the whole robot ---------------------------------------------------------------------------------------------------------
def table_top():
    """The table on which the robot stands."""
    v, t = [], []
    z = p.TABLE
    for x in (-900, 700):
        for y in (-900, 900):
            v += [(x, y, z - 25), (x, y, z)]
    for a, b, c, d in ((0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (1, 5, 7, 3), (0, 2, 6, 4)):
        t += [(a, b, c), (a, c, d)]
    return dict(id="table", name="table", group="base", mat="petg", color="#c9b79c", kind="mount", where="", flat=True,
                v=np.array(v, np.float32), t=np.array(t, np.int32))


def product(direction, q1, a2, size=(1800, 1350), samples=30):
    return lambda name: draw(name, [*BODIES, table_top()], direction, frame=BODIES, q1=q1, a2=a2, floor=p.TABLE - 700, size=size, samples=samples, margin=1.12)


def rear(name):
    draw(name, BODIES, (-1, -.62, .42), q1=35, a2=130, floor="base", samples=26)


def exploded(name):
    def off(i):
        k = i["id"]
        if i["group"] in ("link1", "inner", "link2") and k not in ("P05", "B07.1", "P06", "B08", "B08c", "B18.1", "B10.1", *N_P06): return (105 if k != "P09" else 160, 0, 0)
        if k == "P02" or "rear cover" in i["where"]: return (-150, 0, 0)
        if k in ("P05", "B07.1", "P06", "B08", "B08c", "B18.1", "B10.1", *N_P06) or i["group"].startswith("rotor") or re.match(r"P03|P1[23]|B0[2-5]\.", k) or re.search("cradle|motor", i["where"]): return (-75, 0, 0)
        if k in ("P10", "E09") or "base to tower" in i["where"]: return (0, 0, -90)
        if "foot to rail" in i["where"]: return (0, 80 if i["v"][:, 1].mean() > 0 else -80, -245)
        if re.match("P1[45]|G02", k): return (0, 80 if i["v"][:, 1].mean() > 0 else -80, -260 if k[0] == "P" else -285)
        if k.startswith("G01") or "rail" in i["where"]: return (0, 0, -260)
        if k == "P11" or i["kind"] in ("elec",) or k.startswith("H") or re.search("floor|ODrive|Pi|relay|resistor", i["where"]): return (0, 0, -220)
        return None
    s = [i for i in BODIES if i["kind"] != "wire"]
    draw(name, s, (1, .95, .42), lab("P01", "P02", "P05", "P06", "P07", "P08", "P09", "P10", "P11", "P12.1", "P13.1", "G01.1", "P14.1", "G02.1", "E01", "E02", "E03", "B03.1s", "E09"), offset=off, lens=85, size=(2000, 1500), samples=22)


def electronics(name):
    s = rx("P11", "E.*", "H.*", where="ODrive|Pi|relay|resistor|spacer")
    draw(name, [i for i in s if i["id"] not in ("E09",)], (.3, 0, 1), lab(*[k for k in NAME if k[0] == "E" and k not in ("E09",)], "H11", "P11"), size=(1900, 1400), samples=22)


def cables(name):
    s = rx("P11", "E.*", "H.*", "W.*", "P03.*", "B03.*", "B05.*")
    colour = lambda i: CABLE[i["id"]][2] if i["kind"] == "wire" else None  # noqa: E731
    pale = lambda i: i["kind"] != "wire"  # noqa: E731
    draw(name, s, (-.55, .6, .75), lab(*CABLE), size=(2000, 1600), ghost=pale, colour=colour, samples=20)
    low = [i for i in s if not i["id"].startswith(("P03", "B0"))]
    draw(name + "_top", low, (.02, 0, 1), lab(*CABLE), size=(2000, 1500), ghost=pale, colour=colour, samples=20, frame=rx("P11"))


N_P06 = ("N01", "N02", "N03", "N04")
# How far the parts stand off along the shaft in the two pictures of the bench
BENCH = {"B18.2": (22, 0, 0), "B13": (-60, 0, 0), "P09": (0, 0, 0), "B17": (62, 0, 0)}
LAID = {"B10.2": (-8, 0, 0), "B11.4": (-8, 0, 0), "B11.2": (-52, 0, 0), "B11.3": (-52, 0, 0), "B09.1": (-66, 0, 0), "B09.2": (-66, 0, 0), "B12": (-66, 0, 0), "B13c": (-84, 0, -12)}


# --- assembly steps: what is new in its own colours, what is there already in pale grey ------------------------------------------
STEPS = {  # new bodies, new screws, earlier steps, view, how far the new parts stand off
    "s01_motor": (r"P03\.1 B03\.1[sr] P04\.1 P12\.1 B04\.1 B05\.1 P13\.1 B02\.1", "encoder clip", "", (-.9, 1, .5), None),
    "s02_quill": (r"P01 B01\.. P05 B07\.1", "", "", (-1, -.7, .5), lambda i: (-90, 0, 0) if i["id"] in ("P05", "B07.1") else None),
    "s03_motor1": (r"P03\.1 B03\.1[sr] P04\.1 P12\.1 B04\.1 B05\.1 P13\.1 B02\.1", "", "s02_quill", (-1, -.7, .5), lambda i: (-70, 0, 0)),
    "s04_shaft": (r"B08 B08c B18\.1 P06 B10\.1 N0[1-4]", "pulley of motor 2", "s02_quill s03_motor1", (-1, -.7, .5), lambda i: (-60, 0, 0)),
    "s05_motor2": (r"P03\.2 B03\.2[sr] P04\.2 P12\.2 B04\.2 B05\.2 P13\.2 B02\.2", "", "s02_quill s03_motor1 s04_shaft", (-1, .7, .5), lambda i: (-70, 0, 0)),
    "s06_link1": (r"P07 B06 B07\.3 B1[456] N05", "link 1 to quill|idler", "s02_quill s04_shaft", (1, -.8, .4), lambda i: (60, 0, 0) if i["id"] != "B06" else (30, 0, 0)),
    "s07_link2": (r"P09 B18\.2 B13 B17 N0[6-9]", "link 2 to its metal hub|end of its shaft", "", (1, -.8, .5), lambda i: BENCH.get(i["id"], (-22, 0, 0) if i["id"][0] == "N" else (75, 0, 0) if "end of" in i["where"] else (42, 0, 0))),
    "s08_lid": (r"P08 B07\.[24] B09\.. B12 B13c B10\.2 B11\.[234]", "", "s07_link2", (-1, -.8, .4), lambda i: LAID.get(i["id"], (-30, 0, 0))),
    "s09_front": (r"P08 P09 B07\.[24] B09\.. B1[237]c? B18\.2 N0[6-9] B10\.2 B11\..", "lid to case|link 2", "s06_link1 s04_shaft", (1, -.8, .4), lambda i: (60, 0, 0) if i["id"] != "B11.1" else (22, 0, 0)),
    "s10_floor": (r"P11 G01\.. H0.", "floor to rail|floor to brass", "", (.6, -.8, .8), lambda i: None),
    "s11_boards": (r"E0[1-8]c? E1. H1.", "ODrive to|Pi to|relay to|resistor to", "s10_floor", (.25, -.6, 1), lambda i: None),
    "s12_base": ("P10 E09", "base to tower", "", (-1, -.8, .6), None),
    "s14_feet": (r"P1[45]\.. G02\..", "foot to rail", "", (.8, -.75, .55), lambda i: (0, 45 if i["v"][:, 1].mean() > 0 else -45, -25 if i["id"][:3] == "G02" else 0)),
}


def there(name):
    ids, screws, before, _, _ = STEPS[name]
    out = [i for b in before.split() for i in there(b)]
    return out + rx(*ids.split(), where=screws or None)


def step(name):
    ids, screws, before, d, off = STEPS[name]
    new = rx(*ids.split(), where=screws or None)
    if name == "s01_motor": new = [i for i in new if i["kind"] != "fastener" or i["v"][:, 1].mean() < 0]        # module 1 sits at negative y
    key = {i["id"] for i in new}
    old = [i for b in before.split() for i in there(b) if i["id"] not in key]
    if name == "s12_base": old = there("s02_quill")
    if name == "s09_front": old = [i for i in old if i["id"] != "P01"]
    names, seen = [], set()
    for i in new:
        k = i["id"]
        text = NAME.get(k)
        if text and (text, k[:3]) not in seen and not k.endswith("r"):
            seen.add((text, k[:3]))
            names.append(k)
    k = dict(offset=lambda i: off(i) if i["id"] in key else None) if off else {}
    if name == "s14_feet": old = rx(r"G01\..", "P1[01]", "P01", where="floor to rail")
    draw(name, list({i["id"]: i for i in [*old, *new]}.values()), d, lab(*names), ghost=(lambda i: i["id"] not in key) if old else None, samples=16, **k)


def hubs(name):
    """Both metal hubs between their shaft and their printed part, pulled apart along the axis."""
    s = rx("B08", "B08c", "B18.1", "P06", "N0[1-46-9]", "B13", "B18.2", "P09", where="pulley of motor 2 to|link 2 to its")
    a, b = (0, -48, 0), (0, 48, 110)
    x = {"B08": (a, -10), "B08c": (a, -10), "B18.1": (a, -55), "P06": (a, 0), "B13": (b, -75), "B18.2": (b, 15), "P09": (b, -20)}

    def off(i):
        k = i["id"]
        side = a if "motor 2" in i["where"] else b
        where, dx = x.get(k) or (side, (-80 if side is a else -45) if k[0] == "N" else 40)
        return (where[0] + dx, *where[1:])
    draw(name, s, (-1, .6, .35), lab("B08", "B18.1", "P06", "B13", "B18.2", "P09"), size=(1900, 1100), offset=off, samples=22)


# --- sections --------------------------------------------------------------------------------------------------------------------
def magnet(name):
    """Pulley of motor 1, its magnet and the cap, pulled apart along the axis."""
    far = {"P04.1": 0, "B04.1": -16, "P12.1": -32}
    s = [i for i in rx(*far, where="magnet cap") if i["kind"] != "fastener" or i["v"][:, 1].mean() < 0]
    draw(name, s, (-1, .75, .45), lab(*far), size=(1700, 1000), offset=lambda i: (far.get(i["id"], -52), 0, 0), samples=22)


def stops(name):
    """Section of the elbow: what sets the place of each part along the short shaft."""
    section(name, r"P0[789]|B07\.[34]|B09\.2|B10\.2|B11\.[34]|B1[237]c?|B18\.2|N0[6-9]|F\d+",
            ("P07", "P08", "P09", "B07.3", "B07.4", "B09.2", "B10.2", "B11.3", "B13", "B13c", "B17", "B18.2"), ("B18.2", "B13", "B13c", "B17", "B09.2", "B07.3", "B07.4", "B10.2", "B11.3"))


def section(name, ids=r"P0[1256789]|B0[1679].*|B1[0-8].*|B08c|N0[1-46-9]|B02.*|B08|P0[34].*|P1[23].*|B03.*|B04.*|B05.*", names=None, frame=None):
    """The shoulder and the arm cut along the axes, from solids, so that the cut faces are closed."""
    import assembly as A
    from build123d import Compound
    from meshdump import triangles
    from parts import bx
    keep = {i.id: i for i in A.build_all() if re.fullmatch(ids, i.id) and (i.kind != "fastener" or i.name.startswith("M4x8 ") or "metal hub" in A.FASTENERS[int(i.id[1:]) - 1]["where"])}
    half = bx(-90, 60, 0, 90, -p.L1 - 40, 60)
    bodies = []
    for i in keep.values():
        cut = Compound(list(i.shape.solids())) & half
        solids = cut.solids() if hasattr(cut, "solids") else [s for c in cut for s in c.solids()]
        if solids:
            v, t = triangles(Compound(list(solids)), 0.05, 0.2)
            src = next(b for b in BODIES if b["id"] == i.id)
            bodies.append({**src, "v": np.array(v, np.float32), "t": np.array(t, np.int32), "flat": True})
    tint = {"P01": "#8d99a6", "P05": "#f26a1b", "P06": "#f7a072", "P07": "#5b6b7b", "P08": "#f2a541", "P09": "#e4572e", "P02": "#a9b4bf"}
    names = names or ("P01", "P02", "P05", "P06", "P07", "P08", "P09", "B01.1", "B01.2", "B07.1", "B07.2", "B07.3", "B07.4", "B08", "B13", "B09.1", "B09.2", "B12", "B11.1", "B08c", "B13c", "B18.1", "B18.2")
    draw(name, bodies, (0, -1, 0.02), lab(*names), lens=120, size=(1900, 1500), colour=lambda i: tint.get(i["id"]), samples=20, frame=[b for b in bodies if (b["id"] in frame if frame else b["id"] not in ("P01", "P02"))])


ALL = {"hero": product((1, .55, .28), 38, 128, samples=48), "front": product((1, 0, .05), -40, 62), "rear": rear, "exploded": exploded,
       "electronics": electronics, "cables": cables, "section": section, "hubs": hubs, "magnet": magnet, "stops": stops, **{k: step for k in STEPS}}

if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    share, shares, names = int(sys.argv[3]), int(sys.argv[4]), sys.argv[5:] or list(ALL)
    for n in names[share::shares]:
        ALL[n](n)
        print("ok", n, flush=True)
