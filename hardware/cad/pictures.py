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
    "P04.1": ("pulley 32T", "polea 32T"), "P04.2": ("pulley 32T", "polea 32T"), "P05": ("hollow shaft, 120T", "eje hueco, 120T"),
    "P06": ("inner shaft, 120T", "eje interior, 120T"), "P16": ("pulley 60T", "polea 60T"), "P17": ("hub cap", "tapa del codo"), "P18": ("central bench", "bancada central"), "P19": ("rear bench", "bancada trasera"), "P20": ("bearing keeper", "anillo del rodamiento"), "P21": ("stop ring", "anillo de tope"), "P22": ("stop cap", "tapa de tope"), "P07": ("case with elbow post", "caja con el poste del codo"), "P08": ("lid of link 1", "tapa del eslabón 1"),
    "P09": ("link 2, 60T", "eslabón 2, 60T"), "P10": ("base housing", "carcasa de la base"), "P11": ("floor", "suelo"),
    "P12.1": ("magnet cap", "tapa del imán"), "P12.2": ("magnet cap", "tapa del imán"), "P13.1": ("encoder clip", "puente del encóder"), "P13.2": ("encoder clip", "puente del encóder"),
    "B01.1": ("bearing 6705", "rodamiento 6705"), "B01.2": ("bearing 6705", "rodamiento 6705"),
    "B18.1": ("bearing 6707", "rodamiento 6707"), "B18.2": ("bearing 6707", "rodamiento 6707"),
    "B02.1": ("belt 300", "correa 300"), "B02.2": ("belt 300", "correa 300"), "B03.1s": ("motor 1", "motor 1"), "B03.2s": ("motor 2", "motor 2"),
    "B03.1r": ("motor 1", "motor 1"), "B03.2r": ("motor 2", "motor 2"),
    "B04.1": ("magnet", "imán"), "B05.1": ("AS5048A", "AS5048A"), "B05.2": ("AS5048A", "AS5048A"), "B06.1": ("O-ring 35x1", "junta 35x1"),
    "B06.2": ("O-ring 15x1", "junta 15x1"), "B06.3": ("O-ring 25x1", "junta 25x1"), "B06.4": ("O-ring 35x1", "junta 35x1"), "B07.1": ("bearing 6702", "rodamiento 6702"),
    "B07.2": ("bearing 6702", "rodamiento 6702"), "B08": ("washer 15 mm", "arandela 15 mm"), "N01": ("lock nut M5", "tuerca M5"), "N03": ("lock nut M5", "tuerca M5"),
    "B14": ("idler 623", "tensor 623"), "B12": ("belt 400", "correa 400"),
    "E01": ("24 V supply", "fuente 24 V"), "E01c": ("coiled lead", "cable enrollado"), "E02": ("ODrive", "ODrive"), "E03": ("Raspberry Pi", "Raspberry Pi"),
    "E04": ("CAN board", "placa CAN"), "E05": ("brake resistor", "resistencia de freno"), "E06": ("80 °C cut-out", "corte a 80 °C"),
    "E07": ("relay", "relé"), "E08": ("5 V converter", "convertidor 5 V"), "E09": ("stop button", "botón de paro"), "E10": ("fuse", "fusible"),
    "E11": ("DC socket", "conector DC"), "E12": ("NTC 5D-20", "NTC 5D-20"), "E13": ("stacking header", "conector alto"),
    "H01": ("brass spacer", "separador de latón"), "H11": ("strap", "cinta"), "H12": ("strap", "cinta"),
    "G01.1": ("rail", "riel"), "G01.2": ("rail", "riel"), "G02.1": ("rubber foot", "goma"),
    "P14.1": ("foot on the rail", "tapa con pata"), "P15.1": ("foot on the rail", "tapa con pata"), "P23": ("crosspiece", "travesaño en H")}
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
    """From behind without the rear cover: the benches and the lock nut of the inner shaft."""
    draw(name, [i for i in BODIES if i["id"] != "P02" and "rear cover" not in i["where"]], (-1, -.62, .42), q1=35, a2=130, floor="base", samples=26)


def exploded(name):
    def off(i):
        k = i["id"]
        if i["group"] in ("link1", "inner", "link2") and k not in REAR: return (160 if k in FRONT or "elbow post" in i["where"] else 130 if k == "P08" or "lid" in i["where"] else 85, 0, 0)
        if k == "P02" or "rear cover" in i["where"]: return (-150, 0, 0)
        if k in REAR or i["group"].startswith("rotor") or re.match(r"P03|P1[23]|B0[2-5]\.", k) or re.search("cradle|motor", i["where"]): return (-75, 0, 0)
        if k in ("P10", "E09") or "base to tower" in i["where"]: return (0, 0, -90)
        if "foot to rail" in i["where"]: return (0, 80 if i["v"][:, 1].mean() > 0 else -80, -245)
        if re.match("P1[45]|G02", k): return (0, 80 if i["v"][:, 1].mean() > 0 else -80, -260 if k[0] == "P" else -285)
        if k == "P23" or "crosspiece to" in i["where"]: return (0, 0, -305 if k == "P23" else -330)
        if k.startswith("G01") or "rail" in i["where"]: return (0, 0, -260)
        if k == "P11" or i["kind"] in ("elec",) or k.startswith("H") or re.search("floor|ODrive|Pi|relay|resistor", i["where"]): return (0, 0, -220)
        return None
    s = [i for i in BODIES if i["kind"] != "wire"]
    draw(name, s, (1, .95, .42), lab("P01", "P02", "P05", "P06", "P07", "P08", "P09", "P16", "P17", "P18", "P19", "P10", "P11", "P23", "P12.1", "P13.1", "G01.1", "P14.1", "G02.1", "E01", "E02", "E03", "B03.1s", "E09"), offset=off, lens=85, size=(2000, 1500), samples=22)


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


REAR = ("P05", "P06", "P18", "P19", "P20", "P21", "P22", "B18.2", "B07.1", "B06.2", "B06.4", "B08", "N01")
FRONT = ("P09", "B01.1", "B01.2", "P17", "B06.3")
# How far the parts of each printed shaft stand off along it
APART = {"N01": -250, "B08": -236, "P22": -222, "B06.2": -212, "P20": -192, "B07.1": -180, "P19": -156, "P06": -122, "P21": -52, "B06.4": -40, "B18.2": -28, "P18": -8, "P05": 25,
         "B18.1": 40, "P16": 45, "B07.2": 60}


def apart(i):
    far = {"stop ring": -66, "keeper": -207, "inner shaft": 80}
    return (APART.get(i["id"], next((v for k, v in far.items() if k in i["where"]), 0)), 0, 0)


# --- assembly steps: what is new in its own colours, what is there already in pale grey ------------------------------------------
STEPS = {  # new bodies, new screws, earlier steps, view, how far the new parts stand off
    "s01_motor": (r"P03\.1 B03\.1[sr] P04\.1 P12\.1 B04\.1 B05\.1 P13\.1 B02\.1", "encoder clip", "", (-.9, 1, .5), None),
    "s02_quill": (r"P01 B18\.1 P05", "", "", (-1, -.7, .5), lambda i: {"P05": (-85, 0, 0), "B18.1": (40, 0, 0)}.get(i["id"])),
    "s03_motor1": (r"P03\.1 B03\.1[sr] P04\.1 P12\.1 B04\.1 B05\.1 P13\.1 B02\.1", "", "s02_quill", (-1, -.7, .5), lambda i: (-70, 0, 0)),
    "s04_bench1": (r"P18 B18\.2 P21 B06\.4", "central bench|stop ring", "s02_quill s03_motor1", (-1, -.7, .5),
                   lambda i: ({"B18.2": -72, "P18": -45, "B06.4": -88, "P21": -100}.get(i["id"], -118 if "ring" in i["where"] else -75), 0, 0)),
    "s05_shaft": (r"P06", "", "s02_quill s03_motor1 s04_bench1", (-1, -.7, .5), lambda i: (-80, 0, 0)),
    "s06_motor2": (r"P03\.2 B03\.2[sr] P04\.2 P12\.2 B04\.2 B05\.2 P13\.2 B02\.2", "", "s02_quill s03_motor1 s04_bench1 s05_shaft", (-1, .7, .5), lambda i: (-70, 0, 0)),
    "s07_bench2": (r"P19 B07\.1 P20 P22 B06\.2 B08 N01", "rear bench", "s02_quill s03_motor1 s04_bench1 s05_shaft s06_motor2", (-1, -.7, .5),
                   lambda i: ({"P19": -45, "B07.1": -72, "P20": -88, "B06.2": -112, "P22": -122, "B08": -132, "N01": -142}.get(i["id"], -108 if "keeper" in i["where"] else -75), 0, 0)),
    "s08_link1": (r"P07 B06\.1 B14 B15\.. B16 N0[23]", "link 1 to its|idler", "s02_quill s05_shaft", (1, -.8, .4), lambda i: (60, 0, 0) if i["id"] != "B06.1" else (30, 0, 0)),
    "s09_link2": (r"P09 B01\..", "", "", (-1, -.8, .5), lambda i: {"B01.1": (-30, 0, 0), "B01.2": (40, 0, 0)}.get(i["id"])),
    "s10_front": (r"P09 B01\.. P16 B12 B06\.3 P17", "through the (inner|elbow)", "s08_link1", (1, -.8, .4), lambda i: ({"B06.3": 78, "P17": 90}.get(i["id"], 105 if i["kind"] == "fastener" else 52), 0, 0)),
    "s11_lid": (r"P08 B07\.2", "lid to case", "s10_front", (1, -.8, .4), lambda i: ({"P08": 75, "B07.2": 35}.get(i["id"], 100), 0, 0)),
    "s12_floor": (r"P11 G01\.. H0.", "floor to rail|floor to brass", "", (.6, -.8, .8), lambda i: None),
    "s12_cross": (r"P23", "crosspiece", "s12_floor", (-.5, -.7, -1), lambda i: (0, 0, -40 if i["id"] == "P23" else 35 if "floor" in i["where"] else -65)),
    "s13_boards": (r"E0[1-8]c? E1. H1.", "ODrive to|Pi to|relay to|resistor to", "s12_floor", (.25, -.6, 1), lambda i: None),
    "s14_base": ("P10 E09", "base to tower", "", (-1, -.8, .6), None),
    "s15_feet": (r"P1[45]\.. G02\..", "foot to rail", "", (.8, -.75, .55), lambda i: (0, 45 if i["v"][:, 1].mean() > 0 else -45, -25 if i["id"][:3] == "G02" else 0)),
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
    if name == "s14_base": old = there("s07_bench2")
    if name in ("s10_front", "s11_lid"): old = [i for i in old if i["id"] not in ("P01", "P05", "P06", "N01", "B08", "B06.2", "B06.4", "B07.1") and not re.match("B(0[2-5]|18)|P(0[34]|1[2389]|2[012])", i["id"]) and not re.search("bench|stop ring|cradle|bell", i["where"])]
    names, seen = [], set()
    for i in new:
        k = i["id"]
        text = NAME.get(k)
        if text and (text, k[:3]) not in seen and not k.endswith("r") and not (name == "s10_front" and k[0] == "N"):  # these nuts are hidden
            seen.add((text, k[:3]))
            names.append(k)
    k = dict(offset=lambda i: off(i) if i["id"] in key else None) if off else {}
    if name == "s15_feet": old = rx(r"G01\..", "P1[01]", "P23", "P01", where="floor to rail|crosspiece")
    draw(name, list({id(i): i for i in [*old, *new]}.values()), d, lab(*names), ghost=(lambda i: i["id"] not in key) if old else None, samples=16, **k)


def shafts(name):
    """Both printed shafts with everything that sits on them, pulled apart along the axis."""
    s = rx("P0[56]", "P16", "P18", "P19", "P2[012]", "N01", "B07.*", "B18.*", "B06\\.[124]", "B08", where="through the inner|stop ring|bearing keeper")
    draw(name, s, (-.8, -1, .4), lab("N01", "B08", "P22", "B06.2", "P20", "B07.1", "P19", "P06", "P21", "B06.4", "B18.2", "P18", "P05", "B18.1", "P16", "B07.2"), size=(2200, 1300), offset=apart, samples=22)


# --- sections --------------------------------------------------------------------------------------------------------------------
def magnet(name):
    """Pulley of motor 1, its magnet and the cap, pulled apart along the axis."""
    far = {"P04.1": 0, "B04.1": -16, "P12.1": -32}
    s = [i for i in rx(*far, where="magnet cap") if i["kind"] != "fastener" or i["v"][:, 1].mean() < 0]
    draw(name, s, (-1, .75, .45), lab(*far), size=(1700, 1000), offset=lambda i: (far.get(i["id"], -52), 0, 0), samples=22)


def encoder(name):
    """How the board of motor 1 is held: the pins of the clip pass through both of its holes into the arm of the cradle."""
    far = {"P03.1": 0, "B05.1": -22, "P13.1": -44}
    s = [i for i in rx(*far, where="encoder clip") if i["kind"] != "fastener" or i["v"][:, 1].mean() < 0]
    draw(name, s, (-.12, .55, .8), lab(*far), size=(1700, 1000), offset=lambda i: (far.get(i["id"], -66), 0, 0), samples=22, frame=rx("B05.1", "P13.1"), margin=1.5)


def elbow(name):
    """Section of the elbow: link 2 turns like a wheel on the printed post of the case."""
    section(name, r"P0[789]|P17|B01\..|B06\.3|B12|N03|F\d+", ("P07", "P09", "P17", "B01.1", "B01.2", "B06.3", "N03", "B12"), ("P17", "B01.1", "B01.2", "P09"), z=-p.L1)


def shoulder(name):
    """Section of the shoulder: hollow shaft in the tower, inner shaft in the hollow one."""
    section(name, r"P0[15678]|P16|P18|P19|P2[012]|B0[678].*|B18\..|B12|B02\..|N01|F\d+", ("P01", "P18", "P19", "P20", "P21", "P22", "P05", "P06", "P07", "P08", "P16", "B18.1", "B18.2", "B07.1", "B07.2", "B08", "N01"), ("P05", "P06", "P19", "P08"), z=0)


def section(name, ids=r"P0[1256789]|P1[6789]|P2[012]|B0[1678].*|B1[2-8].*|N0[13]|B02.*|P0[34].*|P1[23].*|B03.*|B04.*|B05.*", names=None, frame=None, z=None):
    """The shoulder and the arm cut along the axes, from solids, so that the cut faces are closed."""
    import assembly as A
    from build123d import Compound
    from meshdump import triangles
    from parts import bx
    keep = {i.id: i for i in A.build_all() if re.fullmatch(ids, i.id) and (i.kind != "fastener" or re.search("through the (inner|elbow)", A.FASTENERS[int(i.id[1:]) - 1]["where"]))}
    half = bx(-97, 60, 0, 90, -p.L1 - 40, 60) if z is None else bx(-97, 60, 0, 90, z - 45, z + 45)
    bodies = []
    for i in keep.values():
        cut = Compound(list(i.shape.solids())) & half
        solids = cut.solids() if hasattr(cut, "solids") else [s for c in cut for s in c.solids()]
        if solids:
            v, t = triangles(Compound(list(solids)), 0.05, 0.2)
            src = next(b for b in BODIES if b["id"] == i.id)
            bodies.append({**src, "v": np.array(v, np.float32), "t": np.array(t, np.int32), "flat": True})
    tint = {"P01": "#8d99a6", "P05": "#f26a1b", "P06": "#f7a072", "P07": "#5b6b7b", "P08": "#f2a541", "P09": "#e4572e", "P02": "#a9b4bf", "P16": "#3f8f5b", "P17": "#2f6fb5", "P18": "#c2185b", "P19": "#c2185b", "P20": "#6a4c93", "P21": "#6a4c93", "P22": "#6a4c93"}
    names = names or ("P01", "P02", "P05", "P06", "P07", "P08", "P09", "P16", "P17", "P18", "P19", "B18.1", "B18.2", "B07.1", "B07.2", "B01.1", "B01.2", "B12", "N01", "N03")
    draw(name, bodies, (0, -1, 0.02), lab(*names), lens=120, size=(2400, 1350), colour=lambda i: tint.get(i["id"]), samples=20, frame=[b for b in bodies if (b["id"] in frame if frame else b["id"] not in ("P01", "P02"))])


ALL = {"hero": product((1, .55, .28), 38, 128, samples=48), "front": product((1, 0, .05), -40, 62), "rear": rear, "exploded": exploded,
       "electronics": electronics, "cables": cables, "section": section, "shafts": shafts, "magnet": magnet, "encoder": encoder, "elbow": elbow, "shoulder": shoulder, **{k: step for k in STEPS}}

if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    share, shares, names = int(sys.argv[3]), int(sys.argv[4]), sys.argv[5:] or list(ALL)
    for n in names[share::shares]:
        ALL[n](n)
        print("ok", n, flush=True)
