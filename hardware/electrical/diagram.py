"""Draws the wiring overview, docs/media/wiring.svg and wiring-es.svg. The wires themselves are in wires.csv."""
from pathlib import Path

OUT = Path(__file__).resolve().parents[2] / "docs/media"
RED, BLACK, BLUE, GREEN, ORANGE, PURPLE = "#c62828", "#333333", "#1565c0", "#2e7d32", "#c05a00", "#7b1fa2"

# x, y, width, height, title, lines; each text in English and Spanish
BOXES = [
    (20, 70, 150, 90, ("24 V 5 A supply", "Fuente 24 V 5 A"), [("closed, with plug", "cerrada, con conector"), ("mains side inside", "red eléctrica dentro")]),
    (215, 70, 110, 90, ("DC socket", "Conector DC"), [("5.5 x 2.5 mm", "5,5 x 2,5 mm")]),
    (370, 70, 110, 90, ("Fuse", "Fusible"), [("7.5 A", "7,5 A")]),
    (600, 70, 130, 90, ("Relay contact", "Contacto del relé"), [("30 to 87", "30 a 87")]),
    (775, 70, 110, 90, ("NTC 5D-20", "NTC 5D-20"), [("start-up current", "arranque suave")]),
    (520, 230, 130, 90, ("Stop button", "Botón de paro"), [("11-12 opens", "11-12 abre"), ("13-14 closes", "13-14 cierra")]),
    (690, 230, 110, 90, ("Cut-out 80 °C", "Corte 80 °C"), [("on the resistor", "en la resistencia")]),
    (840, 230, 110, 90, ("Relay coil", "Bobina del relé"), [("86, 85", "86, 85"), ("with 1N4007", "con 1N4007")]),
    (300, 390, 130, 90, ("5 V converter", "Convertidor 5 V"), [("24 V to 5 V, 3 A", "24 V a 5 V, 3 A")]),
    (500, 390, 190, 150, ("Raspberry Pi", "Raspberry Pi"), [("4: 5 V   6: 0 V", "4: 5 V   6: 0 V"), ("37: stop   39: 0 V", "37: paro   39: 0 V"), ("CAN board on top", "placa CAN encima"), ("120 ohm on", "120 ohmios activos")]),
    (1010, 60, 190, 420, ("ODrive 3.6", "ODrive 3.6"), []),
    (1010, 560, 190, 90, ("Brake resistor", "Resistencia de freno"), [("2 ohm 50 W", "2 ohmios 50 W")]),
    (1270, 60, 170, 80, ("Motor 1: link 1", "Motor 1: eslabón 1"), [("5010 360 KV", "5010 360 KV")]),
    (1270, 155, 170, 100, ("Encoder 1, NTC 1", "Encóder 1, NTC 1"), [("select: J3-14", "selección: J3-14"), ("temperature: J3-13", "temperatura: J3-13")]),
    (1270, 300, 170, 80, ("Motor 2: link 2", "Motor 2: eslabón 2"), [("5010 360 KV", "5010 360 KV")]),
    (1270, 395, 170, 100, ("Encoder 2, NTC 2", "Encóder 2, NTC 2"), [("select: J3-16", "selección: J3-16"), ("temperature: J3-12", "temperatura: J3-12")]),
]
PORTS = [(1020, 118, "DC +", "start"), (1020, 178, "DC −", "start"), (1020, 445, "J3: CAN 3, 4", "start"), (1190, 104, "M0", "end"), (1190, 209, "J3", "end"),
         (1190, 344, "M1", "end"), (1190, 449, "J3", "end"), (1105, 468, "AUX", "middle")]
WIRES = [  # colour, points, label (English, Spanish), where
    (RED, [(170, 115), (215, 115)], None, None),
    (RED, [(325, 105), (370, 105)], ("W5", "W5"), (347, 97)),
    (RED, [(480, 115), (600, 115)], ("W6", "W6"), (520, 107)),
    (RED, [(730, 115), (775, 115)], ("W7a", "W7a"), (752, 107)),
    (RED, [(885, 115), (1010, 115)], ("W7b", "W7b"), (945, 107)),
    (BLACK, [(270, 160), (270, 190), (980, 190), (980, 175), (1010, 175)], ("W8, 0 V", "W8, 0 V"), (420, 183)),
    (RED, [(560, 115), (560, 230)], ("W6", "W6"), (580, 215)),
    (PURPLE, [(650, 275), (690, 275)], ("W10", "W10"), (670, 267)),
    (PURPLE, [(800, 275), (840, 275)], ("W10", "W10"), (820, 267)),
    (BLACK, [(895, 230), (895, 190)], None, None),
    (RED, [(500, 115), (500, 210), (340, 210), (340, 390)], ("W13", "W13"), (360, 340)),
    (BLACK, [(300, 190), (300, 420)], None, None),
    (RED, [(430, 435), (500, 435)], ("W12, 5 V", "W12, 5 V"), (465, 427)),
    (GREEN, [(585, 320), (585, 390)], ("W11, stop", "W11, paro"), (625, 360)),
    (BLUE, [(690, 440), (1010, 440)], ("W14, CAN", "W14, CAN"), (850, 432)),
    (ORANGE, [(1105, 480), (1105, 560)], ("W9", "W9"), (1125, 525)),
    (BLACK, [(1200, 100), (1270, 100)], ("W1", "W1"), (1235, 92)),
    (BLUE, [(1200, 205), (1270, 205)], ("W3", "W3"), (1235, 197)),
    (BLACK, [(1200, 340), (1270, 340)], ("W2", "W2"), (1235, 332)),
    (BLUE, [(1200, 445), (1270, 445)], ("W4", "W4"), (1235, 437)),
]
JOINTS = [(560, 115, RED), (500, 115, RED), (300, 190, BLACK), (895, 190, BLACK)]
TITLE = ("Wiring: everything in the base except motors and encoders", "Cableado: todo en la base excepto motores y encóderes")
NOTES = [
    ("Pressing the stop button opens the relay: the ODrive loses its 24 V, the Pi stays on and is told by contact 13-14.",
     "Al pulsar el paro se abre el relé: el ODrive pierde los 24 V, la Pi sigue encendida y recibe el aviso por el contacto 13-14."),
    ("A hot brake resistor (80 °C) opens the same circuit. Never plug or unplug a motor or an encoder with the power on.",
     "Una resistencia de freno caliente (80 °C) abre el mismo circuito. No conecte ni desconecte motores o encóderes con tensión."),
]


def draw(k):
    s = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1460 760" role="img">', f"<title>{TITLE[k]}</title>",
         "<style>text{font-family:system-ui,'Segoe UI',Arial,sans-serif;fill:#1d2733}.t{font-size:22px;font-weight:700}"
         ".h{font-size:15px;font-weight:700;text-anchor:middle}.s{font-size:13px;text-anchor:middle}.n{font-size:14.5px}"
         ".w{font-size:13px;font-weight:600;text-anchor:middle;stroke:#fff;stroke-width:4px;paint-order:stroke}</style>",
         '<rect width="1460" height="760" fill="#fff"/>', f'<text x="20" y="36" class="t">{TITLE[k]}</text>']
    for colour, points, _, _ in WIRES:
        s.append(f'<polyline points="{" ".join(f"{x},{y}" for x, y in points)}" fill="none" stroke="{colour}" stroke-width="3"/>')
    s += [f'<circle cx="{x}" cy="{y}" r="5" fill="{c}"/>' for x, y, c in JOINTS]
    for x, y, w, h, title, lines in BOXES:
        s.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="8" fill="#f4f6f8" stroke="#44505c" stroke-width="1.5"/>')
        s.append(f'<text x="{x + w / 2}" y="{y + 24}" class="h">{title[k]}</text>')
        s += [f'<text x="{x + w / 2}" y="{y + 46 + 19 * n}" class="s">{line[k]}</text>' for n, line in enumerate(lines)]
    s += [f'<text x="{x}" y="{y + 4}" style="font-size:12.5px;text-anchor:{a}">{t}</text>' for x, y, t, a in PORTS]
    s += [f'<text x="{at[0]}" y="{at[1]}" class="w">{label[k]}</text>' for _, _, label, at in WIRES if label]
    s += [f'<text x="20" y="{700 + 26 * n}" class="n">{note[k]}</text>' for n, note in enumerate(NOTES)]
    return "\n".join([*s, "</svg>", ""])


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    for number, name in enumerate(("wiring.svg", "wiring-es.svg")):
        (OUT / name).write_text(draw(number), encoding="utf-8")
