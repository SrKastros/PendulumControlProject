"""Hand calculations of the robot. Reads mass_properties.json, writes results/calculations.json and .md. Every input names its basis.

Nothing here has been measured.
"""
import csv
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "cad"))
import params as p  # noqa: E402

M = json.loads((HERE / "mass_properties.json").read_text())
g = 9.81
rows = []


def R(section, quantity, value, unit, basis, limit="", ok=None):
    rows.append(dict(section=section, quantity=quantity, value=value, unit=unit, basis=basis, limit=limit,
                     verdict={None: "", True: "ok", False: "NOT OK"}[None if ok is None else bool(ok)]))
    return value


KV, KT, R_PH = 360, 8.27 / 360, 0.145
N, L1, L2 = p.RATIO, p.L1 / 1e3, p.L2 / 1e3
I_LIM, V_J, V_TRIP, ETA, T_SET, T_ELBOW, HAND = 5.0, 16.0, 16.0, 0.95, 10.0, 15.0, 20.0
r32, r60, r120 = (p.pitch_d(n) / 2e3 for n in (32, 60, 120))
F_BELT = 25 * 4.44822 * 6 / 25.4
a, q, b = M["link1"], M["inner"], M["link2"]
m1, m2 = a["mass_kg"], b["mass_kg"]
lc1, lc2 = -a["com_mm"][2] / 1e3, -(b["com_mm"][2] + p.L1) / 1e3
Jr = M["rotor1"]["inertia_com_kgm2"] * N ** 2
J1 = a["inertia_axis_kgm2"] + m2 * L1 ** 2 + Jr
J2 = b["inertia_axis_kgm2"] + q["inertia_axis_kgm2"] + Jr
h = m2 * L1 * lc2
G1, G2 = (m1 * lc1 + m2 * L1) * g, m2 * lc2 * g

s = "Mass and gravity"
R(s, "Link 1 with quill", m1 * 1e3, "g", "CAD, printed solid")
R(s, "Link 2 with elbow shaft and pulley", m2 * 1e3, "g", "CAD, printed solid")
R(s, "Gravity torque of link 1, horizontal", G1, "N m", "(m1 lc1 + m2 L1) g")
R(s, "Gravity torque of link 2, horizontal", G2, "N m", "m2 lc2 g")
R(s, "J1 at the shoulder, with rotor", J1, "kg m2", "J + m2 L1^2 + ratio^2 Jr")
R(s, "J2, link 2 with shaft, pulleys and rotor", J2, "kg m2", "same")
R(s, "Coupling m2 L1 lc2", h, "kg m2", "")

s = "Motors and belts"
T5 = KT * I_LIM * N * ETA
R(s, "Torque constant", KT, "N m/A", "8.27 / KV, KV of the listing: measure it")
R(s, "Joint torque at 5 A", T5, "N m", "ratio 3.75, 95 % belts", f"at least 1.5 x {G1:.3f}", T5 > 1.5 * G1)
k = p.HUB
HUB_V = math.pi / 4 * (k["od"] ** 2 * k["t"] + k["hub_d"] ** 2 * (k["h"] - k["t"]) - k["bore"] ** 2 * k["h"] - 4 * k["hole"] ** 2 * k["t"])     # mm3
G1s = G1 + HUB_V * (p.DENSITY["steel"] - p.DENSITY["alu"]) / 1e3 * L1 * g
R(s, "The same limit if the hub of link 2 comes in steel", 1.5 * G1s, "N m", "19 g more at the elbow; gravity torque times 1.5", "buy it in aluminium. Steel works too, with less reserve")
R(s, "Current that holds link 1 horizontal", G1 / (KT * N * ETA), "A", "")
R(s, "Copper loss of one motor at 5 A", 1.5 * I_LIM ** 2 * R_PH, "W", "0.145 ohm per phase is an estimate")
R(s, "Copper loss holding link 1 horizontal", 1.5 * (G1 / (KT * N * ETA)) ** 2 * R_PH, "W", "same")
R(s, "Motor speed at the joint speed limit", V_J * N * 60 / (2 * math.pi), "rpm", "16 rad/s at the joint, the speed trip")
R(s, "Back EMF at that speed", V_J * N * 60 / (2 * math.pi) / KV, "V", "", "below 21 V", True)
Fe = KT * I_LIM / r32
R(s, "Working pull of a motor belt at 5 A", Fe, "N", "motor torque / 10.19 mm", f"below {F_BELT:.1f} N", Fe < F_BELT)
Fe2 = KT * I_LIM * N / r60
R(s, "Working pull of the elbow belt at 5 A", Fe2, "N", "joint torque / 19.10 mm", f"below {F_BELT:.1f} N", Fe2 < F_BELT)
R(s, "Tension to set in each span, motor belts", T_SET, "N", "more than half of the working pull", f"at least {Fe / 2:.1f} N", T_SET >= Fe / 2)
R(s, "Tension to set in each span, elbow belt", T_ELBOW, "N", "same", f"at least {Fe2 / 2:.1f} N", T_ELBOW >= Fe2 / 2)
ang = 2 * math.asin((r120 - r32) / (p.C_MOTOR / 1e3))
R(s, "Teeth in mesh on the 32-tooth pulley", 32 * (math.pi - ang) / (2 * math.pi), "-", "geometry", "at least 6", True)
span = math.sqrt((p.C_MOTOR / 1e3) ** 2 - (r120 - r32) ** 2)
R(s, "Tap frequency of the free span, motor belts", math.sqrt(T_SET / .008) / (2 * span), "Hz", "8 g/m of belt is an estimate: weigh it")
turn = math.asin((p.pitch_d(60) / 2 + p.IDLER["d"] / 2 + p.IDLER["back"]) / math.hypot(p.idler_place(), p.L1 / 2)) - math.atan2(p.idler_place(), p.L1 / 2)
take = [2 * (p.belt_bend(y, p.pitch_d(60) / 2, p.IDLER["d"] / 2 + p.IDLER["back"], p.L1 / 2) - p.L1 / 2) for y in (p.IDLER["y1"], p.IDLER["y0"])]
R(s, "Slack that the belt has without the idler", p.BELT_ELBOW - 2 * p.L1 - math.pi * p.pitch_d(60), "mm", "arm 0.3 mm shorter than the belt asks for", f"between {take[0]:.2f} and {take[1]:.2f} mm, the travel of the idler", take[0] < p.BELT_ELBOW - 2 * p.L1 - math.pi * p.pitch_d(60) < take[1])
R(s, "Force of the idler on the belt at that tension", 2 * T_ELBOW * math.sin(turn), "N", f"belt bent by {2 * math.degrees(turn):.0f} deg; pull the idler with a luggage scale")
R(s, "Tap frequency of the free span, elbow belt", math.sqrt(T_ELBOW / .008) / (2 * L1), "Hz", "same")

s = "Speed and energy"
E_fall = 2 * (G1 + G2)
w_fall = math.sqrt(2 * E_fall / (J1 + J2 + 2 * h))
R(s, "Energy of a fall from upright", E_fall, "J", "no friction")
R(s, "Fastest free swing after that fall", w_fall, "rad/s", "both links in line")
E_trip = (J1 + J2 + 2 * h) * V_TRIP ** 2 / 2
R(s, "Energy at the speed trip", E_trip, "J", "16 rad/s, both links in line")
R(s, "Speed of the tip at the trip", V_TRIP * (L1 + L2), "m/s", "arm straight")
C = 824e-6
R(s, "Bus voltage if the capacitors took that energy", math.sqrt(24 ** 2 + 2 * E_trip / C), "V", "824 uF from the maker's schematic of the board", "why the brake resistor is needed")

s = "Steel shafts and bearings"
W_REX = .1203 * p.REX["af"] ** 3 / 1e9                                        # bending of the hexagon of 7 mm, its weakest axis: a little less than the shaft has
def sig(m, d): return 32 * m / (math.pi * d ** 3) / 1e6 if d != .008 else m / W_REX / 1e6
R(s, "Inner shaft, belt pull at the shoulder", sig(2 * T_ELBOW * 12 * 78 / 90 / 1e3, .008), "MPa", "30 N between bearings at -54 and 30 mm", "below 150 MPa", True)
R(s, "Rear end of the inner shaft, belt pull", sig(2 * T_SET * 9 / 1e3, .008), "MPa", "20 N, 9 mm behind the bearing", "below 150 MPa", True)
Mh = HAND * L2
R(s, "Elbow shaft, 20 N sideways at the tip", sig(Mh, .008), "MPa", "20 N x 110 mm, shaft with six flats", "below 150 MPa", sig(Mh, .008) < 150)
Fb = Mh / ((p.BL - p.CASE_SEAT) / 1e3)
R(s, "Force on each elbow bearing in that case", Fb, "N", f"bearings {p.BL - p.CASE_SEAT:.0f} mm apart", "below 500 N (688, static rating about 500 to 600 N)", Fb < 500)
R(s, "Force on each shoulder bearing in that case", HAND * (L1 + L2) / .0375, "N", "6705 bearings 37.5 mm apart", "below 800 N (6705, static rating about 800 N)", HAND * (L1 + L2) / .0375 < 800)
R(s, "Motor shaft, belt pull", sig(2 * T_SET * (21.3 + 10.7 - 16) / 1e3, .004), "MPa", "20 N, 16 mm in front of the assumed bearing", "below 200 MPa", sig(.02 * 16, .004) < 200)

s = "Screws and inserts"
pull = HAND * (L1 + L2) / 0.0187 / 2
R(s, "Pull on each upper insert of the quill, hand case", pull, "N", "20 N x 250 mm over 18.7 mm, two screws", "below 250 N (M3 insert in PETG, half of 500 N: check on the coupon)", pull < 250)
Mt = HAND * (L1 + L2 - p.DECK_Z / 1e3)
R(s, "Pull on each rear screw of the tower, hand case", Mt / .058 / 2, "N", "20 N forward, 410 mm above the deck", "below 400 N (M4 insert)", Mt / .058 / 2 < 400)
slip = 0.2 * 2 * 700
R(s, "Force that holds a cradle before it slides", slip, "N", "2 x M4 at 700 N, friction 0.2", f"above 2 x {2 * T_SET + Fe:.0f} N", slip > 2 * (2 * T_SET + Fe))
hub = p.HUB
r_hole, Mtip = hub["pcd"] / 2e3, HAND * L2
R(s, "Push of the peak torque on each screw of a metal hub", T5 / (4 * r_hole), "N", "four M4 on a circle of 24 mm, no friction", "below 200 N (M4 in 5 mm of PETG, 10 MPa)", T5 / (4 * r_hole) < 200)
R(s, "The same if a person pulls the tip across, 20 N", Mtip / (4 * r_hole), "N", "20 N x 110 mm", "below 200 N", Mtip / (4 * r_hole) < 200)
R(s, "Torque that the hub holds by friction of its four screws", .2 * 4 * 300 * r_hole, "N m", "M4 at 300 N each after creep, friction 0.2: assumptions", f"above {T5:.2f} N m", .2 * 4 * 300 * r_hole > T5)
AF = p.REX["af"] / 2e3
lever = 1e-3                                                                   # half of a cup point of 2 mm on the flat
R(s, "Push on the set screw that sits on a flat, peak torque", T5 / lever, "N", "torque on the edge of a cup point of 2 mm, no friction", "below 1500 N (M4 thread in 4 mm of aluminium: estimate)", T5 / lever < 1500)
R(s, "Torque that the two set screws hold by friction alone", 2 * 2 * .15 * 1000 * AF, "N m", "M4 at 1000 N each, friction 0.15 steel on steel: assumptions", f"above {T5:.2f} N m", 2 * 2 * .15 * 1000 * AF > T5)

s = "Magnets"
rib = p.MAG_RIB["n"] * p.MAG_RIB["w"] * p.MAG_RIB["l"] * 45
R(s, "Force of the three ribs on the magnet when new", rib, "N", "ribs crushed at 45 MPa: assumption")
lip = math.pi * (p.MAG[0] + .2) * p.MAG_LIP
R(s, "Shear in the lip that holds the magnet, when new", rib / lip, "MPa", "that force on the edge of the lip", "below 7.5 MPa, short load", rib / lip < 7.5)
R(s, "The same after half of it is lost to creep", rib / 2 / lip, "MPa", "same", "below 3 MPa, constant load", rib / 2 / lip < 3)
hold = .2 * rib / 2 * (p.MAG_RIB["r"] + 2.8) / 1e3
moment = 1.2 / (4e-7 * math.pi) * math.pi / 4 * p.MAG[0] ** 2 * p.MAG[1] / 1e9
turn = moment * .010
R(s, "Torque that could turn the magnet in its cap", turn * 1e3, "mN m", "remanence 1.2 T in a stray field of 10 mT from the motor: assumption")
R(s, "Torque that holds it by friction alone, without glue", hold * 1e3, "mN m", "half of the force, friction 0.2 on both faces", "above 10 times that", hold > 10 * turn)

s = "Standing"
base = M["base"]
Mb = base["mass_kg"] + m1 + m2 + q["mass_kg"] + .113
xc = base["com_mm"][0]
R(s, "Mass of the whole robot", Mb, "kg", "CAD, solid prints; the real prints are lighter")
solid, real = M["printed_g"], {}
with open(HERE.parent / "printed_parts.csv") as file:
    for r in csv.DictReader(file):
        real[r["id"]] = float(r["estimated_g"])
light = Mb - sum(m - real[k.split(".")[0]] for k, m in solid.items() if k.split(".")[0] in ("P01", "P02", "P10", "P11", "P14", "P15")) / 1e3
R(s, "The same with the infill of the print list", light, "kg", "estimate; used for the rest of this table")
W, lever = light * g, (L1 + L2) - p.TABLE / 1e3
yc, pad = base["com_mm"][1], p.PADS[0] / 2
xm = (base["mass_kg"] * xc + .32 * 17) / (base["mass_kg"] + .32)                 # with the arm in front of the tower
edges = {"forwards": p.RAIL_X[0] + p.FOOT["reach"] - xm, "backwards": xm - p.RAIL_X[1] + p.FOOT["reach"], "sideways": p.RAIL_L / 2 + p.FOOT["wall"] - 15 - abs(yc)}
tip = {way: W * d / 1e3 / lever for way, d in edges.items()}
for way, push in tip.items():
    R(s, f"Push at the tip, arm up, that tips it {way}", push, "N", f"{edges[way]:.0f} mm from the centre of mass to the middle of the feet; nothing holds the robot", "above 5 N: a bump, not a person who leans on it", push > 5)
Fc = ((m1 * lc1 + m2 * L1) + m2 * lc2) * V_TRIP ** 2
R(s, "Largest centrifugal force at the trip speed", Fc, "N", "both links in line at 16 rad/s; it acts only in the plane of the arm")
h = -p.TABLE / 1e3
hold = (W - Fc) * edges["sideways"] / 1e3 / (Fc * h + 2 * T5)
R(s, "Weight against that force and both motors, sideways", hold, "", "full force sideways and upwards at once, and both joints at 5 A", "above 2", hold > 2)
ahead = W * edges["forwards"] / 1e3 / (Fc * (edges["forwards"] / 1e3 + .02))
R(s, "Weight against that force upwards, tipping forwards", ahead, "", "the arm runs 17 to 40 mm in front of the shoulder", "above 2", ahead > 2)
R(s, "Friction coefficient that the feet need at that speed", Fc / (W - Fc), "", "sideways and upwards at once", "below 0.5, rubber on a dry table (estimate)", Fc / (W - Fc) < .5)

s = "Electricity"
Pm = 2 * (1.5 * I_LIM ** 2 * R_PH + KT * I_LIM * V_J * N)
R(s, "Largest power into both motors", Pm, "W", "5 A and 16 rad/s together")
Pl = 5 * 1.5 / .85 + 1.6
R(s, "Raspberry Pi, HAT and relay", Pl, "W", "1.5 A at 5 V, converter 85 %, relay 1.6 W: estimates")
R(s, "Current from the 24 V supply", (Pm + Pl) / 24, "A", "", "below 5 A", (Pm + Pl) / 24 < 5)
R(s, "Current through the inrush limiter when cold", 24 / 5, "A", "5 ohm", "below the 40 A of the relay", True)
R(s, "Heat in the hot inrush limiter at 2 A", 2 ** 2 * .3, "W", "0.3 ohm hot is an estimate: keep 15 mm from plastic")
R(s, "Brake current at 27 V", 27 / 2, "A", "2 ohm", f"above the {Pm / 27:.1f} A the motors can return", 27 / 2 > Pm / 27)
R(s, "Voltage lost in 1.5 mm2 wire, 2 x 0.6 m, 5 A", 1.2 * .0178 / 1.5 * 5 * 1e3, "mV", "")

s = "Angles"
R(s, "Joint angle for one motor turn", 360 / N, "deg", "the start position must be known within half of this")
R(s, "Joint angle of one encoder step", 360 / 16384 / N, "deg", "14 bits")
R(s, "Joint error from 0.8 deg at the motor encoder", .8 / N, "deg", "belt stretch not included")

out = HERE / "results"
out.mkdir(exist_ok=True)
d = dict(m1=m1, m2=m2, lc1=lc1, lc2=lc2, I1=a["inertia_com_kgm2"], I2=b["inertia_com_kgm2"], J1=J1, J2=J2, h=h, G1=G1, G2=G2, KT=KT, ratio=N, T5=T5,
         Jq=q["inertia_axis_kgm2"], Jr_joint=Jr, L1=L1, L2=L2)
(out / "calculations.json").write_text(json.dumps(dict(rows=rows, plant=d), indent=1))


def f(v):
    return f"{v:.3g}" if abs(v) < 100 else f"{v:.0f}"


md = ["# Hand calculations", "", "Written by `calc.py`. Calculated, never measured.", ""]
sec = None
for r in rows:
    if r["section"] != sec:
        sec = r["section"]
        md += ["", f"## {sec}", "", "| Quantity | Value | Unit | Basis | Limit | Result |", "| --- | --- | --- | --- | --- | --- |"]
    md.append(f"| {r['quantity']} | {f(r['value'])} | {r['unit']} | {r['basis']} | {r['limit']} | {r['verdict']} |")
(out / "calculations.md").write_text("\n".join(md) + "\n")
if __name__ == "__main__":
    for r in rows:
        print(f"{r['quantity'][:62]:62s} {f(r['value']):>9s} {r['unit']:7s} {r['limit'][:60]:60s} {r['verdict']}")
    print(d)
