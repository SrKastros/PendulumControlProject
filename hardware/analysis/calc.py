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
from plant import BELTS, plant  # noqa: E402

M = json.loads((HERE / "mass_properties.json").read_text())
model = plant()
g = model["gravity"]
rows = []


def R(section, quantity, value, unit, basis, limit="", ok=None):
    rows.append(dict(section=section, quantity=quantity, value=value, unit=unit, basis=basis, limit=limit,
                     verdict={None: "", True: "ok", False: "NOT OK"}[None if ok is None else bool(ok)]))
    return value


motor = model["motor"]
KV, KT, R_PH = motor["kv"], motor["torque_constant"], motor["phase_resistance"]
N, L1, L2 = p.RATIO, p.L1 / 1e3, p.L2 / 1e3
I_LIM, V_J, V_TRIP = motor["current_limit"], model["velocity_limit"], model["velocity_limit"]
ETA, T_SET, T_ELBOW, HAND = BELTS, 10.0, 15.0, 20.0
r32, r60, r120 = (p.pitch_d(n) / 2e3 for n in (32, 60, 120))
F_BELT = 25 * 4.44822 * 6 / 25.4
a, q, b = M["link1"], M["inner"], M["link2"]
m1, m2 = a["mass_kg"], b["mass_kg"]
lc1, lc2 = -a["com_mm"][2] / 1e3, -(b["com_mm"][2] + p.L1) / 1e3
Jr = M["rotor1"]["inertia_com_kgm2"] * N ** 2
J1 = a["inertia_axis_kgm2"] + m2 * L1 ** 2 + Jr
J2 = b["inertia_axis_kgm2"] + model["lower"]["drive_inertia"]
h = m2 * L1 * lc2
G1, G2 = (m1 * lc1 + m2 * L1) * g, m2 * lc2 * g

s = "Mass and gravity"
R(s, "Link 1 with its hollow shaft", m1 * 1e3, "g", "CAD, printed solid")
R(s, "Link 2 with its pulley and bearings", m2 * 1e3, "g", "CAD, printed solid")
R(s, "Gravity torque of link 1, horizontal", G1, "N m", "(m1 lc1 + m2 L1) g")
R(s, "Gravity torque of link 2, horizontal", G2, "N m", "m2 lc2 g")
R(s, "J1 at the shoulder, with rotor", J1, "kg m2", "J + m2 L1^2 + ratio^2 Jr")
R(s, "J2, link 2 with shaft, pulleys and rotor", J2, "kg m2", "same")
R(s, "Coupling m2 L1 lc2", h, "kg m2", "")

s = "Motors and belts"
T5 = KT * I_LIM * N * ETA
R(s, "Torque constant", KT, "N m/A", "8.27 / KV, KV of the listing: measure it")
R(s, "Joint torque at 5 A", T5, "N m", "ratio 3.75, 95 % belts", f"at least 1.5 x {G1:.3f}", T5 > 1.5 * G1)
R(s, "Current that holds link 1 horizontal", G1 / (KT * N * ETA), "A", "")
R(s, "Copper loss of one motor at 5 A", 1.5 * I_LIM ** 2 * R_PH, "W", "0.145 ohm per phase is an estimate")
R(s, "Copper loss holding link 1 horizontal", 1.5 * (G1 / (KT * N * ETA)) ** 2 * R_PH, "W", "same")
R(s, "Motor speed at the joint speed limit", V_J * N * 60 / (2 * math.pi), "rpm", "16 rad/s at the joint, the speed trip")
emf = V_J * N * 60 / (2 * math.pi) / KV
R(s, "Back EMF at that speed", emf, "V", "", "below 21 V", emf < 21)
Fe = KT * I_LIM / r32
R(s, "Working pull of a motor belt at 5 A", Fe, "N", "motor torque / 10.19 mm", f"below {F_BELT:.1f} N", Fe < F_BELT)
Fe2 = KT * I_LIM * N / r60
R(s, "Working pull of the elbow belt at 5 A", Fe2, "N", "joint torque / 19.10 mm", f"below {F_BELT:.1f} N", Fe2 < F_BELT)
R(s, "Tension to set in each span, motor belts", T_SET, "N", "more than half of the working pull", f"at least {Fe / 2:.1f} N", T_SET >= Fe / 2)
R(s, "Tension to set in each span, elbow belt", T_ELBOW, "N", "same", f"at least {Fe2 / 2:.1f} N", T_ELBOW >= Fe2 / 2)
ang = 2 * math.asin((r120 - r32) / (p.C_MOTOR / 1e3))
teeth = p.N_MOTOR * (math.pi - ang) / (2 * math.pi)
R(s, "Teeth in mesh on the 32-tooth pulley", teeth, "-", "geometry", "at least 6", teeth >= 6)
span = math.sqrt((p.C_MOTOR / 1e3) ** 2 - (r120 - r32) ** 2)
R(s, "Tap frequency of the free span, motor belts", math.sqrt(T_SET / .008) / (2 * span), "Hz", "8 g/m of belt is an estimate: weigh it")
turn = math.asin((p.pitch_d(60) / 2 + p.IDLER["d"] / 2 + p.IDLER["back"]) / math.hypot(p.idler_place(), p.L1 / 2)) - math.atan2(p.idler_place(), p.L1 / 2)
take = [2 * (p.belt_bend(y, p.pitch_d(60) / 2, p.IDLER["d"] / 2 + p.IDLER["back"], p.L1 / 2) - p.L1 / 2) for y in (p.IDLER["y1"], p.IDLER["y0"])]
slack = p.BELT_ELBOW - 2 * p.L1 - math.pi * p.pitch_d(60)
R(s, "Slack that the belt has without the idler", slack, "mm", "nominal pitch length", f"between {take[0]:.2f} and {take[1]:.2f} mm, the travel of the idler", take[0] < slack < take[1])
for stop, margin in zip(("outward", "inward"), (slack - take[0], take[1] - slack), strict=True):
    R(s, f"Remaining belt length adjustment, {stop}", margin, "mm",
      "geometric only, excludes belt tolerances, preload and elastic stretch", "positive", margin > 0)
R(s, "Force of the idler on the belt at that tension", 2 * T_ELBOW * math.sin(turn), "N", f"belt bent by {2 * math.degrees(turn):.0f} deg; pull the idler with a luggage scale")
R(s, "Tap frequency of the free span, elbow belt", math.sqrt(T_ELBOW / .008) / (2 * L1), "Hz", "same")

s = "Speed and energy"
E_fall = 2 * (G1 + G2)
w_fall = math.sqrt(2 * E_fall / (J1 + J2 + 2 * h))
R(s, "Energy of a fall from upright", E_fall, "J", "no friction")
R(s, "Equivalent speed at the bottom", w_fall, "rad/s", "links constrained in line at equal speed, not a bound for independent links")
E_trip = (J1 + J2 + 2 * h) * V_TRIP ** 2 / 2
R(s, "Energy at the speed trip", E_trip, "J", "16 rad/s, both links in line")
R(s, "Speed of the tip at the trip", V_TRIP * (L1 + L2), "m/s", "arm straight")
C = 824e-6
R(s, "Bus voltage if the capacitors took that energy", math.sqrt(24 ** 2 + 2 * E_trip / C), "V", "824 uF from the maker's schematic of the board", "why the brake resistor is needed")

s = "Printed shafts"
E_P, G_P = 1600.0, 1600.0 / 2 / 1.38                                          # MPa, printed PETG


def tube(d, d0=0.0):
    """Section modulus in mm3 of a round shaft with a hole."""
    return math.pi / 32 * (d ** 4 - d0 ** 4) / d


Mh, Q, B = HAND * L2 * 1e3, p.INNER, p.EB
R(s, "A printed 8 mm elbow shaft in place of the steel one", Mh / tube(8), "MPa", "20 N sideways at the tip, 110 mm: the reason why these shafts are thicker", "7.5 MPa across the layers: it breaks")
R(s, "Diameter that a solid shaft standing on the printer needs", (32 * Mh / math.pi / 7.5) ** (1 / 3), "mm", "same load at 7.5 MPa")
R(s, "Elbow post of 25 mm, same load", Mh / tube(25, 9.4), "MPa", "with the pocket of its nut; the steel screw is not counted", "below 7.5 MPa", Mh / tube(25, 9.4) < 7.5)
R(s, "Hollow shaft of 35 mm at its front bearing", HAND * (L1 + L2) * 1e3 / tube(35, p.QUILL_BORE), "MPa", "20 N sideways, 250 mm", "below 7.5 MPa", HAND * (L1 + L2) * 1e3 / tube(35, p.QUILL_BORE) < 7.5)
rear, front = p.B_REAR + 2.0, p.B_LID + 2.0                                   # middle of both bearings of the inner shaft
Fi = 2 * T_ELBOW * (p.X_ELBOW - rear) / (front - rear)                         # the elbow belt pulls almost over the front bearing
Mi = Fi * (front - p.X_ELBOW)                                                  # largest moment, in the plane of that belt
hexa = .1203 * Q["hex"] ** 3 - 5.4 ** 4 * math.pi / 32 / Q["hex"]
R(s, "Inner shaft at the root of its hexagon, elbow belt", Mi / hexa, "MPa", f"30 N, {front - p.X_ELBOW:.1f} mm beside the front bearing, without the help of the screw", "below 3 MPa, constant", Mi / hexa < 3)
over1, over2 = p.BELT_X[1] - (p.B_MID + 2.5), p.BELT_X[2] - rear
R(s, "Belt of motor 1 from the middle of the central bearing", over1, "mm", "position in the 3D model", "below 4 mm", abs(over1) < 4)
R(s, "Belt of motor 2 from the middle of the rear bearing", over2, "mm", "position in the 3D model", "below 4 mm", abs(over2) < 4)
R(s, "Elbow belt from the middle of the bearing in the lid", front - p.X_ELBOW, "mm", "position in the 3D model", "below 4 mm", abs(front - p.X_ELBOW) < 4)
shaft_stress = 2 * T_SET * abs(over1) / tube(35, p.QUILL_BORE)
R(s, "Hollow shaft at its central bearing, belt of motor 1", shaft_stress, "MPa", "20 N, constant", "below 3 MPa, constant", shaft_stress < 3)
tau = T5 * 1e3 / 2 / tube(Q["body"], 5.4)
R(s, "Shear in the inner shaft at 5 A", tau, "MPa", f"0.41 N m, body of {Q['body']:.1f} mm", "below 1.7 MPa, constant (3 MPa / 1.73)", tau < 1.73)
kt = G_P * tube(Q["body"], 5.4) * Q["body"] / (Q["step"] - p.BELT_X[2]) / 1e3   # N m/rad: G Ip / L, Ip = W d
R(s, "Twist of the inner shaft at 5 A", math.degrees(T5 / kt), "deg", f"{kt:.0f} N m/rad over {Q['step'] - p.BELT_X[2]:.0f} mm; the encoder does not see it")
R(s, "The same while link 2 is held horizontal", math.degrees(G2 / kt), "deg", "its weight only")
Je = b["inertia_axis_kgm2"]
R(s, "Twisting frequency of link 2 on that shaft", math.sqrt(kt / Je) / 2 / math.pi, "Hz", "shaft alone; the elbow belt lowers it", "above 20 Hz, about ten times the bandwidth of the loops (estimate)", math.sqrt(kt / Je) / 2 / math.pi > 20)
EI = E_P * tube(15, 5.4) * 7.5
a_, b_ = p.X_ELBOW - rear, front - p.X_ELBOW
bend = 2 * T_ELBOW * a_ ** 2 * b_ ** 2 / 3 / EI / (a_ + b_)
R(s, "Front pulley gives way to the belt by", bend, "mm", "bending of the inner shaft between its bearings, taken as 15 mm thick all along", "below 0.1 mm", bend < .1)
corner = Q["hex"] / math.sqrt(3)
press = T5 * 1e3 / (6 * (corner * .5) * .75 * corner * (Q["end"] - Q["step"]) / 2)
R(s, "Pressure on the six sides of the hexagon at 5 A", press, "MPa", "torque on the outer half of each side", "below 6 MPa, constant", press < 6)

s = "Bearings and free rotation"
Fb = Mh / (B[1] - B[0])
R(s, "Force on each elbow bearing, 20 N sideways at the tip", Fb, "N", f"bearings {B[1] - B[0]:.1f} mm apart", "below 420 N (6705, half of its static rating of 841 N)", Fb < 420)
Fq = HAND * (L1 + L2) * 1e3 / (p.B_FRONT - p.B_MID)
R(s, "Force on each shoulder bearing in that case", Fq, "N", f"6707 bearings {p.B_FRONT - p.B_MID:.1f} mm apart", "below 815 N (6707, half of its static rating of 1630 N)", Fq < 815)
R(s, "Force on the front bearing of the inner shaft", Fi, "N", "elbow belt, constant", "below 290 N (6702, half of its static rating of 583 N)", Fi < 290)


def drag(load, d, D):
    """Friction of a dry-shielded ball bearing in N mm: 0.002 x load x mean diameter / 2, doubled for seals, grease and printed seats."""
    return 2 * .002 * load * (d + D) / 4


ring = math.pi * .25                                                            # N per mm of diameter: 0.25 N on each mm of an O-ring of 1 mm pressed by 15 to 20 %, assumption
d1 = drag(2 * T_SET, 35, 44) * 2 + drag(35 * ring, 35, 44) * 2
d2 = drag(2 * T_ELBOW, 25, 32) + drag(25 * ring, 25, 32) * 2 + drag(Fi + 2 * T_SET, 15, 21) * 2 + drag(15 * ring, 15, 21) * 2
R(s, "Friction of the shoulder bearings", d1, "N mm", "belt pull and O-ring; coefficient 0.002, doubled: estimates", f"below 5 % of the {T5 * 1e3:.0f} N mm of the motor", d1 < T5 * 50)
R(s, "Friction of the elbow and of the inner shaft", d2, "N mm", "same", f"below 5 % of the {T5 * 1e3:.0f} N mm of the motor; the weight of link 2 gives {G2 * 1e3:.1f}", d2 < T5 * 50)

s = "What keeps the shafts in"
sh = math.pi * p.B6705[0] * (p.X_L2[1] - 2.7 - p.POST["top"])
R(s, "Hub cap of the elbow if link 2 is pulled off with 100 N", 100 / sh, "MPa", "shear round the cap where the bearing presses on it", "below 7.5 MPa", 100 / sh < 7.5)
PULL_OFF = 100.0                                                                # N, somebody pulls an arm out or leans on it: assumption
ring1, ring2 = math.pi / 4 * (p.STOP1["d"] ** 2 - 35 ** 2), math.pi / 4 * (p.STOP2["d"] ** 2 - 15 ** 2)
R(s, "Stop ring of the hollow shaft if link 1 is pulled off with 100 N", PULL_OFF / ring1, "MPa", "ring of 1.25 mm that touches the inner ring", "below 15 MPa", PULL_OFF / ring1 < 15)
R(s, "Pull on each of its four M3 inserts", PULL_OFF / 4, "N", "same", "below 250 N", PULL_OFF / 4 < 250)
R(s, "Stop cap of the inner shaft if it is pulled forwards with 100 N", PULL_OFF / ring2, "MPa", "ring of 0.8 mm that touches the inner ring; a steel washer of 15 mm backs it", "below 15 MPa", PULL_OFF / ring2 < 15)
R(s, "Shear in that cap round the washer", PULL_OFF / (math.pi * 15 * p.STOP2["t"]), "MPa", "same", "below 7.5 MPa", PULL_OFF / (math.pi * 15 * p.STOP2["t"]) < 7.5)
R(s, "Pull on each M3 of the bearing keeper, inner shaft pushed backwards with 100 N", PULL_OFF / 3, "N", "three screws", "below 250 N", PULL_OFF / 3 < 250)
collar = math.pi / 4 * ((p.B6702[1] - .1) ** 2 - p.KEEP["bore"] ** 2)
R(s, "Pressure on the collar of the keeper in that case", PULL_OFF / collar, "MPa", "collar of 1 mm on the outer ring", "below 15 MPa", PULL_OFF / collar < 15)
clamp = 300.0
end = .866 * Q["hex"] ** 2 - math.pi / 4 * 5.4 ** 2
R(s, "Pressure of the M5 on the end of the hexagon", clamp / end, "MPa", "300 N, about 0.3 N m with a short key", "below 6 MPa, constant", clamp / end < 6)
seat = math.pi / 4 * (p.WASHER5S[0] ** 2 - 5.5 ** 2)
R(s, "Pressure of the washer under its head", clamp / seat, "MPa", "washer of 10 mm on the front pulley", "below 6 MPa, constant", clamp / seat < 6)
R(s, "Torque that this screw holds by friction, before the hexagon works", .2 * clamp * 4.2e-3, "N m", "friction 0.2 at 4.2 mm: assumption", f"above the {G2:.3f} N m that link 2 needs", .2 * clamp * 4.2e-3 > G2)
preload = clamp / (math.pi / 4 * (24.6 ** 2 - 9.4 ** 2))
R(s, "Preload in the elbow post", preload, "MPa", "same 300 N", "below 6 MPa, constant", preload < 6)
def steel(m, d): return 32 * m / (math.pi * d ** 3) / 1e6
motor_stress = steel(2 * T_SET * (p.MOTOR["face"] + 10.7 - 16) / 1e3, p.MOTOR["shaft"] / 1e3)
R(s, "Motor shaft, belt pull", motor_stress, "MPa", "20 N, 16 mm in front of the assumed bearing", "below 200 MPa", motor_stress < 200)

s = "Screws and inserts"
pull = HAND * (L1 + L2) / 0.024 / 2
R(s, "Pull on each upper insert of the hollow shaft, hand case", pull, "N", "20 N x 250 mm over 24 mm, two screws", "below 250 N (M3 insert in PETG, half of 500 N: check on the coupon)", pull < 250)
Mt = HAND * (L1 + L2 - p.DECK_Z / 1e3)
R(s, "Pull on each rear screw of the tower, hand case", Mt / .058 / 2, "N", "20 N forward, 410 mm above the deck", "below 400 N (M4 insert)", Mt / .058 / 2 < 400)
slip = 0.2 * 2 * 700
R(s, "Force that holds a cradle before it slides", slip, "N", "2 x M4 at 700 N, friction 0.2", f"above 2 x {2 * T_SET + Fe:.0f} N", slip > 2 * (2 * T_SET + Fe))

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

s = "Encoder boards"
e, k = p.AS5048, p.ENC_PIN
FEET, SPAN = 5.6, 24.8                              # middle of a foot, distance of the two screws of the clip
arm, inertia = SPAN / 2 - FEET, 10.4 * k["plate"] ** 3 / 12
soft = arm**2 * (3 * SPAN - 4 * arm) / (6 * 1600 * inertia)      # mm per N on each foot, bridge on two supports
press = k["squeeze"] / soft
R(s, "Clip presses the board into its pocket, each foot", press, "N", f"bridge bent by {k['squeeze']} mm, PETG with 1600 MPa", "a board weighs 0.03 N", press > 1)
R(s, "Stress in the clip, always there", press * arm / (10.4 * k["plate"] ** 2 / 6), "MPa", "the bend is given, so it falls as the plastic creeps", "below 15 MPa once, then it relaxes", press * arm / (10.4 * k["plate"] ** 2 / 6) < 15)
spread = math.sqrt(.16**2 + .1**2 + .1**2) / 3      # one sigma: board thickness +-10 %, depth of the pocket and length of the foot +-0.1 mm
loose = .5 * math.erfc(k["squeeze"] / spread / math.sqrt(2)) * 100
R(s, "Clips that would leave play towards the magnet", loose, "%", "board +-0.16 mm, two prints +-0.1 mm, assumed as 3 sigma", "below 1 %", loose < 1)
R(s, "Play of the board sideways in its pocket", .1, "mm", "drawn, each way; the print adds or takes about 0.1", "chip to magnet within 0.25 mm")
R(s, "Turn of the board that this allows", math.degrees(2 * .1 / 9.6), "deg", "flat sides 9.6 mm long; a fixed turn is part of the zero that is set")
R(s, "Play of a pin in a hole of the board", (e["hole_d"] - k["d"]) / 2, "mm", "a second stop: the pins pass through both holes into the cradle", "more than the pocket", e["hole_d"] - k["d"] > .2)
R(s, "Room for the wires below the board", (11 - e["down"]) * 9, "mm2", "9 mm wide, from the bottom of the board to the cradle; five wires of 1.1 mm need 6 mm2", "above 12 mm2", (11 - e["down"]) * 9 > 12)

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
shoulder_height = -p.TABLE / 1e3
hold = (W - Fc) * edges["sideways"] / 1e3 / (Fc * shoulder_height + 2 * T5)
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
R(s, "Current through the inrush limiter when cold", 24 / 5, "A", "5 ohm, initially discharged bus", "relay make rating for capacitive load unknown")
R(s, "Heat in the hot inrush limiter at 2 A", 2 ** 2 * .3, "W", "0.3 ohm hot is an estimate: keep 15 mm from plastic")
lost = .12 * (Pm + Pl) + 1.2 + 3 + .15 * 5 * 1.5 / .85
skin = 2 * .214 ** 2 + 4 * .214 * p.BASE_H / 1e3
R(s, "Air in the base above the room, both motors always at full power", lost / (4 * skin), "K", f"{lost:.0f} W lost in supply, drive, limiter and converter through {skin:.2f} m2 of plastic at 4 W/m2K: estimates; the vents help and are not counted", "below 25 K: the supply may run up to 70 C, with less power", lost / (4 * skin) < 25)
R(s, "Brake current at 27 V", 27 / 2, "A", "2 ohm, fully on")
R(s, "Brake pulse power at 27 V", 27 ** 2 / 2, "W", "2 ohm, fully on", "50 W nominal, pulse duration and cooling unknown")
with open(HERE.parent / "electrical/cables.csv") as file:
    lengths = {r["id"]: int(r["cut_mm"]) / 1000 for r in csv.DictReader(file)}
for branch, length, area, current in (
        ("W5 + W6 + W7a + W7b + W8", sum(lengths[k] for k in ("W5", "W6", "W7a", "W7b", "W8")), 1.5, 5.0),
        ("W12 supply and return", 2 * lengths["W12"], 0.75, 1.5)):
    resistance = length * .0178 / area
    R(s, f"Voltage lost in {branch}", resistance * current * 1e3, "mV",
      f"{length:.2f} m, {current:g} A, {area:g} mm2, copper only at 0.0178 ohm mm2/m, excludes contacts")
    R(s, f"Wire heating in {branch}", resistance * current ** 2, "W", "same current assumption")

s = "Angles"
R(s, "Joint angle for one motor turn", 360 / N, "deg", "for one known motor revolution, zero is ambiguous after multiple turns")
R(s, "Joint angle of one encoder step", 360 / 16384 / N, "deg", "14 bits")
R(s, "Joint error from 0.8 deg at the motor encoder", .8 / N, "deg", "belt stretch not included")

out = HERE / "results"
out.mkdir(exist_ok=True)
d = dict(m1=m1, m2=m2, lc1=lc1, lc2=lc2, I1=a["inertia_com_kgm2"], I2=b["inertia_com_kgm2"], J1=J1, J2=J2, h=h, G1=G1, G2=G2, KT=KT, ratio=N, T5=T5,
         Jq=q["inertia_axis_kgm2"], Jr_joint=Jr, L1=L1, L2=L2)
(out / "calculations.json").write_text(json.dumps(dict(rows=rows, plant=d), indent=1))


def f(v):
    return f"{v:.3g}" if abs(v) < 100 else f"{v:.1f}".removesuffix(".0")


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
    if any(r["verdict"] == "NOT OK" for r in rows):
        raise SystemExit("One or more calculated design limits exceeded")
