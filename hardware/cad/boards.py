"""Bought electronic parts as bodies with their own colours: a list of (shape, colour) in the frame of the part.

Where a maker's or a library's STEP file exists, it is used (credits: vendor/README.md). Where none was found, the part is built here
from the dimensions of the named source. Every figure that still has to be measured is in docs/assumptions.md.
"""
import gzip
import math
import tempfile
from functools import lru_cache
from pathlib import Path

from build123d import Axis, Box, Compound, Cylinder, FontStyle, Plane, Pos, RectangleRounded, RegularPolygon, Rot, Text, extrude, fillet, import_step

import params as p

VENDOR = Path(__file__).resolve().parent / "vendor"
GREEN, BLACK, DARK, TIN, STEEL, GOLD = "#1f6b3a", "#17181b", "#2a2c30", "#c3c7cc", "#8d949b", "#c9a227"
BLUE, WHITE, BRASS, CREAM = "#1d4f91", "#e8e8e6", "#c79a3a", "#d9d4c3"


@lru_cache(None)
def vendor(name):
    """A maker's or library's STEP file from vendor/."""
    with tempfile.NamedTemporaryFile(suffix=".step") as f:
        f.write(gzip.decompress((VENDOR / f"{name}.step.gz").read_bytes()))
        f.flush()
        return import_step(f.name)


def whole(name):
    return Compound(children=list(vendor(name).solids()))


def centred(shape, x, y):
    """Moved so that the middle of its outline lies at x, y; the height stays."""
    c = shape.bounding_box().center()
    return Pos(x - c.X, y - c.Y, 0) * shape


def box(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def rod(d, z0, z1, x=0.0, y=0.0):
    return Pos(x, y, (z0 + z1) / 2) * Cylinder(d / 2, z1 - z0)


def board(w, d, t, r, holes, hole_d):
    s = Pos(w / 2, d / 2, 0) * extrude(RectangleRounded(w, d, r), t)
    for x, y in holes:
        s -= rod(hole_d, -1, t + 1, x, y)
    return s


# --- Raspberry Pi 3 Model B ------------------------------------------------------------------------------------------
PI_T = 1.4
PI_HOLES = [(3.5, 3.5), (61.5, 3.5), (3.5, 52.5), (61.5, 52.5)]
# Middle of each socket along its edge, and height above the board. Heights: Raspberry Pi's mechanical drawing of the Pi 3 Model B.
# Positions: NopSCADlib, checked against the 85 x 56 mm board and its 58 x 49 mm holes.
PI_USB, PI_LAN, PI_HDMI, PI_POWER, PI_AUDIO, PI_HEADER = (29.0, 47.0), 10.25, 32.0, 10.6, 53.5, (32.5, 52.5)


def raspberry_pi_3():
    """Corner of the board at the origin, sockets for USB and LAN at x = 85, header at y = 52.5, underside at z = 0."""
    lan, usb, audio, csi, csi2, dsi, dsi2, card = vendor("raspberry_pi_sockets").solids()       # drawn on a Pi 4B, top of its board at z = 0
    up = Pos(0, 0, PI_T)
    out = [(board(85, 56, PI_T, 3, PI_HOLES, 2.75), GREEN)]
    out += [(up * Pos(0, y - 9.0, 0) * usb, TIN) for y in PI_USB]
    out += [(up * Pos(0, PI_LAN - 45.75, 0) * lan, TIN), (up * Pos(PI_AUDIO - 54.0, 0, 0) * audio, BLACK)]
    out += [(up * Pos(-1.5, 0, 0) * csi, CREAM), (up * Pos(-1.5, 0, 0) * csi2, BLACK), (up * dsi, CREAM), (up * dsi2, BLACK), (Pos(0, 0, PI_T - 1.4) * card, TIN)]
    out += [(up * Pos(PI_HDMI, 4.4, 1.9) * Rot(0, 0, 0) * whole("hdmi_a"), TIN), (up * Pos(PI_POWER, 2.4, .24) * Rot(0, 0, 180) * whole("usb_micro_b"), TIN)]
    out.append((up * centred(Rot(0, 0, 90) * whole("pin_header_2x20"), *PI_HEADER), DARK))
    out += [(up * box(20.0, 34.0, 24.4, 38.4, 0, 1.0), BLACK), (up * box(55.5, 64.5, 29.2, 38.2, 0, .8), BLACK)]
    return out


# --- Waveshare RS485 CAN HAT ---------------------------------------------------------------------------------------------
HAT_T = 1.6


def can_hat():
    """65 x 30 mm board of the HAT standard: corner at the origin, its header over that of the Pi at y = 26.5, underside at z = 0.

    Outline, holes and header are standard. The places of the chips and of the two terminals are not: they are drawn as an example."""
    holes = [(3.5, 3.5), (61.5, 3.5), (3.5, 26.5), (61.5, 26.5)]
    out = [(board(65, 30, HAT_T, 3, holes, 2.75), BLUE)]
    out.append((centred(Rot(180, 0, 0) * Rot(0, 0, 90) * whole("pin_socket_2x20"), 32.5, 26.5), BLACK))
    out += [(Pos(4.4, 9.0 + 9.0 * k, HAT_T) * Rot(0, 0, -90) * Pos(-1.9, 0, 0) * whole("terminal_block_2"), "#2d7a46") for k in range(2)]
    out += [(Pos(28, 13, HAT_T) * whole("soic18"), BLACK), (Pos(16.5, 9, HAT_T) * whole("soic8"), BLACK), (Pos(16.5, 17.5, HAT_T) * whole("soic8"), BLACK)]
    out.append((Pos(38.5, 13, HAT_T) * Rot(0, 0, 90) * Pos(-2.44, 0, 0) * whole("crystal_hc49"), TIN))
    return out


def stacking_header(low):
    """Header with long pins between the two boards; its underside sits on the pins of the Pi. low: length of free pin above it."""
    body = box(0, 50.8, 0, 5.08, 0, 8.5)
    pins = [box(1.27 + 2.54 * i - .32, 1.27 + 2.54 * i + .32, 1.27 + 2.54 * j - .32, 1.27 + 2.54 * j + .32, 8.5, 8.5 + low) for i in range(20) for j in range(2)]
    return [(body, BLACK), (Compound(children=pins), BRASS)]


# --- motor drive ----------------------------------------------------------------------------------------------------------------
# Makerbase XDrive 3.6, from the size drawing in the maker's shop: outline 140.49 x 49.89 mm, twelve holes of 3.5 mm. Seen on the
# side with the screw terminals: u to the right from the DC end, v from the edge of the motor terminals to the edge of J3.
XDRIVE = (140.49, 49.89, 1.6)
XDRIVE_HOLES = [(2.59, 3.66), (137.97, 3.66), (2.59, 47.14), (137.97, 47.14)]
XDRIVE_INNER = [(u, v) for u in (12.57, 55.09, 93.55, 133.53) for v in (5.13, 28.83)]
XDRIVE_OUT, XDRIVE_TERMINAL = 6.2, 22.0                                         # terminals: how far they stand out of the board, height
XDRIVE_PORTS = dict(M1=35.0, AUX=72.6, M0=114.0, DC_plus=13.6, DC_minus=24.0)   # middle of each terminal along its edge
XDRIVE_J3 = lambda pin: 12.6 + 2.54 * (pin - 1)                                 # noqa: E731


def xdrive():
    """Underside of the board at z = 0, terminals up, capacitors down.

    Outline and holes are the maker's. The places of terminals, sockets and capacitors are scaled from the maker's photos,
    good to about 1 mm. All heights are estimates: 22 mm for the terminals, 10.8 mm for the capacitors, 8.5 mm for the sockets."""
    a, b, t = XDRIVE
    plate = box(0, a, 0, b, 0, t)
    for u, v in XDRIVE_HOLES + XDRIVE_INNER:
        plate -= rod(3.5, -1, t + 1, u, v)
    out, h = XDRIVE_OUT, XDRIVE_TERMINAL
    green, screws = [], []
    for name, n in (("M1", 3), ("AUX", 2), ("M0", 3)):
        c, w = XDRIVE_PORTS[name], 26.0 if n == 3 else 17.0
        green.append(box(c - w / 2, c + w / 2, -out, 7, t, t + 14) + box(c - w / 2, c + w / 2, -out + 3, 7, t + 14, t + h))
        for k in range(n):
            x = c + 9.3 * (k - (n - 1) / 2)
            green[-1] -= box(x - 3, x + 3, -out - 1, -out + 6, t + 4, t + 11)
            screws.append(rod(5, t + h - 1, t + h + .1, x, 1.5))
    c = (XDRIVE_PORTS["DC_plus"] + XDRIVE_PORTS["DC_minus"]) / 2
    green.append(box(-out, 7, c - 8.5, c + 8.5, t, t + 14) + box(-out + 3, 7, c - 8.5, c + 8.5, t + 14, t + h))
    for v in (XDRIVE_PORTS["DC_plus"], XDRIVE_PORTS["DC_minus"]):
        green[-1] -= box(-out - 1, -out + 6, v - 3, v + 3, t + 4, t + 11)
        screws.append(rod(5, t + h - 1, t + h + .1, 1.5, v))
    sockets = [box(u, u + 2.54 * n, 47.2, 49.8, t, t + 8.5) for u, n in ((XDRIVE_J3(1) - 1.27, 20), (91.5, 12))]
    chips = [box(u, u + 14, 33, 41, t, t + 1.2) for u in (26, 108)] + [box(68, 78, 36, 46, t, t + 1.4)]
    chips += [box(u, u + 6, v, v + 5, t, t + 1.1) for u in (13, 20, 30, 37, 47, 54, 73, 82, 92, 99, 109, 116, 126, 133) for v in (10.5, 15.8)]
    caps = [rod(10, -10.8, -.2, u, 18.5) for u in (20.5, 38.2, 55.5, 71, 82, 101, 118, 134.5)]
    usb = box(-1, 5, 33.4, 41.3, -2.8, 0)
    return [(plate, "#20242a"), (Compound(children=green), "#3f9e4d"), (Compound(children=[*screws, usb]), TIN), (Compound(children=[*sockets, *chips]), BLACK), (Compound(children=caps), "#c9ccd0")]


# --- supply: Mean Well GST120A24-P1M ---------------------------------------------------------------------------------------------------
def supply():
    """167 x 67 x 35 mm, mains socket IEC 60320 C14 on the end at x = 0, lead and lamp at the other end (maker's data sheet).

    No STEP file by the maker was found. The size is the data sheet's; the socket follows its standard and sits in the middle of the end."""
    a, b, c = p.PSU
    y, z = b / 2, c / 2
    case = fillet(box(0, a, 0, b, 0, c).edges(), 3)
    case -= extrude(Plane(origin=(-.01, y, z), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * RectangleRounded(24.8, 16.6, 2.5), 16)
    case -= box(-1, a + 1, -1, .5, z - .4, z + .4) + box(-1, a + 1, b - .5, b + 1, z - .4, z + .4)              # seam between the two shells
    core = extrude(Plane(origin=(1.5, y, z), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * RectangleRounded(23.6, 15.4, 2.3), 14)
    pins = Compound(children=[box(1.5 - 1.5, 12, y + dy - 1, y + dy + 1, z + dz - 2, z + dz + 2) for dy, dz in ((-7, -2), (0, 2), (7, -2))])
    core -= extrude(Plane(origin=(1.4, y, z), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * RectangleRounded(21.4, 13.2, 2), 12.6)
    relief = Pos(a + 6, y, z) * Rot(0, 90, 0) * Cylinder(5, 12)
    label = box(30, 125, 11, 56, c - .05, c + .1)
    text = Pos(77, 40, c + .1) * extrude(Text("MEAN WELL", 9, font_style=FontStyle.BOLD), .1) + Pos(77, 24, c + .1) * extrude(Text("GST120A24-P1M  24 V  5 A", 5.5), .1)
    lamp = rod(3, c - .5, c + .3, a - 11, y)
    return [(case, BLACK), (core, DARK), (pins, TIN), (relief, BLACK), (label, "#d6d8da"), (text, BLACK), (lamp, "#35c25a")]


# --- the small ones ----------------------------------------------------------------------------------------------------------------------
def brake_resistor():
    """50 W aluminium case, holes 39.7 x 21.4 mm, along y, middle of its foot at the origin (dimensions of the usual RH50 size)."""
    foot = fillet(box(-15, 15, -25, 25, 0, 2.5).edges().filter_by(Axis.Z), 1.5)
    for x, y in RESISTOR_HOLES:
        foot -= rod(3.4, -1, 4, x, y)
    prof = Plane(origin=(0, -25, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))
    body = extrude(prof * Pos(0, 8.4) * RectangleRounded(15.2, 15.2, 3), -50) & box(-9, 9, -26, 26, 1, 16)
    for z in (4.5, 7, 9.5, 12):
        body -= box(-9, -6.9, -26, 26, z, z + 1.1) + box(6.9, 9, -26, 26, z, z + 1.1)
    ends = Compound(children=[Pos(0, s * 25.6, 8) * Rot(90, 0, 0) * Cylinder(5, 1.2) for s in (-1, 1)])
    pins = Compound(children=[Pos(0, s * 31.1, 8) * Rot(90, 0, 0) * Cylinder(1.5, 9.8) for s in (-1, 1)])
    return [(foot + body, GOLD), (ends, CREAM), (pins, TIN)]


RESISTOR_HOLES = [(-10.7, -19.85), (10.7, 19.85)]


def cut_out():
    """KSD9700: steel case 20 x 8 x 4 mm along y, leads at both ends."""
    case = fillet(box(-4, 4, -10, 10, 0, 4).edges().filter_by(Axis.Y), 1)
    ends = Compound(children=[box(-3, 3, s * 10 - .6, s * 10 + .6, .6, 3.4) for s in (-1, 1)])
    return [(case, STEEL), (ends, CREAM)]


def relay():
    """Automotive relay JD2912, 28.5 x 28.5 x 25.5 mm, lying on its side along y, with its fixing tab at y < 0 and the socket behind."""
    a, b, c = p.RELAY
    case = fillet(box(-a / 2, a / 2, 0, c, 0, b).edges().filter_by(Axis.Y), 2.5)
    tab = fillet(box(-8, 8, -16, 1, 9.7, 11.2).edges().filter_by(Axis.Z), 2) - rod(6.5, 9, 12, 0, -8)
    text = Pos(0, c / 2, b) * extrude(Text("24V 40A", 5, font_style=FontStyle.BOLD), .12)
    socket = fillet(box(-13, 13, c + .8, c + 22, 2.7, 25.7).edges().filter_by(Axis.Y), 2)
    blades = Compound(children=[box(x - 3.1, x + 3.1, c - .1, c + 1, z - .4, z + .4) for x, z in ((0, 8), (0, 21))])
    return [(case, BLACK), (tab, STEEL), (text, WHITE), (socket, DARK), (blades, TIN)]


def converter():
    """Potted converter standing on its short side: 18 x 32 mm on the floor, 63 mm high."""
    c, b, a = p.BUCK[2], p.BUCK[1], p.BUCK[0]
    case = fillet(box(0, c, 0, b, 0, a).edges().filter_by(Axis.Z), 2.5)
    for y in range(4, 30, 4):
        case -= box(c - 1.2, c + 1, y - .7, y + .7, 25, a + 1)
    lab = Plane(origin=(0, b / 2, 43), x_dir=(0, -1, 0), z_dir=(-1, 0, 0))
    text = extrude(lab * (Pos(0, 6) * Text("24V > 5V", 4.6, font_style=FontStyle.BOLD) + Pos(0, -3) * Text("3A  15W", 4.6)), .12)
    return [(case, DARK), (text, WHITE)]


def fuse_holder(length=32.0):
    """Inline holder of an ATO blade fuse, along y, underside at z = 0; the brown fuse of 7.5 A stands in its cap."""
    body = fillet(box(-7, 7, 0, length, 0, 13).edges().filter_by(Axis.Y), 2.5)
    neck = Compound(children=[Pos(0, y, 6.2) * Rot(90, 0, 0) * Cylinder(3.2, 4) for y in (-1.9, length + 1.9)])
    fuse = fillet(box(-2.5, 2.5, length / 2 - 9.5, length / 2 + 9.5, 12.9, 17).edges().filter_by(Axis.Z), 1)
    text = Pos(0, length / 2, 17) * Rot(0, 0, 90) * extrude(Text("7.5", 4.2, font_style=FontStyle.BOLD), .12)
    return [(body, BLACK), (neck, BLACK), (fuse, "#7a4a22"), (text, WHITE)]


def dc_socket():
    """5.5 x 2.5 mm socket with two screw terminals, along x: mouth at x = 0, wires at x = 38; the plug of the supply is in it."""
    body = fillet(box(0, 24, -7, 7, -6, 6).edges().filter_by(Axis.X), 1.5)
    term = box(23.9, 38, -7, 7, -6, 5) - box(34, 39, -5, -1.4, -4.5, -1) - box(34, 39, 1.4, 5, -4.5, -1)
    screws = Compound(children=[rod(3.6, 4.6, 5.4, 30.5, s * 3.3) - box(28, 33, s * 3.3 - .35, s * 3.3 + .35, 5, 6) for s in (-1, 1)])
    plug = Pos(-15, 0, 0) * Rot(0, 90, 0) * (Cylinder(5.4, 28) + Pos(0, 0, -18) * Cylinder(3.4, 9))
    return [(body, BLACK), (term, "#2d7a46"), (screws, TIN), (plug, DARK)]


def limiter():
    """Disc of the 5D-20 across x with its two leads down; middle of the disc at the origin."""
    s = whole("ntc_disc_20")
    b = s.bounding_box()
    c = b.center()
    leads = [Pos(0, y, -22) * Cylinder(.45, 24) for y in (-5, 5)]
    return [(Rot(0, 0, 90) * Pos(-c.X, -c.Y, -(b.max.Z - 10.75)) * s, "#2b3a34"), *((q, STEEL) for q in leads)]


def coil(cx, cy, length, r, z, d=5.0, turns=3):
    """The lead of the supply in flat turns, one beside the other, in two layers."""
    out = []
    for layer in range(2):
        for k in range(turns):
            q = r - k * (d + .15)
            ring = extrude(Pos(cx, cy) * (RectangleRounded(length + 2 * q, 2 * q, q - .01) - RectangleRounded(length + 2 * q - 2 * d, 2 * q - 2 * d, q - d - .01)), d)
            ring = fillet(ring.edges(), d / 2 - .1)
            out.append(Pos(0, 0, z + layer * (d + .1)) * ring)
    return [(Compound(children=out), BLACK)]


def spacer():
    return [(extrude(RegularPolygon(5.5 / math.sqrt(3), 6), 10) - Cylinder(1.25, 30), BRASS)]


def stop_button():
    """LAY37 of the FreeCAD library: red head, metal ring, dark contact block."""
    s = vendor("stop_button_lay37").solids()
    return [(i, ("#c81e1e" if k in (4,) else "#e0b400" if k == 7 else STEEL if k == 8 or k < 4 else DARK)) for k, i in enumerate(s)]
