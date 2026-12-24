"""Mass, centre of mass and inertia, in SI units, from the exact CAD solids."""

import numpy as np
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps


def part_props(part):
    """Return (mass, centre of mass, inertia about the centre of mass)."""
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(part.solid.val().wrapped, g)
    volume = g.Mass() * 1e-9
    mass = volume * part.density if part.mass_g is None else part.mass_g * 1e-3
    c, m = g.CentreOfMass(), g.MatrixOfInertia()
    inertia = np.array([[m.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)])
    # mm^5 to m^5, times the density that gives this mass.
    return mass, np.array([c.X(), c.Y(), c.Z()]) * 1e-3, inertia * 1e-15 * mass / volume


def combine(props):
    """Combine bodies with the parallel-axis theorem."""
    mass = sum(m for m, _, _ in props)
    com = sum(m * c for m, c, _ in props) / mass
    inertia = np.zeros((3, 3))
    for m, c, i in props:
        d = c - com
        inertia += i + m * (d @ d * np.eye(3) - np.outer(d, d))
    return mass, com, inertia


def group_props(parts, *bodies):
    """Combine the parts of the named bodies."""
    return combine([part_props(q) for q in parts if q.body in bodies])
