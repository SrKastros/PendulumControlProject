"""Triangulates every body once, for the pictures. Usage: python meshdump.py mesh.pkl"""
import pickle
import sys
from pathlib import Path

import numpy as np

import assembly as A


def triangles(shape, tol, ang):
    """Mesh of all faces. A face of a library model that cannot be meshed is left out and counted."""
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.TopAbs import TopAbs_REVERSED
    from OCP.TopLoc import TopLoc_Location
    BRepMesh_IncrementalMesh(shape.wrapped, tol, False, ang, True)
    v, t, n, lost = [], [], 0, 0
    for f in shape.faces():
        loc = TopLoc_Location()
        m = BRep_Tool.Triangulation_s(f.wrapped, loc)
        if m is None:
            lost += 1
            continue
        tr = loc.Transformation()
        for k in range(1, m.NbNodes() + 1):
            q = m.Node(k).Transformed(tr)
            v.append((q.X(), q.Y(), q.Z()))
        flip = f.wrapped.Orientation() == TopAbs_REVERSED
        for k in range(1, m.NbTriangles() + 1):
            a, b, c = m.Triangle(k).Get()
            t.append((n + a - 1, n + (c if flip else b) - 1, n + (b if flip else c) - 1))
        n += m.NbNodes()
    if lost:
        print("faces left out:", lost)
    return v, t


def main(file):
    out = []
    for i in A.build_all():
        fine = i.kind in ("part", "elec")
        where = A.FASTENERS[int(i.id[1:]) - 1]["where"] if i.kind == "fastener" else i.basis if i.kind == "fastener0" else ""
        for shape, color in i.looks or [(i.shape, i.color)]:             # a bought board is several bodies with one id
            v, t = triangles(shape, 0.05 if fine else 0.12, 0.15 if fine else 0.3)
            out.append(dict(id=i.id, name=i.name, group=i.group, mat=i.mat, color=color, kind="fastener" if i.kind == "fastener0" else i.kind,
                            where=where, v=np.array(v, np.float32), t=np.array(t, np.int32)))
    f = Path(file)
    f.write_bytes(pickle.dumps(out))
    print(len(out), "bodies", sum(len(o["t"]) for o in out), "triangles", f.stat().st_size // 10 ** 6, "MB")


if __name__ == "__main__":
    main(sys.argv[1])
