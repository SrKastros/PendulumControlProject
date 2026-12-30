"""Linear static study of one solid: gmsh tetrahedra, quadratic displacements, Pardiso. Units: mm, N, MPa.

Linear and isotropic, no contact, no creep, no fatigue. Printed layers are judged by the stress across them, see stress.py.
"""
import tempfile

import numpy as np
from build123d import export_step


def mesh(shape, size, refine=()):
    """refine: list of (x0, x1, y0, y1, z0, z1, size) boxes with a finer mesh. Returns points and tetrahedra."""
    import gmsh
    with tempfile.NamedTemporaryFile(suffix=".step") as f:
        export_step(shape, f.name)
        gmsh.initialize()
        gmsh.option.setNumber("General.Terminal", 0)
        gmsh.model.occ.importShapes(f.name)
        gmsh.model.occ.synchronize()
        gmsh.option.setNumber("Mesh.MeshSizeMax", size)
        gmsh.option.setNumber("Mesh.MeshSizeMin", size / 3)
        gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 8)
        gmsh.option.setNumber("Mesh.Algorithm3D", 10)
        ids = []
        for b in refine:
            k = gmsh.model.mesh.field.add("Box")
            for n, v in zip(("XMin", "XMax", "YMin", "YMax", "ZMin", "ZMax", "VIn"), b):
                gmsh.model.mesh.field.setNumber(k, n, v)
            gmsh.model.mesh.field.setNumber(k, "VOut", size)
            gmsh.model.mesh.field.setNumber(k, "Thickness", 3 * size)
            ids.append(k)
        if ids:
            m = gmsh.model.mesh.field.add("Min")
            gmsh.model.mesh.field.setNumbers(m, "FieldsList", ids)
            gmsh.model.mesh.field.setAsBackgroundMesh(m)
        gmsh.model.mesh.generate(3)
        tags, xyz, _ = gmsh.model.mesh.getNodes()
        et, _, en = gmsh.model.mesh.getElements(3)
        gmsh.finalize()
    pos = np.zeros(int(tags.max()) + 1, int)
    pos[tags.astype(int)] = np.arange(len(tags))
    t = pos[np.concatenate([n for e, n in zip(et, en) if e == 4]).astype(int)].reshape(-1, 4).T
    used = np.unique(t)
    remap = np.zeros(len(tags), int)
    remap[used] = np.arange(len(used))
    return xyz.reshape(-1, 3)[used].T, remap[t]


class Study:
    def __init__(self, shape, size, E=1600.0, nu=0.38, refine=()):
        from skfem import Basis, ElementTetP2, ElementVector, MeshTet, asm
        from skfem.models.elasticity import lame_parameters, linear_elasticity
        self.m = MeshTet(*mesh(shape, size, refine))
        self.lam, self.mu = lame_parameters(E, nu)
        self.b = Basis(self.m, ElementVector(ElementTetP2()), intorder=2)
        self.K = asm(linear_elasticity(self.lam, self.mu), self.b)
        X = np.array([[0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])         # stresses are taken at the corners of each element
        self.corner = Basis(self.m, self.b.elem, quadrature=(X, np.full(4, 1 / 24)))
        self.count = np.bincount(self.m.t.ravel(), minlength=self.m.p.shape[1])

    def faces(self, where):
        f = self.m.facets_satisfying(where, boundaries_only=True)
        assert f.size, "no faces found"
        return f

    def load(self, where, force=(0, 0, 0), moment=(0, 0, 0)):
        """Force (N) and moment (N mm) about the centroid of the faces, as a traction that varies linearly over them."""
        from skfem import FacetBasis, Functional, LinearForm, asm
        fb = FacetBasis(self.m, self.b.elem, facets=self.faces(where), intorder=3)
        area = asm(Functional(lambda w: 1.0 + 0 * w.x[0]), fb)
        c = [asm(Functional(lambda w, k=k: w.x[k]), fb) / area for k in range(3)]
        J = np.array([[asm(Functional(lambda w, i=i, j=j: (sum((w.x[k] - c[k]) ** 2 for k in range(3)) if i == j else 0) - (w.x[i] - c[i]) * (w.x[j] - c[j])), fb)
                       for j in range(3)] for i in range(3)])
        a = np.linalg.solve(J, np.asarray(moment, float))
        F = np.asarray(force, float) / area

        @LinearForm
        def form(v, w):
            r = [w.x[k] - c[k] for k in range(3)]
            return ((F[0] + a[1] * r[2] - a[2] * r[1]) * v[0] + (F[1] + a[2] * r[0] - a[0] * r[2]) * v[1]
                    + (F[2] + a[0] * r[1] - a[1] * r[0]) * v[2])
        return asm(form, fb)

    def factor(self, fixed):
        """fixed: list of (region, axes). Prepares the solution for any number of loads."""
        import pypardiso
        d = [self.b.get_dofs(self.faces(w)).all([f"u^{k + 1}" for k in ax]) for w, ax in fixed]
        self.D = np.unique(np.concatenate(d))
        self.I = np.setdiff1d(np.arange(self.b.N), self.D)
        self.A = self.K[self.I][:, self.I].tocsr()
        self.solver = pypardiso.PyPardisoSolver()
        self.solver.factorize(self.A)
        near = np.unique(np.concatenate([self.m.facets[:, self.faces(w)].ravel() for w, _ in fixed]))
        flag = np.zeros(self.m.p.shape[1], bool)
        flag[near] = True
        flag[np.unique(self.m.t[:, flag[self.m.t].any(axis=0)])] = True     # and their neighbours: the edge of a rigid support is singular
        self.free = ~flag

    def solve(self, f):
        u = np.zeros(self.b.N)
        u[self.I] = self.solver.solve(self.A, f[self.I])
        G = np.asarray(self.corner.interpolate(u).grad)
        eps = 0.5 * (G + G.transpose(1, 0, 2, 3))
        s = 2 * self.mu * eps
        tr = eps[0, 0] + eps[1, 1] + eps[2, 2]
        for k in range(3):
            s[k, k] += self.lam * tr
        out = np.empty((self.m.p.shape[1], 3, 3))                 # mean of the elements that meet at each corner
        for i in range(3):
            for j in range(3):
                out[:, i, j] = np.bincount(self.m.t.T.ravel(), s[i, j].ravel(), self.m.p.shape[1]) / self.count
        return u, out

    def report(self, u, s, up, skip=()):
        """Peak tension and peak tension across the layers. Points at the fixed faces and in the skip boxes are left out."""
        ok = self.free.copy()
        for x0, x1, y0, y1, z0, z1 in skip:
            c = self.m.p
            ok &= ~((c[0] > x0) & (c[0] < x1) & (c[1] > y0) & (c[1] < y1) & (c[2] > z0) & (c[2] < z1))
        s1 = np.linalg.eigvalsh(s)[:, 2]
        n = np.asarray(up, float)
        sn = np.einsum("i,eij,j->e", n, s, n)
        s1, sn = np.where(ok, s1, -1e9), np.where(ok, sn, -1e9)
        a, b = int(np.argmax(s1)), int(np.argmax(sn))
        d = np.sqrt(sum(u[self.b.nodal_dofs[k]] ** 2 for k in range(3)))
        return dict(elements=int(self.m.t.shape[1]), displacement=float(d.max()), tension=float(s1[a]), at=self.m.p[:, a].round(1).tolist(),
                    across=float(sn[b]), across_at=self.m.p[:, b].round(1).tolist())
