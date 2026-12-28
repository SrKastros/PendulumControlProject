"""Pictures of the real CAD bodies, rendered with Blender Cycles from the mesh that meshdump.py writes.

Nothing is modelled here except the studio (floor and lights). shoot() draws one picture; the pictures of the
manual are listed in pictures.py. Usage for one product picture: python photo.py mesh.pkl out.png hero [width height samples]
"""
import os, sys, math, pickle
from pathlib import Path
import numpy as np
import bpy
from mathutils import Matrix, Vector
from PIL import Image, ImageDraw, ImageFont

L1 = 140.0
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans%s.ttf"


def rgb(h):
    c = [int(h.lstrip("#")[k:k + 2], 16) / 255 for k in (0, 2, 4)]
    return [((x + 0.055) / 1.055) ** 2.4 if x > 0.04045 else x / 12.92 for x in c] + [1]


def material(cache, i, colour, ghost):
    c = colour or i["color"]; key = (c, i["mat"], i["kind"] == "fastener", ghost)
    if key in cache: return cache[key]
    m = bpy.data.materials.new(str(key)); m.use_nodes = True; cache[key] = m
    nt = m.node_tree; b = nt.nodes["Principled BSDF"]; b.inputs["Base Color"].default_value = rgb(c)
    met, rough, coat = 0.0, 0.45, 0.0
    if i["mat"] == "pc" and not ghost:                      # clear pane: a thin reflection for the camera, no shadow
        new = nt.nodes.new; g = new("ShaderNodeBsdfGlossy"); g.inputs["Roughness"].default_value = 0.02
        t = new("ShaderNodeBsdfTransparent"); t.inputs["Color"].default_value = (0.975, 0.985, 0.99, 1)
        f = new("ShaderNodeFresnel"); f.inputs["IOR"].default_value = 1.22; lp = new("ShaderNodeLightPath"); mu = new("ShaderNodeMath"); mu.operation = "MULTIPLY"
        x = new("ShaderNodeMixShader"); L = nt.links.new
        L(f.outputs[0], mu.inputs[0]); L(lp.outputs["Is Camera Ray"], mu.inputs[1]); L(mu.outputs[0], x.inputs[0]); L(t.outputs[0], x.inputs[1]); L(g.outputs[0], x.inputs[2])
        L(x.outputs[0], nt.nodes["Material Output"].inputs[0]); return m
    if ghost: rough = 0.6
    elif i["mat"] == "cfrp" and not colour:
        rough, coat = 0.35, 1.0; new = nt.nodes.new; L = nt.links.new
        w = new("ShaderNodeTexChecker"); w.inputs["Scale"].default_value = 450
        w.inputs["Color1"].default_value = (0.012, 0.013, 0.015, 1); w.inputs["Color2"].default_value = (0.045, 0.048, 0.055, 1)
        g = new("ShaderNodeNewGeometry"); mp = new("ShaderNodeMapping"); mp.inputs["Rotation"].default_value = (0.78, 0.3, 0.78)
        L(g.outputs["Position"], mp.inputs[0]); L(mp.outputs[0], w.inputs["Vector"]); L(w.outputs["Color"], b.inputs["Base Color"])
    elif colour: rough = 0.45
    elif c == "#1b1d20" and i["mat"] == "alu": met, rough = 0.6, 0.42
    elif i["mat"] == "steel" and c != "#1b1d20": met, rough = 1.0, 0.28
    elif i["mat"] == "alu" and c != "#f2f2ef": met, rough = 1.0, 0.36
    elif i["mat"] in ("ply", "petg"): rough = 0.42 if c == "#f2f2ef" else 0.5
    elif i["mat"] == "rubber": rough = 0.75
    if c == "#d22222": rough = 0.3
    b.inputs["Metallic"].default_value = met; b.inputs["Roughness"].default_value = rough; b.inputs["Coat Weight"].default_value = coat
    return m


def pose(g, q1, a2, door=0):
    R, T = Matrix.Rotation, Matrix.Translation
    if g == "link1": return R(math.radians(q1), 4, "X")
    if g == "inner": return R(math.radians(a2), 4, "X")
    if g == "link2":
        a = math.radians(q1); return T((0, L1 * math.sin(a), -L1 * math.cos(a))) @ R(math.radians(a2), 4, "X") @ T((0, 0, L1))
    return Matrix.Identity(4)


def shoot(items, out, cam, tgt, lens=50, q1=0, a2=0, door=0, size=(1600, 1200), samples=64, floor="base", offset=None, ghost=None, colour=None, labels=(), white=False, exposure=None, threads=0, skip=True):
    """items: bodies to draw. offset(i) -> (x, y, z) mm; ghost(i) -> True draws it pale; colour(i) -> hex or None.
    labels: (body id or xyz, text); a body that cannot be seen gets no label unless skip is None. floor: "base" (under the feet), a height in mm, or None."""
    if q_ := float(os.environ.get("DRAFT", 0)): size, samples = (int(size[0] * q_), int(size[1] * q_)), 10       # quick look
    bpy.ops.wm.read_factory_settings(use_empty=True); sc = bpy.context.scene; cache = {}; S = Matrix.Scale(0.001, 4); low = 1e9; centre = {}; mesh_ = {}
    for i in items:
        me = bpy.data.meshes.new(i["id"]); nv, nt_ = len(i["v"]), len(i["t"])        # the CAD mesh has its own points on every face, so edges stay sharp
        me.vertices.add(nv); me.vertices.foreach_set("co", np.asarray(i["v"], np.float32).ravel()); me.loops.add(3 * nt_); me.loops.foreach_set("vertex_index", np.asarray(i["t"], np.int32).ravel())
        me.polygons.add(nt_); me.polygons.foreach_set("loop_start", np.arange(0, 3 * nt_, 3, dtype=np.int32)); me.update(calc_edges=True); me.polygons.foreach_set("use_smooth", np.full(nt_, not i.get("flat")))
        o = bpy.data.objects.new(i["id"], me); sc.collection.objects.link(o)
        M = pose(i["group"], q1, a2, door)
        if offset and (d := offset(i)): M = Matrix.Translation(d) @ M
        o.matrix_world = S @ M; g = bool(ghost and ghost(i)); me.materials.append(material(cache, i, "#c9cfd4" if g else (colour(i) if colour else None), g))
        if g and i["mat"] == "pc": me.materials[0] = material(cache, i, None, False)
        q = i["v"] @ np.array(M.to_3x3()).T + np.array(M.translation); low = min(low, float(q[:, 2].min()))
        centre[i["id"]] = (q.min(0) + q.max(0)) / 2; mesh_[i["id"]] = q
    T, C = Vector(tgt) * 0.001, Vector(cam) * 0.001; fw = (T - C).normalized(); rt = fw.cross(Vector((0, 0, 1))).normalized()
    if floor is not None:
        z0 = low * 0.001 if floor == "base" else floor * 0.001
        d = Vector((cam[0] - tgt[0], cam[1] - tgt[1], 0)).normalized(); side = Vector((-d.y, d.x, 0))
        prof = [(4.0, 0), (-0.9, 0)] + [(-0.9 - 0.9 * math.sin(a), 0.9 - 0.9 * math.cos(a)) for a in np.linspace(0, math.pi / 2, 24)[1:]] + [(-1.8, 5)]
        me = bpy.data.meshes.new("sweep"); me.from_pydata([tuple(d * u + side * s_ + Vector((0, 0, z0 + h))) for u, h in prof for s_ in (-6, 6)], [], [(2 * k, 2 * k + 1, 2 * k + 3, 2 * k + 2) for k in range(len(prof) - 1)])
        for f in me.polygons: f.use_smooth = True
        o = bpy.data.objects.new("sweep", me); sc.collection.objects.link(o); m = bpy.data.materials.new("sweep"); m.use_nodes = True; b = m.node_tree.nodes["Principled BSDF"]
        b.inputs["Base Color"].default_value = (0.60, 0.615, 0.63, 1); b.inputs["Roughness"].default_value = 0.7; me.materials.append(m)

    def area(pos, sz, power, col=(1, 1, 1)):
        l = bpy.data.lights.new("a", "AREA"); l.shape = "RECTANGLE"; l.size, l.size_y = sz; l.energy = power; l.color = col
        o = bpy.data.objects.new("a", l); sc.collection.objects.link(o); o.location = pos; o.rotation_euler = (T - Vector(pos)).to_track_quat("-Z", "Y").to_euler()

    area(T - rt * 1.5 - fw * 0.7 + Vector((0, 0, 1.5)), (1.2, 1.2), 42); area(T + rt * 1.7 - fw * 0.4 + Vector((0, 0, 0.7)), (0.5, 1.8), 20, (0.95, 0.975, 1))
    area(T + fw * 0.9 + Vector((0, 0, 1.7)), (1.8, 0.6), 26); area(C + Vector((0, 0, 0.5)) - fw * 0.2, (1.6, 1.0), 7)
    if floor is None and fw.z > 0: area(T + Vector((0.6, -0.8, -1.5)), (1.5, 1.5), 40)
    w = bpy.data.worlds.new("w"); sc.world = w; w.use_nodes = True; bg = w.node_tree.nodes["Background"]; bg.inputs[0].default_value = (0.9, 0.94, 1, 1); bg.inputs[1].default_value = 0.32 if floor is not None else 0.75
    cd = bpy.data.cameras.new("c"); cd.lens = lens; cd.clip_start = 0.01; co = bpy.data.objects.new("c", cd); sc.collection.objects.link(co); co.location = C; co.rotation_euler = (T - C).to_track_quat("-Z", "Y").to_euler(); sc.camera = co
    r = sc.render; r.engine = "CYCLES"; cy = sc.cycles; cy.device = "CPU"; cy.samples = samples; cy.use_denoising = True; cy.use_adaptive_sampling = True; cy.adaptive_threshold = 0.03
    cy.max_bounces = 6; cy.transparent_max_bounces = 16; cy.caustics_reflective = cy.caustics_refractive = False
    if threads: r.threads_mode = "FIXED"; r.threads = threads
    sc.view_settings.view_transform = "AgX"; sc.view_settings.look = "AgX - High Contrast"; sc.view_settings.exposure = (-0.25 if white else 0.0) if exposure is None else exposure
    W, H = size; r.resolution_x, r.resolution_y = W, H; r.filepath = str(out); r.image_settings.file_format = "PNG"; r.film_transparent = white
    kx = 36 / lens / 2; need = [r_ for r_, _ in labels if isinstance(r_, str)] if labels != "all" else list(centre)
    gone = set()
    if need:                                               # a call-out points at a visible spot of its body, near the middle of what can be seen
        dg = bpy.context.evaluated_depsgraph_get(); clear = {i["id"] for i in items if i["mat"] == "pc"}
        for o in bpy.data.objects:
            if o.name in clear: o.hide_viewport = True
        dg.update(); tri = {i["id"]: i["t"] for i in items if i["id"] in need}; rng = np.random.default_rng(1)
        for k in need:
            if k in clear: continue
            t = tri[k]; c = mesh_[k][t[rng.permutation(len(t))[:500]]].mean(1); see = []
            for v in c:
                e = Vector(v) * 0.001; dr_ = (e - C).normalized(); hit = sc.ray_cast(dg, C, dr_)
                if hit[0] and hit[4] and hit[4].name == k and abs(dr_.dot(fw)) > 1 / math.sqrt(1 + kx * kx * (1 + (size[1] / size[0]) ** 2)): see.append(v)
            if see: see = np.array(see); m_ = np.median(see, 0); centre[k] = see[np.argmin(((see - m_) ** 2).sum(1))]
            else: gone.add(k)
        for o in bpy.data.objects: o.hide_viewport = False
    bpy.ops.render.render(write_still=True)
    im = Image.open(out)
    if white: b = Image.new("RGBA", im.size, "white"); b.alpha_composite(im.convert("RGBA")); im = b
    im = im.convert("RGB")
    if labels and labels != "all":
        from bpy_extras.object_utils import world_to_camera_view as w2c
        P = [(*((lambda n: (n.x * W, (1 - n.y) * H))(w2c(sc, co, Vector(centre[r_] if isinstance(r_, str) else r_) * 0.001))), t) for r_, t in labels if skip is None or not (isinstance(r_, str) and r_ in gone)]; callouts(im, P)
    im.save(out)
    return centre


def callouts(im, pts):
    """Text in the margins left and right, one thin line to each part, sorted so that the lines do not cross."""
    W, H = im.size; fs = round(W / 67); font = ImageFont.truetype(FONT % "", fs); bold = ImageFont.truetype(FONT % "-Bold", fs); d = ImageDraw.Draw(im, "RGBA"); m = round(W * .012)
    pts = sorted(pts, key=lambda q: q[0]); n = (len(pts) + 1) // 2
    for side, col in ((0, pts[:n]), (1, pts[n:])):
        col = sorted(col, key=lambda q: q[1]); k = len(col)
        if not k: continue
        gap = min(fs * 2.6, (H - 2 * m) / k); ys = []
        for q in col: ys.append(max(q[1], ys[-1] + gap if ys else m + fs))
        if ys[-1] > H - m - fs:
            ys[-1] = H - m - fs
            for j in range(k - 2, -1, -1): ys[j] = min(ys[j], ys[j + 1] - gap)
        for (x, y, t), yy in zip(col, ys):
            a, _, b = t.partition(" "); wa, wb = d.textlength(a, font=bold), d.textlength(" " + b, font=font); tw = wa + wb
            x0 = m if side == 0 else W - m - tw; xe = x0 + tw + fs * .5 if side == 0 else x0 - fs * .5
            d.line((xe, yy, x, y), fill=(242, 106, 27, 255), width=max(2, W // 900)); r = W / 400; d.ellipse((x - r, y - r, x + r, y + r), fill=(242, 106, 27, 255), outline="white")
            d.rounded_rectangle((x0 - fs * .45, yy - fs * .85, x0 + tw + fs * .45, yy + fs * .85), fs * .4, fill=(255, 255, 255, 235))
            d.text((x0, yy - fs * .6), a, font=bold, fill="#16202a"); d.text((x0 + wa, yy - fs * .6), " " + b, font=font, fill="#16202a")


def fit(items, d, lens=70, size=(1600, 1200), margin=1.08, q1=0, a2=0, door=0, offset=None, left=0.0, right=0.0):
    """Camera and target that show all items from direction d. left, right: free share of the width for call-outs."""
    q = []
    for i in items:
        M = pose(i["group"], q1, a2, door); M = Matrix.Translation(offset(i)) @ M if offset and offset(i) else M
        v = i["v"]; w = np.array([(a, b, c) for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1)], np.float32); v = v[(v @ w.T).argmax(0)]; q.append(v @ np.array(M.to_3x3()).T + np.array(M.translation))
    q = np.vstack(q); d = np.array(d, float); d /= np.linalg.norm(d); rt = np.cross(-d, (0, 0, 1)); rt /= np.linalg.norm(rt); up = np.cross(rt, -d)
    kx = 36 / lens / 2; ky = kx * size[1] / size[0]; t = (q.min(0) + q.max(0)) / 2; dist = 2000.0; ax, bx = -1 + 2 * left, 1 - 2 * right
    for _ in range(30):
        r = q - t; z = dist - r @ d; x, y = r @ rt / z / kx, r @ up / z / ky
        sx, sy = (x.max() - x.min()) / (bx - ax), (y.max() - y.min()) / 2
        t = t + rt * ((x.max() + x.min()) / 2 - (ax + bx) / 2) * kx * dist + up * (y.max() + y.min()) / 2 * ky * dist
        dist *= max(sx, sy) * margin
    return tuple(t + d * dist), tuple(t)


def shell_part(i): return i["id"].startswith("P28") or "tower shell" in i["where"]
def guard_part(i): return i["group"] == "door" or i["kind"] == "guard" or i["id"] == "W10" or any(k in i["where"] for k in ("guard", "hinge", "handle"))


def load(f): return [i for i in pickle.loads(Path(f).read_bytes())]


# name: camera, target, lens, options, filter
VIEWS = {
    "hero": ((1620, 800, 330), (-20, 0, -72), 58, dict(q1=38, a2=128), lambda i: True),
    "front": ((2100, 0, 60), (0, 0, -62), 72, dict(q1=-40, a2=62), lambda i: True),
    "rear": ((-1640, -860, 470), (-30, 0, -72), 58, dict(q1=38, a2=128), lambda i: True),
    "open": ((1500, 1000, 520), (30, -40, -90), 50, dict(door=105), lambda i: True),
    "arm": ((620, 330, 60), (20, 20, -20), 60, dict(q1=48, a2=138), lambda i: not guard_part(i)),
}

if __name__ == "__main__":
    src, out, v = sys.argv[1:4]; W, H, N = (int(x) for x in (sys.argv[4:7] + ["1600", "1200", "96"][len(sys.argv[4:7]):]))
    cam, tgt, lens, opt, keep = VIEWS[v]
    shoot([i for i in load(src) if i["group"] != "service" and keep(i)], out, cam, tgt, lens, size=(W, H), samples=N, **opt); print("done", out)
