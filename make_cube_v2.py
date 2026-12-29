"""Runnable screw+spring 3x3 cube (FDM, 0.25 mm clearance).

Global coordinates, cube centred at the origin, mm, Z up.
Mechanism: 6 core posts (M3 self-tap), 1 M3x16 screw + 1 compression spring
per face.  The spring sits between the centre piece's spring seat and the
screw head; the spring pushes the centre piece outward until its skirt
(underside sphere R12.25) grounds on the edge/corner foot (sphere R12.0).
"""
import os, sys; sys.path.insert(0, os.path.expanduser("~/.lemon-cad"))
from cadtools import preview
import math, numpy as np, trimesh
from build123d import *

OUT = os.path.dirname(os.path.abspath(__file__))
CLEAR = 0.25
CUBIE = 18.5               # cubie edge, 57 mm cube with 0.75 face gaps
HALF = 28.5                # outer face plane
PITCH = HALF - CUBIE / 2.0  # 19.25 cell centre offset

# --- core ---
R_CORE = 10.2              # core sphere radius
R_SHELL_IN = R_CORE + CLEAR  # 10.45: inner spherical face of every piece
POST_R = 2.25              # Ø4.5 post, M3 pilot below
PILOT_R = 1.35             # Ø2.7 pilot hole for M3 self-tap
POST_TOP = 15.5
PILOT_Z0 = 3.0

# --- feet / skirt ---
R_FOOT = 14.0              # spherical foot surface of edge/corner (track)
R_SKIRT = R_FOOT + CLEAR   # 14.25: centre skirt underside
R_SK = 7.5                 # skirt (flange) radius
R_SK_CUT = R_SK + CLEAR    # 7.75: skirt sweep cutter radius
R_EXT = 17.5               # extension reach into the body corner

# --- centre piece ---
STEM_R = 4.5               # stem outer radius
STEM_Z0 = 13.4             # stem bottom face (just below the skirt)
GUIDE_R = POST_R + CLEAR   # 2.5: guide hole sliding on the post
POCKET_R = 3.25            # Ø6.5 spring pocket, also M3 head pocket
SEAT_Z = 18.0              # spring seat (pocket floor)
PLATE_T = 5.0
PLATE_Z0 = HALF - PLATE_T  # 23.5
CAP_RECESS = 13.5          # recess for the cap (cap is 13.0)
CAP_T = 1.75
CAP_Z0 = PLATE_Z0 + 3.0    # 26.5: cap recess floor = screw head top
STICKER_D = 0.4
SCREW_HEAD_R = 2.75
SCREW_HEAD_T = 3.0
SPRING_SEAT_GAP = CAP_Z0 - SCREW_HEAD_T - SEAT_Z   # 5.5 mm rest spring length

AXES = {"+X": (1, 0, 0), "-X": (-1, 0, 0), "+Y": (0, 1, 0), "-Y": (0, -1, 0),
        "+Z": (0, 0, 1), "-Z": (0, 0, -1)}
FACE_COLORS = {"+X": (200, 30, 30), "-X": (255, 120, 20), "+Y": (30, 150, 60),
               "-Y": (30, 70, 200), "+Z": (245, 245, 245), "-Z": (255, 210, 0)}
PLASTIC = (26, 26, 26)
CAP_COLOR = (240, 240, 240)


def cyl_along(d, r, z0, z1):
    """Cylinder of radius r on axis d (unit), from distance z0 to z1 along d."""
    ax = Vector(*d)
    return Plane(origin=ax * ((z0 + z1) / 2.0), z_dir=ax) * Cylinder(r, z1 - z0)


def rev_skirt(r_out, R_sph, z_top):
    """Solid of revolution about +Z: r <= r_out, z <= z_top, r^2 + z^2 >= R_sph^2."""
    a = math.sqrt(R_sph ** 2 - r_out ** 2)
    p1, p2, p3, p4 = (0, 0, z_top), (r_out, 0, z_top), (r_out, 0, a), (0, 0, R_sph)
    ang = math.atan2(a, r_out)
    mid_ang = (ang + math.pi / 2.0) / 2.0
    arc = ThreePointArc(p3, (R_sph * math.cos(mid_ang), 0, R_sph * math.sin(mid_ang)), p4)
    face = Face(Wire([Edge.make_line(p1, p2), Edge.make_line(p2, p3), arc, Edge.make_line(p4, p1)]))
    return revolve(face, Axis.Z, 360)


def rot_z_to(d):
    """Rotation that maps +Z onto axis d."""
    d = tuple(d)
    return {d: Rot(0, 0, 0) for d in [d]} and {
        (0, 0, 1): Rot(0, 0, 0), (0, 0, -1): Rot(180, 0, 0),
        (1, 0, 0): Rot(0, 90, 0), (-1, 0, 0): Rot(0, -90, 0),
        (0, 1, 0): Rot(-90, 0, 0), (0, -1, 0): Rot(90, 0, 0)}[d]


SKIRTS = {d: rot_z_to(d) * rev_skirt(R_SK, R_SKIRT, PLATE_Z0) for d in AXES.values()}
SKIRT_CUTTERS = [rot_z_to(d) * rev_skirt(R_SK_CUT, R_FOOT + 0.0, PLATE_Z0 + CLEAR) for d in AXES.values()]
POST_CUTTERS = [cyl_along(d, POST_R + CLEAR, 0.0, POST_TOP + CLEAR) for d in AXES.values()]
STEM_CUTTERS = [cyl_along(d, STEM_R + CLEAR, 0.0, HALF + 1.0) for d in AXES.values()]
# slabs |p.d| <= R_SK_CUT outside the foot sphere: material there would sweep
# into the neighbouring face centre's skirt when a layer turns
SLAB_CUTTERS = ([cyl_along(d, 60.0, -R_SK_CUT, R_SK_CUT) - Sphere(R_FOOT) for d in AXES.values()]
                + [cyl_along(d, 60.0, -(STEM_R + CLEAR), STEM_R + CLEAR) - Sphere(STEM_Z0) for d in AXES.values()])


EDGE_HALF = 21.7        # deg: half-angle of the edge foot wedge about each face axis
CORNER_HALF = 23.3      # deg: corner foot wedge keeps azimuth 45 +/- CORNER_HALF
BIG = 400.0


def halfspace(normal):
    """Big box covering {p : normal . p <= 0} (plane through the origin)."""
    n = Vector(*normal).normalized()
    return Plane(origin=(0, 0, 0), z_dir=n) * Pos(0, 0, -BIG / 2.0) * Box(BIG, BIG, BIG)


def edge_halfspaces():
    """Wedge of the edge cell (+X,+Z): |y| <= c*min(x,z), x,z >= 0."""
    c = math.tan(math.radians(EDGE_HALF))
    return [(c, -1, 0), (c, 1, 0), (0, -1, c), (0, 1, c)]


def corner_halfspaces():
    """Wedge of the corner cell (+X,+Y,+Z): all three pair azimuths at 45 deg."""
    c = math.tan(math.radians(CORNER_HALF))
    out = []
    for u, v in ((0, 1), (1, 2), (0, 2)):        # coordinate pairs (x,y), (y,z), (x,z)
        n1 = [0, 0, 0]; n1[u] = -c; n1[v] = 1.0        # cuts {v < c*u}
        n2 = [0, 0, 0]; n2[u] = 1.0 / c; n2[v] = -1.0  # cuts {v > u/c}
        out += [tuple(n1), tuple(n2)]
    return out


# ---------------- parts in canonical orientation ----------------
def make_core():
    core = Sphere(R_CORE)
    for d in AXES.values():
        core = core + cyl_along(d, POST_R, 0.0, POST_TOP)
    for d in AXES.values():
        core = core - cyl_along(d, PILOT_R, PILOT_Z0, POST_TOP + 1.0)
    return core


def make_center():
    plate = Pos(0, 0, PLATE_Z0 + PLATE_T / 2.0) * Box(CUBIE, CUBIE, PLATE_T)
    plate = fillet(plate.edges(), radius=2.0)
    stem = cyl_along((0, 0, 1), STEM_R, STEM_Z0, PLATE_Z0 + 1.0)
    piece = plate + stem + SKIRTS[(0, 0, 1)]
    piece = piece - cyl_along((0, 0, 1), GUIDE_R, STEM_Z0 - 0.5, SEAT_Z + 0.01)   # guide hole
    piece = piece - cyl_along((0, 0, 1), POCKET_R, SEAT_Z, HALF + 2.0)           # spring + head pocket
    piece = piece - Pos(0, 0, CAP_Z0 + (HALF - CAP_Z0) / 2.0 + 0.25) * Box(CAP_RECESS, CAP_RECESS, HALF - CAP_Z0 + 0.5)
    return piece


def make_cap():
    z0 = CAP_Z0 + CLEAR if False else CAP_Z0
    top = HALF - CLEAR            # 28.25, cap face sits 0.25 below the cube face
    cap = Pos(0, 0, (z0 + top) / 2.0) * Box(13.0, 13.0, top - z0)
    cap = cap - Pos(0, 0, top + 0.4 - STICKER_D / 2.0) * Box(11.5, 11.5, STICKER_D + 0.2)  # sticker recess
    return cap


def foot_piece(body_pos, halfspaces):
    body = Pos(*body_pos) * Box(CUBIE, CUBIE, CUBIE)
    body = fillet(body.edges(), radius=2.0)
    for ax in range(3):
        if body_pos[ax] > 0:
            loc = list(body_pos); loc[ax] = HALF - 0.3
            dim = [13.0, 13.0, 13.0]; dim[ax] = 0.6
            body = body - Pos(*loc) * Box(*dim)
    ext = Sphere(R_EXT)
    for n in halfspaces:
        ext = ext - halfspace(n)
    ext = ext - Sphere(R_SHELL_IN)
    for c in SKIRT_CUTTERS + POST_CUTTERS + STEM_CUTTERS + SLAB_CUTTERS:
        ext = ext - c
    # the body's inner corner (inside R_EXT) belongs to the same wedge as the foot
    for n in halfspaces:
        body = body - (halfspace(n) & Sphere(R_EXT))
    return body + ext


def make_edge():
    return foot_piece((PITCH, 0, PITCH), edge_halfspaces())


def make_corner():
    return foot_piece((PITCH, PITCH, PITCH), corner_halfspaces())


core = make_core()
center = make_center()
cap = make_cap()
edge = make_edge()
corner = make_corner()
for nm, s in (("core", core), ("center", center), ("cap", cap), ("edge", edge), ("corner", corner)):
    bb = s.bounding_box()
    print(f"{nm:7s} vol {s.volume:9.1f} valid {s.is_valid} bbox "
          f"{bb.min.X:.2f}..{bb.max.X:.2f} {bb.min.Y:.2f}..{bb.max.Y:.2f} {bb.min.Z:.2f}..{bb.max.Z:.2f}")

# ---------------- rotation group (24 proper rotations of the cube) ----------------
ROT_ELEMS = [(Rotation(), np.eye(3))]
seen = {tuple(np.eye(3).astype(int).flatten())}
frontier = ROT_ELEMS[:]
while frontier:
    nxt = []
    for rot, M in frontier:
        for axis, Rm in (("Z", np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])),
                         ("X", np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]]))):
            M2 = Rm @ M
            key = tuple(M2.astype(int).flatten())
            if key in seen:
                continue
            rot2 = (Rot(0, 0, 90) if axis == "Z" else Rot(90, 0, 0)) * rot
            seen.add(key)
            nxt.append((rot2, M2))
    ROT_ELEMS += nxt
    frontier = nxt
assert len(ROT_ELEMS) == 24


def find_rot(u, v):
    u = np.array(u, float); v = np.array(v, float)
    for rot, M in ROT_ELEMS:
        if np.allclose(M @ np.array([1, 0, 0]), u) and np.allclose(M @ np.array([0, 0, 1]), v):
            return rot
    raise ValueError((u, v))


def find_rot_vec(src, dst):
    src = np.array(src, float); dst = np.array(dst, float)
    for rot, M in ROT_ELEMS:
        if np.allclose(M @ src, dst):
            return rot
    raise ValueError((src, dst))




# ---------------- assembly ----------------
parts = []   # (name, solid, face dirs, in +Z layer)
parts.append(("core", core, (), False))
for name, d in AXES.items():
    r = rot_z_to(d)
    top = d == (0, 0, 1)
    parts.append((f"center{name}", r * center, (d,), top))
    parts.append((f"cap{name}", r * cap, (d,), top))
names = list(AXES)
for i in range(len(names)):
    for j in range(i + 1, len(names)):
        u, v = AXES[names[i]], AXES[names[j]]
        if np.dot(u, v) != 0:
            continue
        r = find_rot(u, v)
        parts.append((f"edge{names[i]}{names[j]}", r * edge, (u, v), (0, 0, 1) in (u, v)))
for sx in (1, -1):
    for sy in (1, -1):
        for sz in (1, -1):
            d = (sx, sy, sz)
            r = find_rot_vec((1, 1, 1), d)
            parts.append((f"corner{sx:+d}{sy:+d}{sz:+d}", r * corner, d, sz == 1))


def interference(ps, label):
    bad = 0
    bbs = [s.bounding_box() for _, s in ps]
    for i in range(len(ps)):
        bi = bbs[i]
        for j in range(i + 1, len(ps)):
            bj = bbs[j]
            if (bi.min.X > bj.max.X or bj.min.X > bi.max.X or bi.min.Y > bj.max.Y or bj.min.Y > bi.max.Y
                    or bi.min.Z > bj.max.Z or bj.min.Z > bi.max.Z):
                continue
            inter = ps[i][1] & ps[j][1]
            if inter is not None and inter.volume > 1e-3:
                bad += 1
                print("  INTERFERENCE", label, ps[i][0], ps[j][0], round(inter.volume, 3))
    print(label, "interference pairs:", bad)
    return bad


print("parts", len(parts))
assembly = Compound([s for _, s, _, _ in parts])
bb = assembly.bounding_box()
print("assembly bbox", round(bb.size.X, 2), round(bb.size.Y, 2), round(bb.size.Z, 2),
      "volume", round(assembly.volume))
interference([(n, s) for n, s, _, _ in parts], "assembled")

# turn sweep: +Z layer turned 0..90 deg must clear the stationary pieces,
# and the layer's own pieces must clear each other at every angle
layer = [i for i, p in enumerate(parts) if p[3]]
still = [(n, s) for i, (n, s, _, _) in enumerate(parts) if i not in layer]
moving0 = [(n, s) for i, (n, s, _, _) in enumerate(parts) if i in layer]


def sweep(angle):
    hits = []
    mov = [(n, Rot(0, 0, angle) * s) for n, s in moving0]
    movbb = [s.bounding_box() for _, s in mov]
    for k, (nm, sm) in enumerate(mov):
        bm = movbb[k]
        for ns, ss in still:
            bs = ss.bounding_box()
            if (bm.min.X > bs.max.X or bs.min.X > bm.max.X or bm.min.Y > bs.max.Y or bs.min.Y > bm.max.Y
                    or bm.min.Z > bs.max.Z or bs.min.Z > bm.max.Z):
                continue
            it = sm & ss
            if it is not None and it.volume > 1e-3:
                hits.append((angle, nm, ns, round(it.volume, 3)))
        for m in range(k + 1, len(mov)):
            bn = movbb[m]
            if (bm.min.X > bn.max.X or bn.min.X > bm.max.X or bm.min.Y > bn.max.Y or bn.min.Y > bm.max.Y
                    or bm.min.Z > bn.max.Z or bn.min.Z > bm.max.Z):
                continue
            it = sm & mov[m][1]
            if it is not None and it.volume > 1e-3:
                hits.append((angle, nm, mov[m][0], round(it.volume, 3)))
    return hits


bad_turn = 0
for ang in range(0, 91, 5):
    h = sweep(ang)
    bad_turn += len(h)
    for x in h:
        print("  TURN HIT", x)
print("turn sweep 0..90 deg (step 5) collisions:", bad_turn)

# retention: top-layer pieces and the +Z centre pulled +Z must catch on the +Z centre / core
cap_c = [s for n, s, _, _ in parts if n == "center+Z"][0]
cor_top = [(n, s) for n, s, _, top in parts if top and n.startswith("corner")][0]
edge_top = [(n, s) for n, s, _, top in parts if top and n.startswith("edge")][0]
for label, piece, other in (("corner+Z", cor_top[1], cap_c), ("edge+Z", edge_top[1], cap_c),
                            ("center+Z", cap_c, core)):
    lo, hi = 0.0, 6.0
    for _ in range(12):
        mid = (lo + hi) / 2
        it = Pos(0, 0, mid) * piece & other
        if it is not None and it.volume > 1e-3:
            hi = mid
        else:
            lo = mid
    print(f"retention {label} vs {other.label if hasattr(other, 'label') else 'partner'}: pull-out before contact {hi:.2f} mm")

# ---------------- exports ----------------
def export_stl_clean(shape, path):
    """STL without OCC's zero-height sliver triangles (keeps slicers happy)."""
    export_stl(shape, path)
    m = trimesh.load(path, force="mesh")
    m.merge_vertices()
    m.update_faces(m.nondegenerate_faces(height=1e-4))
    m.remove_unreferenced_vertices()
    m.merge_vertices()
    m.export(path)
    return m.is_watertight


for fname, shape in (("part_core", core), ("part_center", center), ("part_cap", cap),
                     ("part_edge", edge), ("part_corner", corner)):
    wt = export_stl_clean(shape, os.path.join(OUT, fname + ".stl"))
    export_step(shape, os.path.join(OUT, fname + ".step"))
    print(" ", fname, "stl watertight", wt)
export_step(assembly, os.path.join(OUT, "rubiks_cube_v2.step"))
print("  assembly stl watertight", export_stl_clean(assembly, os.path.join(OUT, "rubiks_cube_v2.stl")))
print("step/stl exports written")

# ---------------- coloured preview GLB ----------------
import tempfile
from cadtools import preview
import trimesh

FACE_RGB = {(1, 0, 0): (200, 30, 30), (-1, 0, 0): (240, 130, 20), (0, 1, 0): (20, 160, 70),
            (0, -1, 0): (30, 80, 210), (0, 0, 1): (240, 240, 240), (0, 0, -1): (250, 220, 30)}
BODY_RGB = (32, 32, 36)
tmpdir = tempfile.mkdtemp()


def coloured(solid, tag):
    tp = os.path.join(tmpdir, tag + ".stl")
    export_stl(solid, tp)
    m = trimesh.load(tp, force="mesh", process=False)
    tri = m.triangles_center
    cols = np.tile(np.array(BODY_RGB + (255,), dtype=np.uint8), (len(m.faces), 1))
    for d, rgb in FACE_RGB.items():
        ax = [a for a in range(3) if d[a] != 0][0]
        sgn = d[ax]
        hit = (tri[:, ax] * sgn > HALF - 0.35) & (np.abs(tri[:, (ax + 1) % 3]) < HALF - 0.2) \
            & (np.abs(tri[:, (ax + 2) % 3]) < HALF - 0.2)
        if ax == 0:
            hit = (tri[:, 0] * sgn > HALF - 0.35) & (np.abs(tri[:, 1]) < HALF - 0.2) & (np.abs(tri[:, 2]) < HALF - 0.2)
        elif ax == 1:
            hit = (tri[:, 1] * sgn > HALF - 0.35) & (np.abs(tri[:, 0]) < HALF - 0.2) & (np.abs(tri[:, 2]) < HALF - 0.2)
        else:
            hit = (tri[:, 2] * sgn > HALF - 0.35) & (np.abs(tri[:, 0]) < HALF - 0.2) & (np.abs(tri[:, 1]) < HALF - 0.2)
        cols[hit] = rgb + (255,)
    v = m.vertices[m.faces].reshape(-1, 3)
    flat = trimesh.Trimesh(vertices=v, faces=np.arange(len(v)).reshape(-1, 3), process=False)
    flat.visual.vertex_colors = np.repeat(cols, 3, axis=0)
    return flat


for fname, shape in (("part_core", core), ("part_center", center), ("part_cap", cap),
                     ("part_edge", edge), ("part_corner", corner)):
    cm = coloured(shape, fname)
    cm.export(os.path.join(OUT, fname + ".preview.glb"))

meshes = [coloured(shape, "asm_%02d" % i) for i, (_, shape, _, _) in enumerate(parts)]
asm = trimesh.util.concatenate(meshes)
asm.export(os.path.join(OUT, "rubiks_cube_v2.preview.glb"))
print("preview GLB written:", len(asm.faces), "triangles")
