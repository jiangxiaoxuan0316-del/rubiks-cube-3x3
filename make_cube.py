import os, sys; sys.path.insert(0, os.path.expanduser("~/.lemon-cad"))
from cadtools import preview
import numpy as np, trimesh
from build123d import *

OUT = os.path.dirname(os.path.abspath(__file__))

# --- parameters (mm) ---
SIZE = 57.0          # overall cube edge
GAP = 0.75           # gap between cubies
CUBIE = (SIZE - 2 * GAP) / 3.0   # 18.5
PITCH = CUBIE + GAP              # 19.25
FILLET = 2.0         # cubie edge radius
STICKER = 13.0       # sticker square side (flat face is 14.5 after R2 fillets)
RECESS = 0.4         # sticker recess depth

# --- one cubie: filleted cube with a recessed sticker square on all 6 faces ---
cubie = Box(CUBIE, CUBIE, CUBIE)
cubie = fillet(cubie.edges(), radius=FILLET)
h = CUBIE / 2
for axis in (0, 1, 2):
    for sign in (1, -1):
        loc = [0, 0, 0]
        loc[axis] = sign * (h - RECESS / 2)
        dims = [STICKER, STICKER, STICKER]
        dims[axis] = RECESS
        cut = Pos(*loc) * Box(*dims)
        cubie = cubie - cut

cubie_vol = cubie.volume
print("cubie volume", cubie_vol, "valid", cubie.is_valid)

# --- assemble 26 cubies (3x3x3 minus hidden core) ---
parts = []
colors = {  # face colours (solved cube): +Z white, -Z yellow, +X red, -X orange, +Y green, -Y blue
    (2, 1): (245, 245, 245), (2, -1): (255, 210, 0),
    (0, 1): (200, 30, 30), (0, -1): (255, 120, 20),
    (1, 1): (30, 150, 60), (1, -1): (30, 70, 200),
}
for i in range(3):
    for j in range(3):
        for k in range(3):
            if (i, j, k) == (1, 1, 1):
                continue
            pos = ((i - 1) * PITCH, (j - 1) * PITCH, (k - 1) * PITCH)
            parts.append(Pos(*pos) * cubie)

assembly = Compound(parts)
bb = assembly.bounding_box()
print("assembly bbox", bb.size, "solids", len(assembly.solids()), "volume", assembly.volume)

export_step(assembly, os.path.join(OUT, "rubiks_cube.step"))
export_stl(assembly, os.path.join(OUT, "rubiks_cube.stl"))

# --- preview GLB: same assembly, sticker faces coloured ---
tmp_stl = os.path.join(OUT, "_cubie.stl")
export_stl(cubie, tmp_stl)
# process=False keeps the STL's 3 unique vertices per triangle, so per-face
# colours stay exact when written as glTF vertex colours
cm = trimesh.load(tmp_stl, force="mesh", process=False)
os.remove(tmp_stl)

cent = cm.triangles_center
nrm = cm.face_normals
floor = h - RECESS           # sticker floor plane
is_sticker = np.zeros(len(cm.faces), dtype=bool)
side = np.full(len(cm.faces), -1, dtype=int)   # axis*2 + (sign>0)
for axis in (0, 1, 2):
    for sign in (1, -1):
        mask = (np.abs(nrm[:, axis] - sign) < 1e-3) & (np.abs(cent[:, axis] - sign * floor) < 0.05)
        is_sticker |= mask
        side[mask] = axis * 2 + (0 if sign < 0 else 1)

plastic = np.array([26, 26, 26, 255], dtype=np.uint8)
all_v, all_f, all_c, vbase = [], [], [], 0
for i in range(3):
    for j in range(3):
        for k in range(3):
            if (i, j, k) == (1, 1, 1):
                continue
            outer = {0: (i == 0, i == 2), 1: (j == 0, j == 2), 2: (k == 0, k == 2)}
            col = np.tile(plastic, (len(cm.faces), 1))
            for f in np.nonzero(is_sticker)[0]:
                s = side[f]
                axis, pos = s // 2, (s % 2 == 1)
                if outer[axis][1 if pos else 0]:
                    r, g, b = colors[(axis, 1 if pos else -1)]
                    col[f] = (r, g, b, 255)
            all_v.append(cm.vertices + ((i - 1) * PITCH, (j - 1) * PITCH, (k - 1) * PITCH))
            all_f.append(cm.faces + vbase)
            all_c.append(np.repeat(col, 3, axis=0))   # 3 unique vertices per triangle
            vbase += len(cm.vertices)

glb = trimesh.Trimesh(np.vstack(all_v), np.vstack(all_f), process=False)
glb.visual.vertex_colors = np.vstack(all_c)
glb.export(os.path.join(OUT, "rubiks_cube.preview.glb"))
print("preview faces", len(glb.faces), "bounds", glb.bounds.round(3).tolist())

for f in ("rubiks_cube.step", "rubiks_cube.stl", "rubiks_cube.preview.glb"):
    p = os.path.join(OUT, f)
    print(f, os.path.getsize(p), "bytes")
