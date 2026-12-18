"""Procedural low-poly vegetative maize, written directly to OBJ/MTL.

No Blender dependency: the launch-time field generator uses this module to
build height-dependent plant variants straight into the field cache.
"""
import math
import os
import random
import shutil

LEAF = 0
STALK = 1
DIRT = 2

MATERIALS = (
    ("MaizeLeaf", "leaf.png"),
    ("MaizeStalk", "stalk.png"),
    ("FieldDirt", "dirt.jpg"),
)


class Builder:
    def __init__(self):
        self.verts = []
        self.faces = []
        self.uvs = []
        self.mats = []

    def v(self, p):
        self.verts.append((p[0], p[1], p[2]))
        return len(self.verts) - 1

    def tri(self, a, b, c, uva, uvb, uvc, mat):
        self.faces.append((a, b, c))
        self.uvs.extend((uva, uvb, uvc))
        self.mats.append(mat)

    def quad(self, a, b, c, d, uva, uvb, uvc, uvd, mat):
        self.tri(a, b, c, uva, uvb, uvc, mat)
        self.tri(a, c, d, uva, uvc, uvd, mat)

    def write_obj(self, obj_path, mtl_path):
        os.makedirs(os.path.dirname(obj_path), exist_ok=True)
        name = os.path.splitext(os.path.basename(obj_path))[0]
        has_vt = any(u != (0, 0) for u in self.uvs)
        # smooth per-vertex normals
        normals = [[0.0, 0.0, 0.0] for _ in self.verts]
        for face in self.faces:
            a, b, c = (self.verts[face[0]], self.verts[face[1]], self.verts[face[2]])
            ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
            vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
            nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
            for idx in face:
                normals[idx][0] += nx
                normals[idx][1] += ny
                normals[idx][2] += nz
        for n in normals:
            ln = math.sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]) or 1.0
            n[0] /= ln
            n[1] /= ln
            n[2] /= ln
        with open(obj_path, "w") as f:
            f.write("# procedural maize\n")
            f.write(f"mtllib {os.path.basename(mtl_path)}\n")
            for p in self.verts:
                f.write(f"v {p[0]:.6f} {p[1]:.6f} {p[2]:.6f}\n")
            if has_vt:
                for u in self.uvs:
                    f.write(f"vt {u[0]:.6f} {u[1]:.6f}\n")
            for n in normals:
                f.write(f"vn {n[0]:.6f} {n[1]:.6f} {n[2]:.6f}\n")
            f.write("s 1\n")
            current = None
            for i, face in enumerate(self.faces):
                m = self.mats[i]
                if m != current:
                    f.write(f"usemtl {MATERIALS[m][0]}\n")
                    current = m
                if has_vt:
                    j = i * 3
                    f.write("f " + " ".join(
                        f"{face[k] + 1}/{j + k + 1}/{face[k] + 1}" for k in range(3)) + "\n")
                else:
                    f.write("f " + " ".join(
                        f"{face[k] + 1}//{face[k] + 1}" for k in range(3)) + "\n")
        tex_dir = os.path.abspath(os.path.join(os.path.dirname(mtl_path), "textures"))
        with open(mtl_path, "w") as f:
            f.write("# procedural maize materials\n")
            for mname, tex in MATERIALS:
                f.write(f"\nnewmtl {mname}\nNs 200\nKa 1 1 1\n"
                        f"Ks 0.5 0.5 0.5\nKe 0 0 0\nNi 1.5\nd 1\nillum 2\n"
                        f"map_Kd {os.path.join(tex_dir, tex)}\n")


def add_leaf(b, mat, base, azimuth, length, width, pitch0, tip_drop,
             nseg=8, lean=0.0, midrib=0.0025, edge_drop=0.0015):
    ca, sa = math.cos(azimuth), math.sin(azimuth)
    a = math.tan(pitch0)
    bcoef = (a + tip_drop / length)
    rows = []
    for i in range(nseg):
        s = i / (nseg - 1.0)
        x = s * length
        z = length * (a * s - bcoef * s * s)
        w = width * (0.80 + 0.20 * math.sin(math.pi * s)) * (1.0 - s) ** 0.38
        w = max(w, 0.005)
        y0 = lean * math.sin(math.pi * s) * (0.30 + 0.70 * s)
        tw = 0.14 * s
        dy = math.cos(tw)
        dz = math.sin(tw) * 0.25
        row = []
        for side in (-1.0, 0.0, 1.0):
            off = side * w * 0.5
            ly = off * dy
            lz = (-edge_drop if side else midrib) + off * dz
            row.append(b.v((base[0] + ca * x - sa * (y0 + ly),
                            base[1] + sa * x + ca * (y0 + ly),
                            base[2] + z + lz)))
        rows.append(row)
    tip = b.v((base[0] + ca * length - sa * lean * 0.5,
               base[1] + sa * length + ca * lean * 0.5,
               base[2] - tip_drop))
    front = []
    for i in range(nseg - 1):
        L0, C0, R0 = rows[i]
        L1, C1, R1 = rows[i + 1]
        v0 = i / (nseg - 1.0)
        v1 = (i + 1) / (nseg - 1.0)
        front.append((L0, C0, C1, (0, v0), (0.5, v0), (0.5, v1)))
        front.append((L0, C1, L1, (0, v0), (0.5, v1), (0, v1)))
        front.append((C0, R0, R1, (0.5, v0), (1, v0), (1, v1)))
        front.append((C0, R1, C1, (0.5, v0), (1, v1), (0.5, v1)))
    L, C, R = rows[-1]
    front.append((L, C, tip, (0, 1), (0.5, 1), (0.5, 1)))
    front.append((C, R, tip, (0.5, 1), (1, 1), (0.5, 1)))
    for a0, b0, c0, ua, ub, uc in front:
        b.tri(a0, b0, c0, ua, ub, uc, mat)
    back = {}
    for a0, b0, c0, ua, ub, uc in front:
        for idx in (a0, b0, c0):
            if idx not in back:
                back[idx] = b.v(b.verts[idx])
        b.tri(back[c0], back[b0], back[a0], uc, ub, ua, mat)


def add_tube(b, mat, z0, z1, r0, r1, sides=8, nseg=4, xoff=0.0, yoff=0.0):
    rings = []
    for i in range(nseg + 1):
        t = i / nseg
        z = z0 + (z1 - z0) * t
        r = r0 + (r1 - r0) * t
        ring = []
        for k in range(sides):
            a = 2 * math.pi * k / sides
            ring.append(b.v((xoff + r * math.cos(a), yoff + r * math.sin(a), z)))
        rings.append(ring)
    for i in range(nseg):
        for k in range(sides):
            k2 = (k + 1) % sides
            u0, u1 = k / sides, (k + 1) / sides
            v0, v1 = i / nseg, (i + 1) / nseg
            b.quad(rings[i][k], rings[i][k2], rings[i + 1][k2], rings[i + 1][k],
                   (u0, v0), (u1, v0), (u1, v1), (u0, v1), mat)
    c0 = b.v((xoff, yoff, z0))
    c1 = b.v((xoff, yoff, z1))
    for k in range(sides):
        k2 = (k + 1) % sides
        b.tri(c0, rings[0][k2], rings[0][k], (0.5, 0.5), (0, 0), (1, 0), mat)
        b.tri(c1, rings[-1][k], rings[-1][k2], (0.5, 0.5), (0, 0), (1, 0), mat)


def add_mound(b, radius, height, sides=10):
    rings = []
    n = 3
    for i in range(n + 1):
        t = i / n
        r = radius * (1.0 - t) ** 1.4 + 0.025
        z = height * t
        ring = []
        for k in range(sides):
            a = 2 * math.pi * k / sides
            ring.append(b.v((r * math.cos(a), r * math.sin(a), z)))
        rings.append(ring)
    for i in range(n):
        for k in range(sides):
            k2 = (k + 1) % sides
            b.quad(rings[i][k], rings[i][k2], rings[i + 1][k2], rings[i + 1][k],
                   (k / sides, i / n), ((k + 1) / sides, i / n),
                   ((k + 1) / sides, (i + 1) / n), (k / sides, (i + 1) / n), DIRT)


def variant_params(height, seed):
    rng = random.Random(seed)
    return {
        "H": height,
        "hsplit": rng.uniform(0.075, 0.10),
        "leaves": rng.randint(14, 18),
        "leaf_start": rng.uniform(0.075, 0.14),
        "leaf_end": rng.uniform(0.88, 0.93),
        "leaf_len": rng.uniform(1.00, 1.24) * (height / 2.2),
        "leaf_w": rng.uniform(0.090, 0.120),
        "pitch_low": rng.uniform(0.95, 1.18),
        "pitch_high": rng.uniform(0.68, 0.86),
        "tassel": 0.0,
        "tassel_spread": 0.0,
        "cobs": 0,
        "rbase": rng.uniform(0.019, 0.025),
        "lean": rng.uniform(-0.025, 0.025),
        "seed": seed,
    }


def build_plant(p, mound=True, mound_radius=0.16, mound_height=0.055):
    h = p["H"]
    hs = p["hsplit"]
    rng = random.Random(p["seed"] + 3)
    base_stalk = Builder()
    base_leaf = Builder()
    base_dirt = Builder()
    upper_stalk = Builder()
    upper_leaf = Builder()

    add_tube(base_stalk, STALK, 0.0, hs, p["rbase"], p["rbase"] * 0.95,
             sides=8, nseg=2)
    add_tube(upper_stalk, STALK, hs, h, p["rbase"] * 0.95, 0.009,
             sides=8, nseg=8)
    add_tube(base_stalk, STALK, hs - 0.008, hs + 0.022,
             p["rbase"] * 1.18, p["rbase"] * 1.10, sides=8, nseg=1)
    for i in range(3):
        z = h * (0.32 + 0.22 * i)
        stem = upper_stalk if z >= hs else base_stalk
        rloc = p["rbase"] + (0.009 - p["rbase"]) * (z / h)
        add_tube(stem, STALK, z, z + 0.006, rloc * 1.06, rloc * 1.06,
                 sides=8, nseg=1)
    n = p["leaves"]
    leaf_start = p["leaf_start"]
    leaf_end = p["leaf_end"]
    pitch_low = p["pitch_low"]
    pitch_high = p["pitch_high"]
    for i in range(n):
        t = i / max(1, n - 1)
        z = h * (leaf_start + (leaf_end - leaf_start) * t)
        az = math.radians(i * 137.5 + p["seed"] * 23.0)
        L = p["leaf_len"] * (1.0 - 0.32 * t) * rng.uniform(0.92, 1.08)
        W = p["leaf_w"] * (1.0 - 0.14 * t) * rng.uniform(0.92, 1.08)
        pitch = pitch_low + (pitch_high - pitch_low) * t
        tipdrop = min(L * (0.58 - 0.28 * t) * rng.uniform(0.9, 1.1),
                      max(0.02, z - 0.06))
        leaves = base_leaf if z < hs else upper_leaf
        x = p["lean"] * (z / h) ** 2
        add_leaf(leaves, LEAF, (x, 0.0, z), az, L, W, pitch, tipdrop,
                 nseg=8, lean=0.03 * (0.3 + 0.7 * t))
    add_tube(upper_stalk, STALK, h - 0.01, h + 0.09,
             0.010, 0.0015, sides=6, nseg=2)
    for j in range(4):
        az = math.radians(j * 91.0 + p["seed"] * 37.0)
        add_leaf(upper_leaf, LEAF, (p["lean"], 0.0, h - 0.035), az,
                 0.26 + 0.03 * j, 0.050, 1.10, 0.10, nseg=5,
                 lean=0.01, midrib=0.002, edge_drop=0.001)
    if mound:
        add_mound(base_dirt, radius=mound_radius * (1.0 + 0.12 * rng.random()),
                  height=mound_height)
    return {
        "base_stalk": base_stalk,
        "base_leaf": base_leaf,
        "base_dirt": base_dirt,
        "upper_stalk": upper_stalk,
        "upper_leaf": upper_leaf,
    }


def write_variant(outdir, name, height, seed, textures_dir, mound=True,
                  mound_radius=0.16, mound_height=0.055):
    os.makedirs(os.path.join(outdir, "meshes", "textures"), exist_ok=True)
    parts = build_plant(variant_params(height, seed), mound=mound,
                        mound_radius=mound_radius,
                        mound_height=mound_height)
    for part_name, builder in parts.items():
        if not builder.faces:
            continue
        mtl = "base.mtl" if part_name.startswith("base_") else "upper.mtl"
        builder.write_obj(
            os.path.join(outdir, "meshes", part_name + ".obj"),
            os.path.join(outdir, "meshes", mtl),
        )
    tex = os.path.join(outdir, "meshes", "textures")
    for f in ("leaf.png", "stalk.png", "dirt.jpg"):
        src = os.path.join(textures_dir, f)
        if os.path.exists(src):
            shutil.copyfile(src, os.path.join(tex, f))
    return height
