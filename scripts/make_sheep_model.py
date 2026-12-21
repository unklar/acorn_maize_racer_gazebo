#!/usr/bin/env python3
"""Build the animated sheep actor (models/acorn_sheep) from the human actor.

The sheep reuses the motion-capture animations of the human actor
(models/acorn_human_v0/meshes/{walk,stand}.dae):

* Its skeleton keeps every joint rotation of the human clips and only
  changes the bone offsets: the legs are scaled down to sheep size and a
  second pair of legs is attached at the front of the body.
* The hind legs play the human legs; the front legs play the same legs half a
  gait cycle later, so diagonal legs move together like in a real sheep walk.
* Neck, head and tail get small procedural motions on top (nodding while
  walking, grazing and chewing while standing).

The mesh is a low-poly, stylized sheep: a woolly body made of overlapping
spheres, a dark face with ears and eyes, thin dark legs with hooves and a
short tail.  Each part is skinned to its bone and blended at the joints.

Run from the package root to regenerate the model files:

    python3 scripts/make_sheep_model.py
"""
import json
import math
import os
import xml.etree.ElementTree as ET

import numpy as np

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
HUMAN = os.path.join(PKG, "models", "acorn_human_v0", "meshes")
OUT = os.path.join(PKG, "models", "acorn_sheep")
NS = "{http://www.collada.org/2005/11/COLLADASchema}"

LEG_SCALE = 0.42          # sheep leg length / human leg length
BODY_HALF = 0.30          # hip joints this far behind/ahead of the body center
HIP_WIDTH = 0.085         # extra lateral offset of the hip joints (m)

WOOL = (0.92, 0.90, 0.83)
WOOL_SHADE = (0.84, 0.81, 0.73)
FACE = (0.13, 0.11, 0.10)
HOOF = (0.05, 0.05, 0.05)
EAR_INNER = (0.55, 0.36, 0.33)
EYE = (0.02, 0.02, 0.02)

LEG_CHAINS = {
    # sheep chain: (human chain, forward offset sign, side)
    "L": (("LHipJoint", "LeftUpLeg", "LeftLeg", "LeftFoot", "LeftToeBase"),
          -1.0, 1.0),
    "R": (("RHipJoint", "RightUpLeg", "RightLeg", "RightFoot", "RightToeBase"),
          -1.0, -1.0),
}


# --------------------------------------------------------------------------
# Human clip loading
# --------------------------------------------------------------------------
def _floats(text):
    return np.array([float(v) for v in text.split()])


def load_human(path):
    root = ET.parse(path).getroot()
    scene = root.find(f"{NS}library_visual_scenes/{NS}visual_scene")
    rest = {}

    def walk(node, parent):
        if node.get("type") == "JOINT":
            rest[node.get("sid")] = (
                parent, _floats(node.find(f"{NS}matrix").text).reshape(4, 4))
            parent = node.get("sid")
        for child in node.findall(f"{NS}node"):
            walk(child, parent)

    for node in scene.findall(f"{NS}node"):
        walk(node, None)
    anims = {}
    for anim in root.iter(f"{NS}animation"):
        channel = anim.find(f"{NS}channel")
        if channel is None:
            continue
        joint = channel.get("target").split("/")[0]
        times = mats = None
        for src in anim.findall(f"{NS}source"):
            if src.get("id").endswith("-input"):
                times = _floats(src.find(f"{NS}float_array").text)
            elif src.get("id").endswith("-output"):
                mats = _floats(src.find(f"{NS}float_array").text).reshape(-1, 4, 4)
        anims[joint] = (times, mats)
    return rest, anims


# --------------------------------------------------------------------------
# Small math helpers
# --------------------------------------------------------------------------
def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    m = np.eye(4)
    m[0, 0], m[0, 2], m[2, 0], m[2, 2] = c, s, -s, c
    return m


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    m = np.eye(4)
    m[0, 0], m[0, 1], m[1, 0], m[1, 1] = c, -s, s, c
    return m


def trans(v):
    m = np.eye(4)
    m[:3, 3] = v
    return m


# --------------------------------------------------------------------------
# Skeleton
# --------------------------------------------------------------------------
class Skeleton:
    def __init__(self):
        self.parent = {}
        self.rest = {}
        self.order = []

    def add(self, name, parent, matrix):
        self.parent[name] = parent
        self.rest[name] = matrix
        self.order.append(name)

    def world(self, local=None):
        local = local or self.rest
        out = {}
        for name in self.order:
            parent = self.parent[name]
            out[name] = (out[parent] if parent else np.eye(4)) @ local[name]
        return out


def build_skeleton(human_rest):
    sk = Skeleton()
    hips = human_rest["Hips"][1].copy()
    sk.add("Hips", None, hips)
    r_hips = hips[:3, :3]

    def local_offset(world_vec):
        return r_hips.T @ np.asarray(world_vec, dtype=float)

    leg_offsets = {}
    for prefix, front in (("", False), ("F", True)):
        for side_key, (chain, _, side) in LEG_CHAINS.items():
            forward = BODY_HALF if front else -BODY_HALF
            offset = local_offset((forward, side * HIP_WIDTH, 0.0))
            parent = "Hips"
            for i, joint in enumerate(chain):
                m = human_rest[joint][1].copy()
                m[:3, 3] *= LEG_SCALE
                if i == 0:
                    m[:3, 3] += offset
                    leg_offsets[prefix + joint] = offset
                name = prefix + joint
                sk.add(name, parent, m)
                parent = name

    # Neck, head and tail use world-aligned frames (x forward, z up).
    neck_pivot = np.array([0.40, 0.0, 0.10])
    neck = np.eye(4)
    neck[:3, :3] = r_hips.T
    neck[:3, 3] = local_offset(neck_pivot)
    sk.add("Neck", "Hips", neck)
    sk.add("Head", "Neck", trans(NECK_DIR * NECK_LEN))
    tail = np.eye(4)
    tail[:3, :3] = r_hips.T
    tail[:3, 3] = local_offset((-0.47, 0.0, 0.10))
    sk.add("Tail", "Hips", tail)
    return sk, leg_offsets


NECK_RAISE = math.radians(48.0)
NECK_DIR = np.array([math.cos(NECK_RAISE), 0.0, math.sin(NECK_RAISE)])
NECK_LEN = 0.20
HEAD_DROP = math.radians(32.0)


# --------------------------------------------------------------------------
# Animation retargeting
# --------------------------------------------------------------------------
def retarget(skeleton, leg_offsets, human_rest, human_anims, front_shift,
             head_motion, tail_motion):
    times, _ = human_anims["Hips"]
    n = len(times)
    duration = times[-1]
    tracks = {}
    hips = human_anims["Hips"][1].copy()
    hips[:, :3, 3] *= LEG_SCALE
    tracks["Hips"] = hips
    shift = int(round(front_shift * (n - 1)))
    for prefix, front in (("", False), ("F", True)):
        for chain, _, _ in LEG_CHAINS.values():
            for i, joint in enumerate(chain):
                mats = human_anims[joint][1].copy()
                if front and shift:
                    # Frame n-1 repeats frame 0 of the next cycle.
                    idx = [(k + shift) % (n - 1) for k in range(n)]
                    mats = mats[idx]
                mats[:, :3, 3] *= LEG_SCALE
                if i == 0:
                    mats[:, :3, 3] += leg_offsets[prefix + joint]
                tracks[prefix + joint] = mats
    neck_rest = skeleton.rest["Neck"]
    head_rest = skeleton.rest["Head"]
    tail_rest = skeleton.rest["Tail"]
    neck, head, tail = [], [], []
    for t in times:
        u = t / duration
        neck_pitch, head_pitch, head_yaw = head_motion(u, t)
        neck.append(neck_rest @ rot_y(neck_pitch))
        head.append(head_rest @ rot_z(head_yaw) @ rot_y(head_pitch))
        tail.append(tail_rest @ rot_z(tail_motion(u, t)))
    tracks["Neck"] = np.array(neck)
    tracks["Head"] = np.array(head)
    tracks["Tail"] = np.array(tail)
    return times, tracks


def walk_head(u, t):
    # Two nods per gait cycle, in step with the front feet.
    nod = math.radians(5.0) * math.sin(4.0 * math.pi * u)
    return nod, math.radians(2.0) * math.sin(4.0 * math.pi * u + 0.8), 0.0


def stand_head(u, t):
    """Graze with the muzzle in the grass, look up once, graze again."""
    def smooth(a, b, x):
        x = min(1.0, max(0.0, (x - a) / (b - a)))
        return x * x * (3.0 - 2.0 * x)
    down = 1.0 - smooth(0.58, 0.68, u) + smooth(0.86, 0.97, u)
    neck = math.radians(-6.0) + down * math.radians(92.0)
    chew = down * math.radians(4.0) * math.sin(2.0 * math.pi * 3.0 * t)
    look = (1.0 - down) * math.radians(22.0) * math.sin(2.0 * math.pi * (u - 0.6) / 0.3)
    return neck, down * math.radians(30.0) + chew, look


def walk_tail(u, t):
    return math.radians(14.0) * math.sin(4.0 * math.pi * u)


def stand_tail(u, t):
    return math.radians(20.0) * math.sin(2.0 * math.pi * 2.0 * u) * \
        max(0.0, math.sin(2.0 * math.pi * u))


# --------------------------------------------------------------------------
# Mesh
# --------------------------------------------------------------------------
class MeshBuilder:
    def __init__(self, world_rest):
        self.world_rest = world_rest
        self.pos, self.nrm, self.weights = [], [], []
        self.tris = {}

    def _emit(self, material, verts, normals, weights, faces):
        base = len(self.pos)
        self.pos.extend(verts)
        self.nrm.extend(normals)
        self.weights.extend(weights)
        self.tris.setdefault(material, []).extend(
            (base + a, base + b, base + c) for a, b, c in faces)

    def ellipsoid(self, material, center, radii, bone, frame=None,
                  rings=7, segments=10, jitter=None, rng=None):
        """Ellipsoid in a bone frame (frame: 4x4 local transform in bone)."""
        frame = np.eye(4) if frame is None else frame
        bone_world = self.world_rest[bone]
        verts, normals, faces = [], [], []
        for i in range(rings + 1):
            th = math.pi * i / rings
            for j in range(segments):
                ph = 2.0 * math.pi * j / segments
                d = np.array([math.sin(th) * math.cos(ph),
                              math.sin(th) * math.sin(ph), math.cos(th)])
                scale = 1.0
                if jitter and rng is not None and 0 < i < rings:
                    scale += rng.uniform(-jitter, jitter)
                p = np.asarray(center) + d * np.asarray(radii) * scale
                nn = d / np.asarray(radii)
                nn /= np.linalg.norm(nn)
                pw = bone_world @ frame @ np.append(p, 1.0)
                nw = bone_world[:3, :3] @ frame[:3, :3] @ nn
                verts.append(pw[:3])
                normals.append(nw)
        for i in range(rings):
            for j in range(segments):
                a = i * segments + j
                b = i * segments + (j + 1) % segments
                c = a + segments
                d = b + segments
                if i > 0:
                    faces.append((a, b, d))
                if i < rings - 1:
                    faces.append((a, d, c))
        self._emit(material, verts, normals, [[(bone, 1.0)]] * len(verts), faces)

    def tube(self, material, p0, p1, r0, r1, bone, start_blend=None,
             end_blend=None, sides=8):
        """Tapered tube from world p0 to p1 bound to ``bone``.

        The end rings are shared half and half with the neighbouring bones
        so that the skin stays closed when a joint bends.
        """
        p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
        axis = p1 - p0
        length = np.linalg.norm(axis)
        axis /= length
        ref = np.array([0.0, 0.0, 1.0]) if abs(axis[2]) < 0.9 else \
            np.array([1.0, 0.0, 0.0])
        u = np.cross(axis, ref)
        u /= np.linalg.norm(u)
        v = np.cross(axis, u)
        verts, normals, weights, faces = [], [], [], []
        rings = 3
        for i in range(rings + 1):
            f = i / rings
            c = p0 + axis * length * f
            r = r0 + (r1 - r0) * f
            if i == 0 and start_blend:
                w = [(bone, 0.5), (start_blend, 0.5)]
            elif i == rings and end_blend:
                w = [(bone, 0.5), (end_blend, 0.5)]
            else:
                w = [(bone, 1.0)]
            for j in range(sides):
                a = 2.0 * math.pi * j / sides
                d = u * math.cos(a) + v * math.sin(a)
                verts.append(c + d * r)
                normals.append(d)
                weights.append(w)
        for i in range(rings):
            for j in range(sides):
                a = i * sides + j
                b = i * sides + (j + 1) % sides
                faces.append((a, b, b + sides))
                faces.append((a, b + sides, a + sides))
        # Caps.
        for end, ring, w, nrm in ((p0, 0, weights[0], -axis),
                                  (p1, rings, weights[-1], axis)):
            ci = len(verts)
            verts.append(end)
            normals.append(nrm)
            weights.append(w)
            for j in range(sides):
                a = ring * sides + j
                b = ring * sides + (j + 1) % sides
                faces.append((ci, b, a) if ring == 0 else (ci, a, b))
        self._emit(material, verts, normals, weights, faces)


def build_mesh(sk, world_rest):
    rng = np.random.default_rng(7)

    class _Rng:
        def uniform(self, a, b):
            return float(rng.uniform(a, b))

    jr = _Rng()
    mb = MeshBuilder(world_rest)
    hips_inv = np.linalg.inv(world_rest["Hips"])

    def hips_frame(p):
        """Frame in Hips space for a world-aligned point p (rest pose)."""
        f = np.eye(4)
        f[:3, :3] = world_rest["Hips"][:3, :3].T
        f[:3, 3] = (hips_inv @ np.append(p, 1.0))[:3]
        return f

    # Woolly body: a core ellipsoid plus a ring of wool puffs.
    body_c = np.array([0.0, 0.0, 0.11])
    mb.ellipsoid("wool", (0, 0, 0), (0.50, 0.26, 0.23), "Hips",
                 hips_frame(body_c), rings=9, segments=14, jitter=0.04, rng=jr)
    for i in range(26):
        a = 2.0 * math.pi * i / 13.0
        x = -0.40 + 0.80 * ((i * 0.618) % 1.0)
        lat = math.cos(a)
        up = math.sin(a)
        rx = 0.50 * math.sqrt(max(0.05, 1.0 - (x / 0.52) ** 2))
        p = body_c + np.array([x, 0.24 * lat * rx / 0.5, 0.21 * up * rx / 0.5 + 0.02])
        r = jr.uniform(0.09, 0.13)
        mb.ellipsoid("wool_shade" if i % 3 == 0 else "wool", (0, 0, 0),
                     (r, r * 0.95, r * 0.85), "Hips", hips_frame(p),
                     rings=5, segments=8, jitter=0.08, rng=jr)
    # Rump and chest puffs.
    for p, r in (((-0.44, 0.0, 0.10), 0.17), ((0.40, 0.0, 0.08), 0.18),
                 ((0.42, 0.0, 0.17), 0.14)):
        mb.ellipsoid("wool", (0, 0, 0), (r, r, r * 0.95), "Hips",
                     hips_frame(np.array(p)), rings=6, segments=10,
                     jitter=0.06, rng=jr)

    # Neck: wool sleeve along the neck bone.
    neck_frame = np.eye(4)
    for f, r in ((0.25, 0.14), (0.65, 0.12)):
        c = NECK_DIR * NECK_LEN * f
        frame = np.eye(4)
        frame[:3, 3] = c
        mb.ellipsoid("wool", (0, 0, 0), (r, r * 0.9, r), "Neck", frame,
                     rings=6, segments=10, jitter=0.05, rng=jr)

    # Head in the Head bone frame: snout points forward and down.
    head_dir = np.array([math.cos(HEAD_DROP), 0.0, -math.sin(HEAD_DROP)])

    def head_frame(offset, yaw=0.0, pitch=None):
        frame = rot_y(HEAD_DROP if pitch is None else pitch) @ rot_z(yaw)
        frame[:3, 3] = offset
        return frame

    mb.ellipsoid("face", (0.0, 0.0, 0.0), (0.15, 0.085, 0.09), "Head",
                 head_frame(head_dir * 0.10), rings=8, segments=12)
    mb.ellipsoid("face", (0.0, 0.0, 0.0), (0.06, 0.06, 0.055), "Head",
                 head_frame(head_dir * 0.22 + np.array([0, 0, -0.01])),
                 rings=6, segments=10)
    # Wool cap.
    mb.ellipsoid("wool", (0, 0, 0), (0.08, 0.08, 0.06), "Head",
                 head_frame(np.array([0.01, 0.0, 0.07])), rings=6,
                 segments=10, jitter=0.08, rng=jr)
    for side in (1.0, -1.0):
        # Ears stick out sideways and slightly down.
        ear = rot_z(side * math.radians(80.0)) @ rot_y(math.radians(25.0))
        ear[:3, 3] = (0.02, side * 0.09, 0.03)
        mb.ellipsoid("face", (0.06, 0.0, 0.0), (0.075, 0.035, 0.012), "Head",
                     ear, rings=5, segments=8)
        inner = ear.copy()
        inner[:3, 3] += ear[:3, :3] @ np.array([0.0, 0.0, 0.006])
        mb.ellipsoid("ear_inner", (0.06, 0.0, 0.0), (0.055, 0.022, 0.009),
                     "Head", inner, rings=4, segments=8)
        eye = np.eye(4)
        eye[:3, 3] = head_dir * 0.12 + np.array([0.0, side * 0.075, 0.035])
        mb.ellipsoid("eye", (0, 0, 0), (0.018, 0.012, 0.018), "Head", eye,
                     rings=4, segments=8)

    # Tail.
    tail = np.eye(4)
    tail[:3, 3] = (-0.05, 0.0, -0.06)
    mb.ellipsoid("wool", (0, 0, 0), (0.06, 0.055, 0.11), "Tail", tail,
                 rings=6, segments=8, jitter=0.08, rng=jr)

    # Legs: woolly thigh, thin dark lower leg, black hoof.
    for prefix in ("", "F"):
        for chain, _, _ in LEG_CHAINS.values():
            names = [prefix + j for j in chain]
            hip, knee, ankle, toe = (world_rest[n][:3, 3] for n in names[1:5])
            mb.tube("wool", hip + (0, 0, 0.06), knee + (0, 0, 0.03), 0.075,
                    0.05, names[1], sides=10)
            mb.tube("face", hip, knee, 0.04, 0.032, names[1],
                    end_blend=names[2])
            mb.tube("face", knee, ankle, 0.032, 0.026, names[2],
                    start_blend=names[1], end_blend=names[3])
            down = np.array([0.0, 0.0, -1.0])
            hoof_top = ankle + down * 0.005
            hoof_bot = ankle + down * 0.04 + (toe - ankle) * 0.25
            mb.tube("hoof", hoof_top, hoof_bot, 0.03, 0.036, names[3],
                    start_blend=names[2])
    return mb


# --------------------------------------------------------------------------
# COLLADA writer
# --------------------------------------------------------------------------
MATERIALS = {
    "wool": WOOL, "wool_shade": WOOL_SHADE, "face": FACE, "hoof": HOOF,
    "ear_inner": EAR_INNER, "eye": EYE,
}


def _fmt(values):
    return " ".join(f"{v:.6g}" for v in values)


def write_dae(path, sk, mb, times, tracks):
    E = ET.Element
    root = E("COLLADA", {"xmlns": "http://www.collada.org/2005/11/COLLADASchema",
                         "version": "1.4.1"})
    asset = ET.SubElement(root, "asset")
    contrib = ET.SubElement(asset, "contributor")
    ET.SubElement(contrib, "authoring_tool").text = \
        "acorn_maize_racer_gazebo/scripts/make_sheep_model.py"
    ET.SubElement(asset, "unit", {"name": "meter", "meter": "1"})
    ET.SubElement(asset, "up_axis").text = "Z_UP"

    effects = ET.SubElement(root, "library_effects")
    materials = ET.SubElement(root, "library_materials")
    for name, color in MATERIALS.items():
        eff = ET.SubElement(effects, "effect", {"id": f"{name}-effect"})
        tech = ET.SubElement(ET.SubElement(eff, "profile_COMMON"),
                             "technique", {"sid": "common"})
        lam = ET.SubElement(tech, "lambert")
        for key, col in (("emission", (0, 0, 0)), ("ambient", color),
                         ("diffuse", color)):
            ET.SubElement(ET.SubElement(lam, key), "color",
                          {"sid": key}).text = _fmt(col + (1.0,) if len(col) == 3 else col)
        mat = ET.SubElement(materials, "material",
                            {"id": f"{name}-material", "name": f"{name}-material"})
        ET.SubElement(mat, "instance_effect", {"url": f"#{name}-effect"})

    geoms = ET.SubElement(root, "library_geometries")
    geo = ET.SubElement(geoms, "geometry", {"id": "sheep-mesh", "name": "sheep"})
    mesh = ET.SubElement(geo, "mesh")

    def source(parent, sid, data, params, stride):
        src = ET.SubElement(parent, "source", {"id": sid})
        arr = ET.SubElement(src, "float_array",
                            {"id": f"{sid}-array", "count": str(len(data))})
        arr.text = _fmt(data)
        acc = ET.SubElement(ET.SubElement(src, "technique_common"), "accessor",
                            {"source": f"#{sid}-array",
                             "count": str(len(data) // stride),
                             "stride": str(stride)})
        for p in params:
            ET.SubElement(acc, "param", {"name": p, "type": "float"})

    pos = np.array(mb.pos).reshape(-1)
    nrm = np.array(mb.nrm)
    nrm = (nrm / np.linalg.norm(nrm, axis=1, keepdims=True)).reshape(-1)
    source(mesh, "sheep-mesh-positions", pos, "XYZ", 3)
    source(mesh, "sheep-mesh-normals", nrm, "XYZ", 3)
    verts = ET.SubElement(mesh, "vertices", {"id": "sheep-mesh-vertices"})
    ET.SubElement(verts, "input", {"semantic": "POSITION",
                                   "source": "#sheep-mesh-positions"})
    for name, tris in mb.tris.items():
        tri = ET.SubElement(mesh, "triangles",
                            {"material": name, "count": str(len(tris))})
        ET.SubElement(tri, "input", {"semantic": "VERTEX",
                                     "source": "#sheep-mesh-vertices",
                                     "offset": "0"})
        ET.SubElement(tri, "input", {"semantic": "NORMAL",
                                     "source": "#sheep-mesh-normals",
                                     "offset": "1"})
        ET.SubElement(tri, "p").text = " ".join(
            f"{i} {i}" for t in tris for i in t)

    world_rest = sk.world()
    joint_names = sk.order
    index = {n: i for i, n in enumerate(joint_names)}
    ctrls = ET.SubElement(root, "library_controllers")
    ctrl = ET.SubElement(ctrls, "controller", {"id": "sheep-skin", "name": "sheep"})
    skin = ET.SubElement(ctrl, "skin", {"source": "#sheep-mesh"})
    ET.SubElement(skin, "bind_shape_matrix").text = _fmt(np.eye(4).reshape(-1))
    jsrc = ET.SubElement(skin, "source", {"id": "sheep-skin-joints"})
    ET.SubElement(jsrc, "Name_array", {"id": "sheep-skin-joints-array",
                                       "count": str(len(joint_names))}).text = \
        " ".join(joint_names)
    acc = ET.SubElement(ET.SubElement(jsrc, "technique_common"), "accessor",
                        {"source": "#sheep-skin-joints-array",
                         "count": str(len(joint_names)), "stride": "1"})
    ET.SubElement(acc, "param", {"name": "JOINT", "type": "name"})
    inv_bind = np.concatenate([np.linalg.inv(world_rest[n]).reshape(-1)
                               for n in joint_names])
    bsrc = ET.SubElement(skin, "source", {"id": "sheep-skin-bind_poses"})
    ET.SubElement(bsrc, "float_array", {"id": "sheep-skin-bind_poses-array",
                                        "count": str(len(inv_bind))}).text = \
        _fmt(inv_bind)
    acc = ET.SubElement(ET.SubElement(bsrc, "technique_common"), "accessor",
                        {"source": "#sheep-skin-bind_poses-array",
                         "count": str(len(joint_names)), "stride": "16"})
    ET.SubElement(acc, "param", {"name": "TRANSFORM", "type": "float4x4"})
    weight_values, vcount, v = [], [], []
    for w in mb.weights:
        vcount.append(len(w))
        for bone, value in w:
            v.extend((index[bone], len(weight_values)))
            weight_values.append(value)
    wsrc = ET.SubElement(skin, "source", {"id": "sheep-skin-weights"})
    ET.SubElement(wsrc, "float_array", {"id": "sheep-skin-weights-array",
                                        "count": str(len(weight_values))}).text = \
        _fmt(weight_values)
    acc = ET.SubElement(ET.SubElement(wsrc, "technique_common"), "accessor",
                        {"source": "#sheep-skin-weights-array",
                         "count": str(len(weight_values)), "stride": "1"})
    ET.SubElement(acc, "param", {"name": "WEIGHT", "type": "float"})
    joints = ET.SubElement(skin, "joints")
    ET.SubElement(joints, "input", {"semantic": "JOINT",
                                    "source": "#sheep-skin-joints"})
    ET.SubElement(joints, "input", {"semantic": "INV_BIND_MATRIX",
                                    "source": "#sheep-skin-bind_poses"})
    vw = ET.SubElement(skin, "vertex_weights", {"count": str(len(mb.weights))})
    ET.SubElement(vw, "input", {"semantic": "JOINT",
                                "source": "#sheep-skin-joints", "offset": "0"})
    ET.SubElement(vw, "input", {"semantic": "WEIGHT",
                                "source": "#sheep-skin-weights", "offset": "1"})
    ET.SubElement(vw, "vcount").text = " ".join(map(str, vcount))
    ET.SubElement(vw, "v").text = " ".join(map(str, v))

    anims = ET.SubElement(root, "library_animations")
    for name in joint_names:
        mats = tracks[name]
        anim = ET.SubElement(anims, "animation", {"id": f"sheep_{name}_pose_matrix"})
        base = f"sheep_{name}_pose_matrix"
        src = ET.SubElement(anim, "source", {"id": f"{base}-input"})
        ET.SubElement(src, "float_array", {"id": f"{base}-input-array",
                                           "count": str(len(times))}).text = _fmt(times)
        acc = ET.SubElement(ET.SubElement(src, "technique_common"), "accessor",
                            {"source": f"#{base}-input-array",
                             "count": str(len(times)), "stride": "1"})
        ET.SubElement(acc, "param", {"name": "TIME", "type": "float"})
        src = ET.SubElement(anim, "source", {"id": f"{base}-output"})
        flat = np.asarray(mats).reshape(-1)
        ET.SubElement(src, "float_array", {"id": f"{base}-output-array",
                                           "count": str(len(flat))}).text = _fmt(flat)
        acc = ET.SubElement(ET.SubElement(src, "technique_common"), "accessor",
                            {"source": f"#{base}-output-array",
                             "count": str(len(times)), "stride": "16"})
        ET.SubElement(acc, "param", {"name": "TRANSFORM", "type": "float4x4"})
        src = ET.SubElement(anim, "source", {"id": f"{base}-interpolation"})
        ET.SubElement(src, "Name_array", {"id": f"{base}-interpolation-array",
                                          "count": str(len(times))}).text = \
            " ".join(["LINEAR"] * len(times))
        acc = ET.SubElement(ET.SubElement(src, "technique_common"), "accessor",
                            {"source": f"#{base}-interpolation-array",
                             "count": str(len(times)), "stride": "1"})
        ET.SubElement(acc, "param", {"name": "INTERPOLATION", "type": "name"})
        sampler = ET.SubElement(anim, "sampler", {"id": f"{base}-sampler"})
        for sem, suffix in (("INPUT", "input"), ("OUTPUT", "output"),
                            ("INTERPOLATION", "interpolation")):
            ET.SubElement(sampler, "input", {"semantic": sem,
                                             "source": f"#{base}-{suffix}"})
        ET.SubElement(anim, "channel", {"source": f"#{base}-sampler",
                                        "target": f"{name}/transform"})

    scenes = ET.SubElement(root, "library_visual_scenes")
    scene = ET.SubElement(scenes, "visual_scene", {"id": "Scene", "name": "Scene"})
    armature = ET.SubElement(scene, "node", {"id": "sheep_armature", "type": "NODE"})
    nodes = {}
    for name in joint_names:
        parent = sk.parent[name]
        parent_el = nodes[parent] if parent else armature
        node = ET.SubElement(parent_el, "node", {"id": name, "name": name,
                                                 "sid": name, "type": "JOINT"})
        ET.SubElement(node, "matrix", {"sid": "transform"}).text = \
            _fmt(sk.rest[name].reshape(-1))
        nodes[name] = node
    holder = ET.SubElement(scene, "node", {"id": "sheep", "type": "NODE"})
    inst = ET.SubElement(holder, "instance_controller", {"url": "#sheep-skin"})
    ET.SubElement(inst, "skeleton").text = "#Hips"
    tech = ET.SubElement(ET.SubElement(inst, "bind_material"), "technique_common")
    for name in MATERIALS:
        ET.SubElement(tech, "instance_material",
                      {"symbol": name, "target": f"#{name}-material"})
    ET.SubElement(ET.SubElement(root, "scene"), "instance_visual_scene",
                  {"url": "#Scene"})
    ET.indent(root, space=" ")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)


def skinned_min_z(sk, mb, tracks, frame):
    """Lowest vertex of the mesh when Gazebo plays ``frame``.

    Gazebo keeps the root joint (Hips) at its rest transform and the actor
    origin; the other joints follow the clip.
    """
    local = {n: tracks[n][frame] for n in sk.order}
    local["Hips"] = sk.rest["Hips"]
    posed = sk.world(local)
    rest = sk.world()
    skin = {n: posed[n] @ np.linalg.inv(rest[n]) for n in sk.order}
    best = float("inf")
    for p, weights in zip(mb.pos, mb.weights):
        v = np.append(p, 1.0)
        z = sum(w * (skin[b] @ v)[2] for b, w in weights)
        best = min(best, z)
    return best


def walk_cycle(times, tracks):
    """Return (cycle duration s, forward distance per cycle m)."""
    hips = tracks["Hips"]
    return float(times[-1]), float(hips[-1][0, 3] - hips[0][0, 3])


def main():
    walk_rest, walk_anims = load_human(os.path.join(HUMAN, "walk.dae"))
    _, stand_anims = load_human(os.path.join(HUMAN, "stand.dae"))
    sk, offsets = build_skeleton(walk_rest)
    world_rest = sk.world()
    mb = build_mesh(sk, world_rest)
    walk = retarget(sk, offsets, walk_rest, walk_anims, 0.5, walk_head, walk_tail)
    stand = retarget(sk, offsets, walk_rest, stand_anims, 0.35, stand_head,
                     stand_tail)
    # The standing sheep stays on the spot: drop the human weight shift.
    stand_hips = stand[1]["Hips"]
    stand_hips[:, :2, 3] = stand_hips[0, :2, 3]
    write_dae(os.path.join(OUT, "meshes", "walk.dae"), sk, mb, *walk)
    write_dae(os.path.join(OUT, "meshes", "stand.dae"), sk, mb, *stand)
    duration, distance = walk_cycle(*walk)
    # Put the hooves on the ground: the actor origin (Hips joint) sits this
    # high above the terrain.  Use the median of the per-frame lowest point
    # so stance feet touch the grass while swinging feet lift off.
    frames = range(0, len(walk[0]), 4)
    lows = sorted(skinned_min_z(sk, mb, walk[1], f) for f in frames)
    origin_z = -lows[len(lows) // 2] + 0.005
    meta = {
        "origin_z": round(origin_z, 4),
        "walk_cycle_time": round(duration, 4),
        "walk_cycle_distance": round(distance, 4),
        "length": 1.25,
        "width": 0.55,
        "height": 0.80,
        "animations": ["walk", "stand"],
    }
    with open(os.path.join(OUT, "sheep.json"), "w", encoding="utf-8") as f:
        json.dump(meta, f, indent=2)
        f.write("\n")
    print(f"sheep: {len(mb.pos)} vertices, "
          f"{sum(len(t) for t in mb.tris.values())} triangles, "
          f"{len(sk.order)} joints")
    print(json.dumps(meta))


if __name__ == "__main__":
    main()
