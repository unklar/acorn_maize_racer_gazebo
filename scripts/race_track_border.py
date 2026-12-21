"""Rendering, lidar-visible and physically reactive maize border.

Border plants are drawn as individual visuals inside one static model (fast in
rendering and lidar), and a lightweight world plugin simulates stem bending,
spring return and break-over when the robot pushes into the border.  A static
collision wall along the inner border row gives the border real physical
resistance on the robot.
"""
import math
import os
import random
import shutil
import xml.etree.ElementTree as ET
from xml.sax.saxutils import escape

import generate_maize_field as gm
import maize_geometry as mg
from race_track_geometry import Mesh, lateral_point


def _in_clear_zone(s, start_s, finish_s, clear):
    return clear > 0.0 and (
        abs(s - start_s) <= clear or abs(s - finish_s) <= clear)


def _builder_normals(builder):
    normals = [[0.0, 0.0, 0.0] for _ in builder.verts]
    for a, b, c in builder.faces:
        va, vb, vc = builder.verts[a], builder.verts[b], builder.verts[c]
        ux, uy, uz = vb[0] - va[0], vb[1] - va[1], vb[2] - va[2]
        vx, vy, vz = vc[0] - va[0], vc[1] - va[1], vc[2] - va[2]
        nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
        for idx in (a, b, c):
            normals[idx][0] += nx
            normals[idx][1] += ny
            normals[idx][2] += nz
    for n in normals:
        length = math.sqrt(n[0] ** 2 + n[1] ** 2 + n[2] ** 2) or 1.0
        n[0] /= length
        n[1] /= length
        n[2] /= length
    return normals


def _build_plant_builders(height, seed, args):
    p = mg.variant_params(height, seed)
    leaf, stalk = mg.Builder(), mg.Builder()
    rbase = p["rbase"]
    nseg = max(2, args.border_leaf_segments)
    mg.add_tube(stalk, mg.STALK, 0.0, height, rbase, 0.009,
                sides=5, nseg=max(4, nseg + 1))
    leaf_rng = random.Random(seed + 9)
    n_leaves = max(2, args.border_leaf_count)
    for j in range(n_leaves):
        u = j / max(1, n_leaves - 1)
        z = height * (0.12 + 0.78 * u)
        az = math.radians(j * 137.5 + seed * 23.0)
        length = p["leaf_len"] * (1.0 - 0.24 * u) * leaf_rng.uniform(0.9, 1.1)
        width = p["leaf_w"] * (1.0 - 0.12 * u) * leaf_rng.uniform(0.9, 1.1)
        pitch = 1.04 - 0.32 * u
        tip = min(length * (0.50 - 0.20 * u), max(0.03, z - 0.05))
        mg.add_leaf(leaf, mg.LEAF, (p["lean"] * (z / height) ** 2, 0.0, z),
                    az, length, width, pitch, tip, nseg=nseg, lean=0.02)
    for j in range(3):
        az = math.radians(j * 120.0 + seed * 17.0)
        mg.add_leaf(leaf, mg.LEAF, (p["lean"], 0.0, height - 0.03),
                    az, 0.22, 0.045, 1.12, 0.08,
                    nseg=max(2, nseg - 1), lean=0.008)
    return leaf, stalk


def _write_combined_plant(path, leaf, stalk, leaf_normals, stalk_normals,
                          mtllib):
    """Write leaf faces first so rmagine's first-submesh loader sees leaves."""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    verts, normals, uvs, faces = [], [], [], []

    def append(builder, bnormals, material):
        base = len(verts)
        for v in builder.verts:
            verts.append(v)
        for n in bnormals:
            normals.append(n)
        for fi, (a, b, c) in enumerate(builder.faces):
            tbase = len(uvs)
            for k in range(3):
                uvs.append(builder.uvs[fi * 3 + k])
            faces.append((((base + a, base + b, base + c),
                           (tbase, tbase + 1, tbase + 2)), material))

    append(leaf, leaf_normals, "MaizeLeaf")
    append(stalk, stalk_normals, "MaizeStalk")
    with open(path, "w", encoding="utf-8") as f:
        f.write("# combined border maize plant\n")
        f.write(f"mtllib {mtllib}\n")
        for x, y, z in verts:
            f.write(f"v {x:.5f} {y:.5f} {z:.6f}\n")
        for u, v in uvs:
            f.write(f"vt {u:.5f} {v:.5f}\n")
        for x, y, z in normals:
            f.write(f"vn {x:.5f} {y:.5f} {z:.5f}\n")
        current = None
        for (vi, ti), material in faces:
            if material != current:
                current = material
                f.write(f"usemtl {material}\n")
            a, b, c = vi
            ua, ub, uc = ti
            f.write(f"f {a+1}/{ua+1}/{a+1} {b+1}/{ub+1}/{b+1} "
                    f"{c+1}/{uc+1}/{c+1}\n")


def build_border_variants(field_dir, args, rng):
    count = max(1, args.border_variants)
    variants = []
    for i in range(count):
        t = i / max(1, count - 1) if count > 1 else 0.5
        height = args.border_height_min + (
            args.border_height_max - args.border_height_min) * t
        seed = rng.randint(1, 2 ** 31 - 1)
        leaf, stalk = _build_plant_builders(height, seed, args)
        name = f"border_maize_var_{i:02d}"
        mesh_dir = os.path.join(field_dir, name, "meshes")
        tex_dir = os.path.join(mesh_dir, "textures")
        os.makedirs(tex_dir, exist_ok=True)
        for tex in ("leaf.png", "stalk.png"):
            src = os.path.join(args.package_share, "textures", tex)
            if os.path.exists(src):
                shutil.copyfile(src, os.path.join(tex_dir, tex))
        with open(os.path.join(mesh_dir, "plant.mtl"), "w", encoding="utf-8") as f:
            for mat, tex in (("MaizeLeaf", "leaf.png"),
                             ("MaizeStalk", "stalk.png")):
                f.write(f"newmtl {mat}\nNs 200\nKa 1 1 1\nKs 0.5 0.5 0.5\n"
                        "Ke 0 0 0\nNi 1.5\nd 1\nillum 2\n"
                        f"map_Kd {os.path.abspath(os.path.join(tex_dir, tex))}\n\n")
        _write_combined_plant(
            os.path.join(mesh_dir, "plant.obj"), leaf, stalk,
            _builder_normals(leaf), _builder_normals(stalk), "plant.mtl")
        variants.append({"name": name, "height": height})
    return variants


def add_maize_border(world, field_dir, track, args, height, seed):
    rows = max(0, int(args.border_rows))
    if rows <= 0:
        return 0
    rng = random.Random(seed + 8801)
    variants = build_border_variants(field_dir, args, rng)
    placement_rng = random.Random(seed + 9901)
    clear = max(0.0, args.border_clear_zone)
    spacing = max(0.25, args.border_spacing)
    s_min, s_max = -track.lead_in, track.length + track.run_off
    lat_base = args.track_width * 0.5 + args.border_offset
    physics = str(args.border_physics_mode).lower() != "visual"

    model = ET.SubElement(world, "model", {"name": "maize_border"})
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", {"name": "link"})
    records = []
    plant_count = 0
    for row in range(rows):
        offset = lat_base + row * args.border_row_spacing
        for side in (-1.0, 1.0):
            s = s_min + 0.3 + placement_rng.uniform(0.0, spacing * 0.6)
            while s <= s_max:
                if _in_clear_zone(s, 0.0, track.length, clear):
                    s += spacing
                    continue
                lat = side * offset + placement_rng.uniform(-0.12, 0.12)
                state = track.pose(s)
                x = state["x"] + state["nx"] * lat
                y = state["y"] + state["ny"] * lat
                z = height(x, y) + 0.003
                yaw = placement_rng.uniform(0.0, 2.0 * math.pi)
                variant = placement_rng.choice(variants)
                vname = f"border_plant_{plant_count:05d}"
                vis = ET.SubElement(link, "visual", {"name": vname})
                ET.SubElement(vis, "cast_shadows").text = "true"
                ET.SubElement(vis, "pose").text = (
                    f"{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.5f}")
                geo = ET.SubElement(vis, "geometry")
                ET.SubElement(ET.SubElement(geo, "mesh"), "uri").text = (
                    f"model://{variant['name']}/meshes/plant.obj")
                records.append((x, y, z, yaw, variant["height"], vname))
                plant_count += 1
                # Keep the spacing along the row itself: rows on the inside
                # of a curve are shorter than the centerline, outside rows
                # longer.
                stretch = 1.0 - track.curvature(s) * side * offset
                s += spacing / max(0.35, stretch)

    if physics:
        wall = Mesh()
        thickness = 0.16
        for i in range(len(track.s_values) - 1):
            s0, s1 = track.s_values[i], track.s_values[i + 1]
            if _in_clear_zone(0.5 * (s0 + s1), 0.0, track.length, clear):
                continue
            p0, p1 = track.pose(s0), track.pose(s1)
            for side in (-1.0, 1.0):
                inner = side * (lat_base - thickness * 0.5)
                outer = side * (lat_base + thickness * 0.5)
                a0 = lateral_point(p0, inner, height, 0.05)
                b0 = lateral_point(p1, inner, height, 0.05)
                c0 = lateral_point(p1, inner, height, 1.12)
                d0 = lateral_point(p0, inner, height, 1.12)
                wall.add_quad([a0, d0, c0, b0], normals=[(0, 0, 1)] * 4)
                a1 = lateral_point(p0, outer, height, 0.05)
                b1 = lateral_point(p1, outer, height, 0.05)
                c1 = lateral_point(p1, outer, height, 1.12)
                d1 = lateral_point(p0, outer, height, 1.12)
                wall.add_quad([b1, c1, d1, a1], normals=[(0, 0, 1)] * 4)
                wall.add_quad([d0, c0, c1, d1], normals=[(0, 0, 1)] * 4)
        wall_path = os.path.join(field_dir, "maize_border",
                                 "meshes", "border_collision.obj")
        wall.write(wall_path)
        col = ET.SubElement(link, "collision", {"name": "border_collision"})
        geo = ET.SubElement(col, "geometry")
        ET.SubElement(ET.SubElement(geo, "mesh"), "uri").text = (
            "model://maize_border/meshes/border_collision.obj")
        meta_path = os.path.join(field_dir, "border_plants.txt")
        with open(meta_path, "w", encoding="utf-8") as f:
            for rec in records:
                f.write(" ".join(
                    [f"{rec[0]:.5f}", f"{rec[1]:.5f}", f"{rec[2]:.5f}",
                     f"{rec[3]:.5f}", f"{rec[4]:.5f}", rec[5]]) + "\n")
        plugin = ET.SubElement(world, "plugin", {
            "filename": "libacorn_race_maize_border.so",
            "name": "acorn::RaceMaizeBorder"})
        ET.SubElement(plugin, "plants_file").text = escape(
            os.path.abspath(meta_path))
        ET.SubElement(plugin, "robot_model").text = "acorn"
        ET.SubElement(plugin, "robot_link").text = "base_footprint"
        ET.SubElement(plugin, "bend_threshold").text = (
            f"{args.threshold:.4f}")
        ET.SubElement(plugin, "stiffness").text = (
            f"{args.plant_stiffness:.4f}")
        ET.SubElement(plugin, "damping").text = (
            f"{args.plant_damping:.4f}")
        ET.SubElement(plugin, "interaction_radius").text = (
            f"{args.border_interaction_radius:.4f}")
    return plant_count
