#!/usr/bin/env python3
"""Generate a reproducible, dynamic maize field world for acorn_maize_racer_gazebo.

The launch file passes every field parameter; the generator caches the result
under <cache_dir>/<parameter-hash>/ and prints a one-line JSON summary with the
world path.  All geometry, terrain, rows, barriers, sky and wind are derived
from the single seed.
"""
import argparse
import hashlib
import json
import math
import os
import random
import shutil
import sys
import xml.etree.ElementTree as ET

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import maize_geometry as mg
import maize_models as mm
from lidar_backend import (
    DEFAULT_LIDAR_BACKEND,
    LIDAR_BACKENDS,
    configure_world,
)

VERSION = 32


def bool_arg(v):
    return str(v).lower() not in ("0", "false", "no", "off", "")


def parse_args():
    p = argparse.ArgumentParser()
    p.add_argument("--seed", type=int, default=42)
    p.add_argument("--num-rows", type=int, default=6)
    p.add_argument("--row-width-min", type=float, default=1.0)
    p.add_argument("--row-width-max", type=float, default=1.0)
    p.add_argument("--plant-spacing-min", type=float, default=0.5)
    p.add_argument("--plant-spacing-max", type=float, default=0.9)
    p.add_argument("--height-min", type=float, default=1.8)
    p.add_argument("--height-max", type=float, default=2.6)
    p.add_argument("--row-length-min", type=float, default=10.0)
    p.add_argument("--row-length-max", type=float, default=10.0)
    p.add_argument("--curve-enable", default="true")
    p.add_argument("--curve-amplitude", type=float, default=0.45)
    p.add_argument("--curve-wavelength", type=float, default=9.0)
    p.add_argument("--curve-harmonics", type=int, default=2)
    p.add_argument("--terrain-amplitude", type=float, default=0.06)
    p.add_argument("--terrain-wavelength", type=float, default=6.0)
    p.add_argument("--terrain-roughness", type=int, default=3)
    p.add_argument("--terrain-resolution", type=float, default=1.0)
    p.add_argument("--ground-texture", default="dirt", choices=("dirt", "grass"))
    p.add_argument("--ground-texture-scale", type=float, default=3.0)
    p.add_argument("--dirt-piles", default="true")
    p.add_argument("--dirt-pile-radius", type=float, default=0.16)
    p.add_argument("--dirt-pile-height", type=float, default=0.055)
    p.add_argument("--wind-speed", type=float, default=1.2)
    p.add_argument("--wind-direction", type=float, default=0.0)
    p.add_argument("--wind-gust-amplitude", type=float, default=0.25)
    p.add_argument("--wind-gust-period", type=float, default=8.0)
    p.add_argument("--wind-noise", type=float, default=0.05)
    p.add_argument("--wind-force-scale", type=float, default=2.0)
    p.add_argument("--physics-step", type=float, default=0.008)
    p.add_argument("--lidar-map-rate", type=float, default=10.0)
    p.add_argument("--lidar-map-delta-trans", type=float, default=0.01)
    p.add_argument("--lidar-map-delta-rot", type=float, default=0.01)
    p.add_argument("--barrier", default="fence", choices=("fence", "hay", "both", "none"))
    p.add_argument("--barrier-shape", default="curved",
                   choices=("curved", "rectangle"),
                   help="Barrier shape: curved follows the rows, rectangle is "
                        "the tight axis-aligned box at barrier_margin")
    p.add_argument("--barrier-margin", type=float, default=2.0)
    p.add_argument("--barrier-gate-width", type=float, default=2.5)
    p.add_argument("--bale-stack", type=int, default=1)
    p.add_argument("--sky-cubemap", default="acorn_maize_racer_gazebo/assets/sky/yokohama2.dds")
    p.add_argument("--sun-azimuth", type=float, default=135.0)
    p.add_argument("--sun-elevation", type=float, default=45.0)
    p.add_argument("--fog-start", type=float, default=35.0)
    p.add_argument("--fog-end", type=float, default=140.0)
    p.add_argument("--plant-variants", type=int, default=16)
    p.add_argument("--physics-mode", default="all", choices=("all", "near", "visual"))
    p.add_argument("--max-physical-plants", type=int, default=150)
    p.add_argument("--physics-length", type=float, default=5.0)
    p.add_argument("--field-start-x", type=float, default=2.0)
    p.add_argument("--field-offset-y", type=float, default=0.0)
    p.add_argument("--threshold", type=float, default=0.65)
    p.add_argument("--plant-stiffness", type=float, default=2.5)
    p.add_argument("--plant-damping", type=float, default=0.9)
    p.add_argument("--plant-lod", type=bool_arg, default=True)
    p.add_argument("--lod-activation-radius", type=float, default=3.0)
    p.add_argument("--lod-deactivation-radius", type=float, default=4.0)
    p.add_argument("--lod-rate", type=float, default=10.0)
    p.add_argument("--num-spectators", type=int, default=12,
                   help="Static spectators standing outside the barrier")
    p.add_argument("--num-dynamic-spectators", "--num-walkers",
                   dest="num_dynamic_spectators", type=int, default=4,
                   help="Spectators walking around outside the field")
    p.add_argument("--humans-inside", type=int, default=2,
                   help="Humans walking inside the field (0 disables)")
    p.add_argument("--kick-enable", default="true",
                   help="Enable the scheduled in-field human kick")
    p.add_argument("--kick-fixed-time", type=float, default=-1.0,
                   help="Fixed kick time since sim start (negative uses random interval)")
    p.add_argument("--kick-start-time", type=float, default=15.0,
                   help="Start of the random kick time interval (s)")
    p.add_argument("--kick-end-time", type=float, default=35.0,
                   help="End of the random kick time interval (s)")
    p.add_argument("--kick-strength", type=float, default=1.0,
                   help="Scale factor for the kick wrench")
    p.add_argument("--kick-recovery-enable", default="true",
                   help="Let a human kick a flipped robot upright")
    p.add_argument("--kick-recovery-delay", type=float, default=2.5,
                   help="Delay after a robot flip before recovery (s)")
    p.add_argument("--kick-recovery-cooldown", type=float, default=10.0,
                   help="Cooldown between recovery attempts (s)")
    p.add_argument("--flip-threshold", type=float, default=0.4,
                   help="Body up-vector z below this value counts as flipped")
    p.add_argument("--num-trees", type=int, default=20)
    p.add_argument("--num-flags", type=int, default=6)
    p.add_argument("--num-pavilions", type=int, default=2)
    p.add_argument("--num-bushes", type=int, default=10)
    p.add_argument("--num-rocks", type=int, default=6)
    p.add_argument("--num-grass", type=int, default=24)
    p.add_argument("--lidar-backend", default=DEFAULT_LIDAR_BACKEND,
                   choices=LIDAR_BACKENDS,
                   help="Ouster backend: optix, embree, vulkan or gpu")
    p.add_argument("--field-layout-out", default="",
                   help="Optional path to write the generated field layout JSON")
    p.add_argument("--extra-world-plugin-file", default="",
                   help="Optional XML file with plugin element(s) to append to the world")
    p.add_argument("--cache-dir", default="/tmp/acorn_maize_field")
    p.add_argument("--regenerate", default="false")
    p.add_argument("--package-share", default="")
    p.add_argument("--base-world", default="")
    p.add_argument("--output-json", default="true")
    return p.parse_args()


# ------------------------------------------------------------------ terrain
def _hash2(ix, iy, seed):
    h = (ix * 374761393 + iy * 668265263 + seed * 2147483647) & 0xFFFFFFFF
    h = (h ^ (h >> 13)) * 1274126177 & 0xFFFFFFFF
    h = h ^ (h >> 16)
    return (h & 0xFFFFFF) / 16777215.0


def _smooth(t):
    return t * t * (3 - 2 * t)


def _value_noise(x, y, seed):
    ix, iy = math.floor(x), math.floor(y)
    fx, fy = x - ix, y - iy
    a = _hash2(ix, iy, seed)
    b = _hash2(ix + 1, iy, seed)
    c = _hash2(ix, iy + 1, seed)
    d = _hash2(ix + 1, iy + 1, seed)
    sx, sy = _smooth(fx), _smooth(fy)
    return (a * (1 - sx) + b * sx) * (1 - sy) + (c * (1 - sx) + d * sx) * sy


def make_height(args, seed):
    def height(x, y):
        amp = args.terrain_amplitude
        wl = args.terrain_wavelength
        total = 0.0
        for o in range(max(1, args.terrain_roughness)):
            total += amp * (_value_noise(x / wl, y / wl, seed + o * 37) * 2 - 1)
            amp *= 0.5
            wl *= 0.5
        return total
    return height


# ------------------------------------------------------------------ mesh
def write_grid_obj(path, x0, x1, y0, y1, res, height_fn, uv_scale, z_off=0.0):
    nx = max(1, int(round((x1 - x0) / res)))
    ny = max(1, int(round((y1 - y0) / res)))
    verts = []
    uvs = []
    normals = []
    for j in range(ny + 1):
        y = y0 + (y1 - y0) * j / ny
        for i in range(nx + 1):
            x = x0 + (x1 - x0) * i / nx
            verts.append((x, y, height_fn(x, y) + z_off))
            uvs.append((x / uv_scale, y / uv_scale))
            h0 = height_fn(x, y)
            dx = (height_fn(x + 0.2, y) - height_fn(x - 0.2, y)) / 0.4
            dy = (height_fn(x, y + 0.2) - height_fn(x, y - 0.2)) / 0.4
            n = (-dx, -dy, 1.0)
            ln = math.sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2])
            normals.append((n[0] / ln, n[1] / ln, n[2] / ln))
    faces = []
    for j in range(ny):
        for i in range(nx):
            a = j * (nx + 1) + i
            b = a + 1
            c = a + nx + 1
            d = c + 1
            faces.append((a, b, d))
            faces.append((a, d, c))
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        f.write("# generated terrain\n")
        for v in verts:
            f.write(f"v {v[0]:.5f} {v[1]:.5f} {v[2]:.6f}\n")
        for u in uvs:
            f.write(f"vt {u[0]:.5f} {u[1]:.5f}\n")
        for n in normals:
            f.write(f"vn {n[0]:.5f} {n[1]:.5f} {n[2]:.5f}\n")
        f.write("s 1\n")
        for a, b, c in faces:
            f.write(f"f {a+1}/{a+1}/{a+1} {b+1}/{b+1}/{b+1} {c+1}/{c+1}/{c+1}\n")


def write_band_obj(path, x0, x1, nx, left, right, nv, height_fn, uv_scale, z_off):
    verts = []
    uvs = []
    normals = []
    for j in range(nv + 1):
        v = j / nv
        for i in range(nx + 1):
            x = x0 + (x1 - x0) * i / nx
            y = left(x) + v * (right(x) - left(x))
            verts.append((x, y, height_fn(x, y) + z_off))
            uvs.append((x / uv_scale, y / uv_scale))
            dx = (height_fn(x + 0.2, y) - height_fn(x - 0.2, y)) / 0.4
            dy = (height_fn(x, y + 0.2) - height_fn(x, y - 0.2)) / 0.4
            n = (-dx, -dy, 1.0)
            ln = math.sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2])
            normals.append((n[0] / ln, n[1] / ln, n[2] / ln))
    faces = []
    for j in range(nv):
        for i in range(nx):
            a = j * (nx + 1) + i
            b = a + 1
            c = a + nx + 1
            d = c + 1
            faces.append((a, b, d))
            faces.append((a, d, c))
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        f.write("# generated field surface\n")
        for vv in verts:
            f.write(f"v {vv[0]:.5f} {vv[1]:.5f} {vv[2]:.6f}\n")
        for u in uvs:
            f.write(f"vt {u[0]:.5f} {u[1]:.5f}\n")
        for n in normals:
            f.write(f"vn {n[0]:.5f} {n[1]:.5f} {n[2]:.5f}\n")
        f.write("s 1\n")
        for a, b, c in faces:
            f.write(f"f {a+1}/{a+1}/{a+1} {b+1}/{b+1}/{b+1} {c+1}/{c+1}/{c+1}\n")


# ------------------------------------------------------------------ world xml
def add_scene(world, args):
    scene = ET.SubElement(world, "scene")
    ET.SubElement(scene, "ambient").text = "0.55 0.55 0.55"
    ET.SubElement(scene, "background").text = "0.62 0.72 0.82"
    ET.SubElement(scene, "shadows").text = "true"
    ET.SubElement(scene, "grid").text = "false"
    sky = ET.SubElement(scene, "sky")
    ET.SubElement(sky, "cubemap_uri").text = "model://" + args.sky_cubemap
    fog = ET.SubElement(scene, "fog")
    ET.SubElement(fog, "color").text = "0.72 0.78 0.84 1"
    ET.SubElement(fog, "type").text = "linear"
    ET.SubElement(fog, "start").text = str(args.fog_start)
    ET.SubElement(fog, "end").text = str(args.fog_end)

    light = ET.SubElement(world, "light", {"type": "directional", "name": "sun"})
    ET.SubElement(light, "cast_shadows").text = "true"
    ET.SubElement(light, "pose").text = "0 0 20 0 0 0"
    ET.SubElement(light, "diffuse").text = "0.9 0.88 0.82 1"
    ET.SubElement(light, "specular").text = "0.3 0.3 0.3 1"
    el = math.radians(args.sun_elevation)
    az = math.radians(args.sun_azimuth)
    direction = (-math.cos(el) * math.sin(az), -math.cos(el) * math.cos(az), -math.sin(el))
    ET.SubElement(light, "direction").text = " ".join(f"{d:.4f}" for d in direction)
    att = ET.SubElement(light, "attenuation")
    ET.SubElement(att, "range").text = "1000"
    ET.SubElement(att, "constant").text = "0.9"
    ET.SubElement(att, "linear").text = "0.01"
    ET.SubElement(att, "quadratic").text = "0.001"

    wind = ET.SubElement(world, "wind")
    wr = math.radians(args.wind_direction)
    ET.SubElement(wind, "linear_velocity").text = (
        f"{args.wind_speed * math.cos(wr):.3f} {args.wind_speed * math.sin(wr):.3f} 0")

    plugin = ET.SubElement(world, "plugin", {
        "filename": "gz-sim-wind-effects-system",
        "name": "gz::sim::systems::WindEffects"})
    ET.SubElement(plugin, "force_approximation_scaling_factor").text = str(
        args.wind_force_scale)
    horizontal = ET.SubElement(plugin, "horizontal")
    mag = ET.SubElement(horizontal, "magnitude")
    ET.SubElement(mag, "time_for_rise").text = "5"
    sin = ET.SubElement(mag, "sin")
    ET.SubElement(sin, "amplitude_percent").text = str(args.wind_gust_amplitude)
    ET.SubElement(sin, "period").text = str(args.wind_gust_period)
    noise = ET.SubElement(mag, "noise", {"type": "gaussian"})
    ET.SubElement(noise, "mean").text = "0"
    ET.SubElement(noise, "stddev").text = str(args.wind_noise)
    direction_el = ET.SubElement(horizontal, "direction")
    ET.SubElement(direction_el, "time_for_rise").text = "5"
    dsin = ET.SubElement(direction_el, "sin")
    ET.SubElement(dsin, "amplitude").text = "0.25"
    ET.SubElement(dsin, "period").text = "11"
    dnoise = ET.SubElement(direction_el, "noise", {"type": "gaussian"})
    ET.SubElement(dnoise, "mean").text = "0"
    ET.SubElement(dnoise, "stddev").text = "0.02"


def material(parent, maps):
    mat = ET.SubElement(parent, "material")
    ET.SubElement(mat, "ambient").text = "0.35 0.35 0.35 1"
    ET.SubElement(mat, "diffuse").text = "0.55 0.55 0.55 1"
    pbr = ET.SubElement(mat, "pbr")
    metal = ET.SubElement(pbr, "metal")
    ET.SubElement(metal, "albedo_map").text = maps["albedo"]
    ET.SubElement(metal, "normal_map", {"type": "tangent"}).text = maps["normal"]
    ET.SubElement(metal, "roughness_map").text = maps["roughness"]
    ET.SubElement(metal, "metalness").text = "0.0"


def add_terrain(world, field_dir, args, height, terrain_bounds):
    x0, x1, y0, y1 = terrain_bounds
    terrain_dir = os.path.join(field_dir, "terrain")
    write_grid_obj(os.path.join(terrain_dir, "meshes", "terrain.obj"),
                   x0, x1, y0, y1, args.terrain_resolution, height,
                   args.ground_texture_scale, 0.0)
    write_grid_obj(os.path.join(terrain_dir, "meshes", "terrain_collision.obj"),
                   x0, x1, y0, y1, args.terrain_resolution, height,
                   10.0, 0.0)
    maps = {
        "albedo": "model://acorn_maize_racer_gazebo/assets/ground/grass/grass_albedo.jpg",
        "normal": "model://acorn_maize_racer_gazebo/assets/ground/grass/grass_normal.jpg",
        "roughness": "model://acorn_maize_racer_gazebo/assets/ground/grass/grass_roughness.jpg",
    }
    model = ET.SubElement(world, "model", {"name": "terrain"})
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", {"name": "link"})
    col = ET.SubElement(link, "collision", {"name": "collision"})
    geo = ET.SubElement(col, "geometry")
    mesh = ET.SubElement(geo, "mesh")
    ET.SubElement(mesh, "uri").text = "model://terrain/meshes/terrain_collision.obj"
    vis = ET.SubElement(link, "visual", {"name": "visual"})
    geo = ET.SubElement(vis, "geometry")
    vmesh = ET.SubElement(geo, "mesh")
    ET.SubElement(vmesh, "uri").text = "model://terrain/meshes/terrain.obj"
    material(vis, maps)


def add_field_patch(world, field_dir, args, height, bounds):
    x0, x1, left, right = bounds
    patch_dir = os.path.join(field_dir, "field_surface")
    write_band_obj(os.path.join(patch_dir, "meshes", "field.obj"),
                   x0, x1, max(4, int((x1 - x0) / 0.5)),
                   left, right, 20, height, args.ground_texture_scale, 0.015)
    tex = args.ground_texture
    maps = {
        "albedo": f"model://acorn_maize_racer_gazebo/assets/ground/{tex}/{tex}_albedo.jpg",
        "normal": f"model://acorn_maize_racer_gazebo/assets/ground/{tex}/{tex}_normal.jpg",
        "roughness": f"model://acorn_maize_racer_gazebo/assets/ground/{tex}/{tex}_roughness.jpg",
    }
    model = ET.SubElement(world, "model", {"name": "field_surface"})
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", {"name": "link"})
    vis = ET.SubElement(link, "visual", {"name": "visual"})
    geo = ET.SubElement(vis, "geometry")
    mesh = ET.SubElement(geo, "mesh")
    ET.SubElement(mesh, "uri").text = "model://field_surface/meshes/field.obj"
    material(vis, maps)


def add_plant(world, name, variant, x, y, z, yaw, physical):
    inc = ET.SubElement(world, "include")
    ET.SubElement(inc, "uri").text = (
        f"model://{variant}" if physical else f"model://{variant}_static")
    ET.SubElement(inc, "name").text = name
    ET.SubElement(inc, "pose").text = f"{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.5f}"


def add_barriers(world, args, left, right, x0, x1, height,
                 barrier_yl=None, barrier_yr=None):
    if args.barrier == "none":
        return 0
    gate = args.barrier_gate_width
    count = 0

    if args.barrier_shape == "rectangle":
        if barrier_yl is None or barrier_yr is None:
            raise RuntimeError("rectangular barrier needs y bounds")
        def side_left(x):
            return barrier_yl
        def side_right(x):
            return barrier_yr
    else:
        side_left = left
        side_right = right

    def place(model, x, y, yaw, z):
        nonlocal count
        inc = ET.SubElement(world, "include")
        ET.SubElement(inc, "uri").text = f"model://{model}"
        ET.SubElement(inc, "name").text = f"barrier_{count}"
        ET.SubElement(inc, "pose").text = f"{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.5f}"
        count += 1

    def place_side(model, side, length, step):
        # x from x0 to x1 along one side; center at the midpoint.
        n = max(1, int((x1 - x0) / step))
        for i in range(n):
            xa = x0 + (x1 - x0) * i / n
            xb = x0 + (x1 - x0) * (i + 1) / n
            xm = 0.5 * (xa + xb)
            ya = side(xa)
            yb = side(xb)
            ym = 0.5 * (ya + yb)
            yaw = math.atan2(yb - ya, xb - xa)
            z = height(xm, ym) + 0.002
            place(model, xm, ym, yaw, z)

    def place_end(model, x, step, use_gate=False):
        yl = side_left(x)
        yr = side_right(x)
        n = max(1, int((yr - yl) / step))
        for i in range(n):
            ya = yl + (yr - yl) * i / n
            yb = yl + (yr - yl) * (i + 1) / n
            yc = 0.5 * (ya + yb)
            if use_gate and abs(yc) < gate * 0.5:
                continue
            z = height(x, yc) + 0.002
            place(model, x, yc, math.pi / 2, z)

    models = []
    if args.barrier in ("fence", "both"):
        models.append(("fence", 2.0))
    if args.barrier in ("hay", "both"):
        models.append(("hay", 1.2))
    for model, length in models:
        if model == "fence" and args.barrier in ("fence", "both"):
            place_side("barrier_fence", side_left, length, 2.0)
            place_side("barrier_fence", side_right, length, 2.0)
            place_end("barrier_fence", x0, 2.0, use_gate=True)
            place_end("barrier_fence", x1, 2.0)
        if model == "hay" and args.barrier in ("hay", "both"):
            for stack in range(max(1, args.bale_stack)):
                dz = 0.53 * stack
                # place bales along the curved or straight sides
                for side in (side_left, side_right):
                    n = max(1, int((x1 - x0) / 1.2))
                    for i in range(n):
                        xa = x0 + (x1 - x0) * i / n
                        xb = x0 + (x1 - x0) * (i + 1) / n
                        xm = 0.5 * (xa + xb)
                        ya, yb = side(xa), side(xb)
                        ym = 0.5 * (ya + yb)
                        yaw = math.atan2(yb - ya, xb - xa)
                        z = height(xm, ym) + 0.002 + dz
                        place("hay_bale", xm, ym, yaw, z)
                for x in (x0, x1):
                    yl, yr = side_left(x), side_right(x)
                    n = max(1, int((yr - yl) / 1.2))
                    for i in range(n):
                        ya = yl + (yr - yl) * i / n
                        yb = yl + (yr - yl) * (i + 1) / n
                        yc = 0.5 * (ya + yb)
                        if x == x0 and abs(yc) < gate * 0.5:
                            continue
                        z = height(x, yc) + 0.002 + dz
                        place("hay_bale", x, yc, math.pi / 2, z)
    return count


# The human DAE meshes span z -0.86..0.86 around their origin.  Gazebo actor
# poses place that origin, so a pose must sit 0.86 m above the feet.
ACTOR_CENTER_Z = 0.86
# The lidar proxy primitives below were laid out with the feet at local -0.5.
# Shift them down to use the same center origin as the actor mesh.
PROXY_Z_SHIFT = 0.5 - ACTOR_CENTER_Z

HUMAN_VARIANTS = ("v0", "v1", "v2", "v3")
WORKER_VARIANTS = ("v0", "v1", "v2", "v3")
TREE_MODELS = (tuple(f"acorn_tree_{i:02d}" for i in range(1, 6))
               + ("acorn_pine_01", "acorn_pine_02", "acorn_pine_03"))
BUSH_MODELS = ("acorn_bush_01", "acorn_bush_02", "acorn_bush_03")
ROCK_MODELS = ("acorn_rock_01", "acorn_rock_02")
GRASS_MODELS = ("acorn_grass_01", "acorn_grass_02")
FLAG_COLORS = ((0.75, 0.08, 0.08), (0.06, 0.18, 0.62),
               (0.85, 0.65, 0.05), (0.05, 0.42, 0.18),
               (0.85, 0.85, 0.82), (0.55, 0.12, 0.55))


def _sdf_material(parent, color, roughness=0.9, double_sided=False,
                  emissive=None):
    mat = ET.SubElement(parent, "material")
    ET.SubElement(mat, "ambient").text = (
        f"{color[0]:.5f} {color[1]:.5f} {color[2]:.5f} 1")
    ET.SubElement(mat, "diffuse").text = (
        f"{color[0]:.5f} {color[1]:.5f} {color[2]:.5f} 1")
    ET.SubElement(mat, "specular").text = "0.05 0.05 0.05 1"
    if emissive is not None:
        ET.SubElement(mat, "emissive").text = (
            f"{emissive[0]:.4f} {emissive[1]:.4f} {emissive[2]:.4f} 1")
    ET.SubElement(mat, "double_sided").text = "true" if double_sided else "false"
    pbr = ET.SubElement(mat, "pbr")
    metal = ET.SubElement(pbr, "metal")
    ET.SubElement(metal, "roughness").text = f"{roughness:.3f}"
    ET.SubElement(metal, "metalness").text = "0.0"


def _box_visual(link, name, pose, size, color, **kwargs):
    vis = ET.SubElement(link, "visual", {"name": name})
    if pose:
        ET.SubElement(vis, "pose").text = pose
    ET.SubElement(vis, "cast_shadows").text = "true"
    geo = ET.SubElement(vis, "geometry")
    box = ET.SubElement(geo, "box")
    ET.SubElement(box, "size").text = (
        f"{size[0]:.4f} {size[1]:.4f} {size[2]:.4f}")
    _sdf_material(vis, color, **kwargs)
    return vis


def _cylinder_visual(link, name, pose, radius, length, color, **kwargs):
    vis = ET.SubElement(link, "visual", {"name": name})
    if pose:
        ET.SubElement(vis, "pose").text = pose
    ET.SubElement(vis, "cast_shadows").text = "true"
    geo = ET.SubElement(vis, "geometry")
    cyl = ET.SubElement(geo, "cylinder")
    ET.SubElement(cyl, "radius").text = f"{radius:.4f}"
    ET.SubElement(cyl, "length").text = f"{length:.4f}"
    _sdf_material(vis, color, **kwargs)
    return vis


def _sphere_visual(link, name, pose, radius, color, **kwargs):
    vis = ET.SubElement(link, "visual", {"name": name})
    if pose:
        ET.SubElement(vis, "pose").text = pose
    ET.SubElement(vis, "cast_shadows").text = "true"
    geo = ET.SubElement(vis, "geometry")
    sph = ET.SubElement(geo, "sphere")
    ET.SubElement(sph, "radius").text = f"{radius:.4f}"
    _sdf_material(vis, color, **kwargs)
    return vis


def _proxy_material(vis):
    ET.SubElement(vis, "transparency").text = "1.0"
    ET.SubElement(vis, "cast_shadows").text = "false"
    mat = ET.SubElement(vis, "material")
    ET.SubElement(mat, "ambient").text = "0 0 0 0"
    ET.SubElement(mat, "diffuse").text = "0 0 0 0"
    ET.SubElement(mat, "specular").text = "0 0 0 0"


def _proxy_box(link, name, center, size, pitch=0.0):
    vis = ET.SubElement(link, "visual", {"name": name})
    ET.SubElement(vis, "pose").text = (
        f"{center[0]:.5f} {center[1]:.5f} {center[2]:.5f} 0 {pitch:.5f} 0")
    _proxy_material(vis)
    box = ET.SubElement(ET.SubElement(vis, "geometry"), "box")
    ET.SubElement(box, "size").text = (
        f"{size[0]:.5f} {size[1]:.5f} {size[2]:.5f}")


def _proxy_sphere(link, name, center, radius):
    vis = ET.SubElement(link, "visual", {"name": name})
    ET.SubElement(vis, "pose").text = (
        f"{center[0]:.5f} {center[1]:.5f} {center[2]:.5f} 0 0 0")
    _proxy_material(vis)
    sphere = ET.SubElement(ET.SubElement(vis, "geometry"), "sphere")
    ET.SubElement(sphere, "radius").text = f"{radius:.5f}"


def _proxy_limb(link, name, p0, p1, thickness, scale):
    dx = p1[0] - p0[0]
    dz = p1[2] - p0[2]
    length = math.hypot(dx, dz)
    if length < 1e-6:
        return
    center = (0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1]),
              0.5 * (p0[2] + p1[2]))
    pitch = math.atan2(dx, dz)
    _proxy_box(link, name, center,
               (thickness[0] * scale, thickness[1] * scale, length), pitch)


def add_actor_lidar_proxy(world, name, pose, scale, anim):
    """Add an invisible, low-poly humanoid for the rmagine lidar map.

    The body is made from a few transparent boxes and a sphere rather than a
    mesh.  Primitive visuals honour <transparency> in the GUI, so the proxy is
    invisible to the camera, while rmagine still includes every visual and the
    point cloud shows a person-shaped cluster.  The model origin matches the
    actor mesh center, 0.86 m above the feet.
    """
    x, y, z, yaw = pose
    model = ET.SubElement(world, "model", {"name": name})
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = (
        f"{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.5f}")
    link = ET.SubElement(model, "link", {"name": "link"})

    def pt(px, py, pz):
        return (px * scale, py * scale, (pz + PROXY_Z_SHIFT) * scale)

    walking = anim == "walk"
    left_stride = 0.16 if walking else 0.0
    right_stride = -0.16 if walking else 0.0
    left_swing = -0.12 if walking else 0.0
    right_swing = 0.12 if walking else 0.0

    # Seven primitives are enough for a readable person in the lidar: torso,
    # head, two arms and two legs.
    _proxy_box(link, "torso", pt(0.0, 0.0, 0.64),
               (0.22 * scale, 0.42 * scale, 0.68 * scale))
    _proxy_box(link, "neck", pt(0.0, 0.0, 1.01),
               (0.10 * scale, 0.10 * scale, 0.10 * scale))
    _proxy_sphere(link, "head", pt(0.0, 0.0, 1.19), 0.13 * scale)

    for side, stride, tag in ((1.0, left_stride, "left"),
                              (-1.0, right_stride, "right")):
        _proxy_limb(link, f"leg_{tag}", pt(0.0, side * 0.09, 0.42),
                    pt(stride, side * 0.09, -0.49), (0.14, 0.12), scale)

    for side, swing, tag in ((1.0, left_swing, "left"),
                             (-1.0, right_swing, "right")):
        _proxy_limb(link, f"arm_{tag}", pt(0.0, side * 0.21, 0.86),
                    pt(swing, side * 0.25, 0.42), (0.10, 0.09), scale)


def add_human_kick_plugin(world, args, scenery):
    """Add the configurable kick/recovery system when a field human exists."""
    if scenery.get("inside_walkers", 0) <= 0:
        return
    kick_enable = bool_arg(args.kick_enable)
    recovery_enable = bool_arg(args.kick_recovery_enable)
    if not kick_enable and not recovery_enable:
        return
    plugin = ET.SubElement(world, "plugin", {
        "filename": "libacorn_human_kick.so",
        "name": "acorn::HumanKick"})
    ET.SubElement(plugin, "actor").text = "walker_in_00"
    ET.SubElement(plugin, "robot_model").text = "acorn"
    ET.SubElement(plugin, "robot_link").text = "base_footprint"
    ET.SubElement(plugin, "kick_enable").text = (
        "true" if kick_enable else "false")
    ET.SubElement(plugin, "kick_fixed_time").text = (
        f"{args.kick_fixed_time:.6g}")
    ET.SubElement(plugin, "kick_start_time").text = (
        f"{args.kick_start_time:.6g}")
    ET.SubElement(plugin, "kick_end_time").text = (
        f"{args.kick_end_time:.6g}")
    ET.SubElement(plugin, "kick_strength").text = (
        f"{args.kick_strength:.6g}")
    ET.SubElement(plugin, "kick_recovery_enable").text = (
        "true" if recovery_enable else "false")
    ET.SubElement(plugin, "kick_recovery_delay").text = (
        f"{args.kick_recovery_delay:.6g}")
    ET.SubElement(plugin, "kick_recovery_cooldown").text = (
        f"{args.kick_recovery_cooldown:.6g}")
    ET.SubElement(plugin, "flip_threshold").text = (
        f"{args.flip_threshold:.6g}")


def add_actor_proxy_plugin(world, proxies):
    if not proxies:
        return
    plugin = ET.SubElement(world, "plugin", {
        "filename": "libacorn_actor_proxy.so",
        "name": "acorn::ActorProxy"})
    for actor, proxy in proxies:
        ET.SubElement(plugin, "proxy", {"actor": actor, "model": proxy})


def add_actor(world, name, variant, anim, scale, waypoints, proxies=None,
              extra_animations=(), model_prefix="acorn_human",
              add_proxy=True):
    """Add an animated actor.

    The model is ``{model_prefix}_{variant}`` (or just ``model_prefix`` for
    an empty variant).  With ``add_proxy`` a humanoid lidar proxy is added.
    """
    actor = ET.SubElement(world, "actor", {"name": name})
    _, x, y, z, yaw = waypoints[0]
    model = f"{model_prefix}_{variant}" if variant else model_prefix
    if add_proxy:
        proxy_name = name + "_lidar"
        add_actor_lidar_proxy(world, proxy_name, (x, y, z, yaw), scale, anim)
        if proxies is not None and anim == "walk":
            proxies.append((name, proxy_name))
    # Gazebo composes the actor <pose> with the trajectory waypoint pose.
    # Keep the actor origin at zero and put the absolute pose in the
    # trajectory so the rendered actor and its lidar proxy agree.
    ET.SubElement(actor, "pose").text = "0 0 0 0 0 0"
    skin = ET.SubElement(actor, "skin")
    ET.SubElement(skin, "filename").text = (
        f"model://{model}/meshes/{anim}.dae")
    ET.SubElement(skin, "scale").text = f"{scale:.3f}"
    for animation_name in (anim,) + tuple(extra_animations):
        animation = ET.SubElement(actor, "animation", {"name": animation_name})
        ET.SubElement(animation, "filename").text = (
            f"model://{model}/meshes/{animation_name}.dae")
        ET.SubElement(animation, "scale").text = f"{scale:.3f}"
        ET.SubElement(animation, "interpolate_x").text = "true"
    script = ET.SubElement(actor, "script")
    ET.SubElement(script, "loop").text = "true"
    ET.SubElement(script, "auto_start").text = "true"
    traj = ET.SubElement(script, "trajectory", {"id": "0", "type": anim})
    for t, wx, wy, wz, wyaw in waypoints:
        wp = ET.SubElement(traj, "waypoint")
        ET.SubElement(wp, "time").text = f"{t:.3f}"
        ET.SubElement(wp, "pose").text = (
            f"{wx:.4f} {wy:.4f} {wz:.4f} 0 0 {wyaw:.5f}")


def _outside_barrier(ctx, x, y, clearance=0.35):
    """True when (x, y) is outside the selected barrier by clearance."""
    if x <= ctx["xb"] - clearance or x >= ctx["xf"] + clearance:
        return True
    if ctx.get("barrier_shape") == "rectangle":
        return (y <= ctx["barrier_yl"] - clearance or
                y >= ctx["barrier_yr"] + clearance)
    return (y <= ctx["left"](x) - clearance or
            y >= ctx["right"](x) + clearance)


def add_spectators(world, ctx, count, rng):
    if count <= 0:
        return 0
    cx, cy = ctx["field_center"]
    left = ctx["left"]
    right = ctx["right"]
    x0 = ctx["x0"]
    x1 = ctx["x1"]
    positions = []
    # The Ouster is low and looks slightly downward.  A standing crowd behind
    # the far fence falls outside its forward vertical field of view, so keep
    # the static spectators along the two long sides, where their heads and
    # shoulders clear the fence.  The far end keeps the pavilions and flags.
    left_n = count // 2
    right_n = count - left_n
    rectangular = ctx.get("barrier_shape") == "rectangle"
    for side, n in ((-1, left_n), (1, right_n)):
        for i in range(n):
            if rectangular:
                bx0, bx1 = ctx["xb"], ctx["xf"]
                x = bx0 + 1.0 + (bx1 - bx0 - 2.0) * (i + 0.5) / max(1, n)
                base = (ctx["barrier_yl"] if side < 0 else ctx["barrier_yr"])
            else:
                x = x0 + 1.0 + (x1 - x0 - 2.0) * (i + 0.5) / max(1, n)
                base = left(x) if side < 0 else right(x)
            y = base + side * 0.75
            positions.append((x, y))
    for i, (x, y) in enumerate(positions):
        x += rng.uniform(-0.15, 0.15)
        y += rng.uniform(-0.15, 0.15)
        if not _outside_barrier(ctx, x, y):
            raise RuntimeError(
                f"spectator {i} at ({x:.2f}, {y:.2f}) is inside the barrier")
        yaw = math.atan2(cy - y, cx - x)
        variant = rng.choice(HUMAN_VARIANTS)
        scale = rng.uniform(0.94, 1.06)
        z = ctx["height"](x, y) + ACTOR_CENTER_Z * scale
        add_actor(world, f"spectator_{i:02d}", variant, "stand", scale,
                  [(0.0, x, y, z, yaw), (45.0, x, y, z, yaw)],
                  proxies=ctx.get("proxies"))
    return len(positions)


def _line_waypoints(points, speed, height, z_offset, step=0.5):
    """Sample a there-and-back path densely.

    Gazebo interpolates actor waypoints with a spline.  Dense samples keep the
    rendered actor close to the straight polyline, so the rigid lidar proxy
    (which linearly interpolates between the same waypoints) stays aligned even
    around corners.
    """
    path = list(points) + list(points[-2::-1])
    t = 0.0
    prev = path[0]
    yaw = math.atan2(path[1][1] - path[0][1], path[1][0] - path[0][0])
    waypoints = [(0.0, prev[0], prev[1],
                  height(prev[0], prev[1]) + z_offset, yaw)]
    for i in range(1, len(path)):
        x, y = path[i]
        dx = x - prev[0]
        dy = y - prev[1]
        dist = math.hypot(dx, dy)
        if dist > 1e-6:
            yaw = math.atan2(dy, dx)
            n = max(1, int(math.ceil(dist / step)))
            for k in range(1, n + 1):
                u = k / n
                sx = prev[0] + dx * u
                sy = prev[1] + dy * u
                t += (dist / n) / speed
                waypoints.append((t, sx, sy,
                                  height(sx, sy) + z_offset, yaw))
        prev = (x, y)
    return waypoints


def add_outside_walkers(world, ctx, count, rng):
    if count <= 0:
        return 0
    x0 = ctx["x0"]
    x1 = ctx["x1"]
    xb = ctx["xb"]
    xf = ctx["xf"]
    left = ctx["left"]
    right = ctx["right"]
    height = ctx["height"]
    placed = 0
    for i in range(count):
        # Keep the movers on the near side and the two long sides.  A walker
        # behind the far fence is hidden by the fence from the robot's low
        # lidar, so the far side is left to the pavilions, flags, and trees.
        slot = i % 4
        band = i // 4
        offset = 1.8 + band * 1.5
        rectangular = ctx.get("barrier_shape") == "rectangle"
        if slot in (0, 1):
            x = xb - 2.5 - slot * 1.5 - band * 3.0
            if rectangular:
                y0 = ctx["barrier_yl"] - 1.0
                y1 = ctx["barrier_yr"] + 1.0
            else:
                y0 = left(xb) - 1.0
                y1 = right(xb) + 1.0
            if slot == 1:
                y0, y1 = y1, y0
            points = [(x, y0), (x, 0.5 * (y0 + y1)), (x, y1)]
        elif slot == 2:
            if rectangular:
                xs = [xb + 1.0, 0.5 * (xb + xf), xf - 1.0]
                base = ctx["barrier_yl"]
            else:
                xs = [x0 + 1.0, 0.5 * (x0 + x1), x1 - 1.0]
                base = None
            points = [(x, (base if rectangular else left(x)) - offset)
                      for x in xs]
        else:
            if rectangular:
                xs = [xb + 1.0, 0.5 * (xb + xf), xf - 1.0]
                base = ctx["barrier_yr"]
            else:
                xs = [x0 + 1.0, 0.5 * (x0 + x1), x1 - 1.0]
                base = None
            points = [(x, (base if rectangular else right(x)) + offset)
                      for x in xs]
        for px, py in points:
            if not _outside_barrier(ctx, px, py, clearance=0.5):
                raise RuntimeError(
                    f"outside walker {i} point ({px:.2f}, {py:.2f}) "
                    "crosses the barrier")
        speed = rng.uniform(0.9, 1.25)
        scale = rng.uniform(0.95, 1.05)
        wps = _line_waypoints(points, speed, height, ACTOR_CENTER_Z * scale + 0.005)
        add_actor(world, f"walker_out_{i:02d}", rng.choice(HUMAN_VARIANTS),
                  "walk", scale, wps, proxies=ctx.get("proxies"))
        placed += 1
    return placed


def add_inside_walkers(world, ctx, count, rng):
    if count <= 0 or len(ctx["offsets"]) < 2:
        return 0
    x0 = ctx["x0"]
    x1 = ctx["x1"]
    curve = ctx["curve"]
    curve0 = ctx["curve0"]
    height = ctx["height"]
    gap_ids = list(range(len(ctx["offsets"]) - 1))
    rng.shuffle(gap_ids)
    placed = 0
    for i in range(count):
        gap = gap_ids[i % len(gap_ids)]
        y0 = 0.5 * (ctx["offsets"][gap] + ctx["offsets"][gap + 1])
        x_start = x0 + 0.8 + rng.uniform(0.0, 0.5)
        x_end = x1 - 0.8 - rng.uniform(0.0, 0.5)
        points = []
        for k in range(5):
            x = x_start + (x_end - x_start) * k / 4.0
            y = y0 + curve(x) - curve0
            points.append((x, y))
        speed = rng.uniform(0.8, 1.1)
        scale = rng.uniform(0.95, 1.05)
        wps = _line_waypoints(points, speed, height, ACTOR_CENTER_Z * scale + 0.02)
        add_actor(world, f"walker_in_{i:02d}", rng.choice(WORKER_VARIANTS),
                  "walk", scale, wps, proxies=ctx.get("proxies"),
                  extra_animations=("kick",) if i == 0 else (),
                  model_prefix="acorn_worker")
        placed += 1
    return placed


def add_tree(world, idx, x, y, z, rng):
    inc = ET.SubElement(world, "include")
    ET.SubElement(inc, "uri").text = f"model://{rng.choice(TREE_MODELS)}"
    ET.SubElement(inc, "name").text = f"tree_{idx:02d}"
    ET.SubElement(inc, "pose").text = (
        f"{x:.3f} {y:.3f} {z:.3f} 0 0 {rng.uniform(0, 2 * math.pi):.5f}")


def add_trees(world, ctx, count, pavilions, rng):
    if count <= 0:
        return []
    x0 = ctx["x0"]
    x1 = ctx["x1"]
    xb = ctx["xb"]
    xf = ctx["xf"]
    left = ctx["left"]
    right = ctx["right"]
    placed = []
    attempts = 0
    while len(placed) < count and attempts < count * 40:
        attempts += 1
        region = rng.random()
        if region < 0.70:
            x = rng.uniform(xf + 4.5, xf + 12.0)
            y = rng.uniform(-13.0, 13.0)
        elif region < 0.88:
            side = rng.choice((-1, 1))
            x = rng.uniform(x0 - 2.0, x1 + 2.0)
            if ctx.get("barrier_shape") == "rectangle":
                base = ctx["barrier_yl"] if side < 0 else ctx["barrier_yr"]
            else:
                base = left(x) if side < 0 else right(x)
            y = base + side * rng.uniform(9.0, 16.0)
        else:
            x = rng.uniform(xf + 12.0, xf + 20.0)
            y = rng.uniform(-14.0, 14.0)
        if not _outside_barrier(ctx, x, y, clearance=2.5):
            continue
        if any(abs(x - px) < 4.5 and abs(y - py) < 4.5
               for px, py in pavilions):
            continue
        if any(math.hypot(x - px, y - py) < 3.0 for px, py in placed):
            continue
        placed.append((x, y))
        add_tree(world, len(placed) - 1, x, y, ctx["height"](x, y), rng)
    return placed


def write_pavilion_roof(path):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    half = 3.1
    apex = 1.3
    base = [(-half, -half, 0.0), (half, -half, 0.0),
            (half, half, 0.0), (-half, half, 0.0)]
    verts = []
    normals = []
    for i in range(4):
        a = base[i]
        b = base[(i + 1) % 4]
        c = (0.0, 0.0, apex)
        ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
        vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
        nx = uy * vz - uz * vy
        ny = uz * vx - ux * vz
        nz = ux * vy - uy * vx
        ln = math.sqrt(nx * nx + ny * ny + nz * nz) or 1.0
        n = (nx / ln, ny / ln, nz / ln)
        start = len(verts)
        verts.extend((a, b, c))
        normals.append(n)
    with open(path, "w") as f:
        f.write("# pavilion pyramid roof\n")
        for v in verts:
            f.write(f"v {v[0]:.5f} {v[1]:.5f} {v[2]:.5f}\n")
        for n in normals:
            f.write(f"vn {n[0]:.6f} {n[1]:.6f} {n[2]:.6f}\n")
        for i in range(4):
            a = i * 3 + 1
            f.write(f"f {a}//{i+1} {a+1}//{i+1} {a+2}//{i+1}\n")


def add_pavilion(world, idx, x, y, z, yaw, trim):
    model = ET.SubElement(world, "model", {"name": f"pavilion_{idx}"})
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = (
        f"{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.5f}")
    link = ET.SubElement(model, "link", {"name": "link"})
    white = (0.86, 0.86, 0.83)
    pole = (0.60, 0.61, 0.63)
    _box_visual(link, "eave", "0 0 2.62 0 0 0", (6.2, 6.2, 0.12), white)
    _box_visual(link, "trim", "0 0 2.53 0 0 0", (6.3, 6.3, 0.09), trim)
    roof = ET.SubElement(link, "visual", {"name": "roof"})
    ET.SubElement(roof, "pose").text = "0 0 2.68 0 0 0"
    ET.SubElement(roof, "cast_shadows").text = "true"
    geo = ET.SubElement(roof, "geometry")
    mesh = ET.SubElement(geo, "mesh")
    ET.SubElement(mesh, "uri").text = "model://pavilion/meshes/roof.obj"
    _sdf_material(roof, white, double_sided=True)
    for sx in (-1, 1):
        for sy in (-1, 1):
            _cylinder_visual(link, f"pole_{sx}_{sy}",
                             f"{sx * 2.55:.3f} {sy * 2.55:.3f} 1.30 0 0 0",
                             0.05, 2.60, pole)
    _box_visual(link, "back_wall", "2.78 0 1.15 0 0 0",
                (0.05, 5.5, 2.28), white)
    _box_visual(link, "side_wall_l", "0 2.78 1.15 0 0 0",
                (5.5, 0.05, 2.28), white)
    _box_visual(link, "side_wall_r", "0 -2.78 1.15 0 0 0",
                (5.5, 0.05, 2.28), white)
    _box_visual(link, "table", "-0.4 0 0.38 0 0 0",
                (2.0, 0.8, 0.76), (0.52, 0.48, 0.42))
    _box_visual(link, "table_cloth", "-0.4 0 0.78 0 0 0",
                (2.1, 0.9, 0.03), white)
    _box_visual(link, "front_banner", "-2.80 0 2.30 0 0 0",
                (0.03, 5.0, 0.40), trim)


def add_pavilions(world, field_dir, ctx, count, rng):
    if count <= 0:
        return []
    write_pavilion_roof(os.path.join(field_dir, "pavilion", "meshes", "roof.obj"))
    xf = ctx["xf"]
    x = xf + 8.0
    placed = []
    for i in range(count):
        y = (i - 0.5 * (count - 1)) * 8.0
        if count == 1:
            y = 0.0
        z = ctx["height"](x, y)
        trim = ((0.06, 0.24, 0.58) if i % 2 == 0
                else (0.62, 0.10, 0.10))
        add_pavilion(world, i, x, y, z, 0.0, trim)
        placed.append((x, y))
    return placed


def write_flag_obj(path):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    nx, nz = 12, 6
    width, height, amp = 1.2, 0.8, 0.08
    verts = []
    for j in range(nz + 1):
        for i in range(nx + 1):
            x = 0.10 + width * i / nx
            z = height * j / nz
            y = amp * math.sin(2 * math.pi * 2.5 * i / nx + 0.6 * j)
            verts.append((x, y, z))
    with open(path, "w") as f:
        f.write("# wavy flag\n")
        for v in verts:
            f.write(f"v {v[0]:.5f} {v[1]:.5f} {v[2]:.5f}\n")
        for j in range(nz + 1):
            for i in range(nx + 1):
                f.write(f"vt {i / nx:.4f} {j / nz:.4f}\n")
        f.write("vn 0 1 0\n")
        for j in range(nz):
            for i in range(nx):
                a = j * (nx + 1) + i + 1
                b = a + 1
                c = a + nx + 1
                d = c + 1
                f.write(f"f {a}/{a}/1 {b}/{b}/1 {d}/{d}/1\n")
                f.write(f"f {a}/{a}/1 {d}/{d}/1 {c}/{c}/1\n")


def add_flag(world, idx, x, y, z, yaw, color):
    model = ET.SubElement(world, "model", {"name": f"flag_{idx:02d}"})
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = (
        f"{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.5f}")
    link = ET.SubElement(model, "link", {"name": "link"})
    _cylinder_visual(link, "pole", "0 0 2.1 0 0 0", 0.03, 4.2,
                     (0.62, 0.63, 0.65))
    vis = ET.SubElement(link, "visual", {"name": "flag"})
    ET.SubElement(vis, "pose").text = "0 0 3.60 0 0 0"
    ET.SubElement(vis, "cast_shadows").text = "true"
    geo = ET.SubElement(vis, "geometry")
    mesh = ET.SubElement(geo, "mesh")
    ET.SubElement(mesh, "uri").text = "model://flag/meshes/flag.obj"
    _sdf_material(vis, color, roughness=0.8, double_sided=True)


def add_flags(world, field_dir, ctx, count, rng):
    if count <= 0:
        return 0
    write_flag_obj(os.path.join(field_dir, "flag", "meshes", "flag.obj"))
    if ctx.get("barrier_shape") == "rectangle":
        bx0, bx1 = ctx["xb"], ctx["xf"]
        cx = 0.5 * (bx0 + bx1)
        cy = 0.5 * (ctx["barrier_yl"] + ctx["barrier_yr"])
        rx = 0.5 * (bx1 - bx0) + 2.0
        ry = 0.5 * (ctx["barrier_yr"] - ctx["barrier_yl"]) + 2.0
    else:
        cx, cy = ctx["field_center"]
        x0, x1 = ctx["x0"], ctx["x1"]
        margin = ctx["margin"]
        max_off, min_off = ctx["max_off"], ctx["min_off"]
        rx = 0.5 * (x1 - x0) + margin + 2.0
        ry = 0.5 * (max_off - min_off) + margin + 2.0
    angle0 = math.pi / count
    placed = 0
    for i in range(count):
        angle = angle0 + 2 * math.pi * i / count
        x = cx + rx * math.cos(angle)
        y = cy + ry * math.sin(angle)
        z = ctx["height"](x, y)
        add_flag(world, i, x, y, z, rng.uniform(0, 2 * math.pi),
                 rng.choice(FLAG_COLORS))
        placed += 1
    return placed


def add_nature_props(world, ctx, trees, pavilions, counts, rng):
    """Scatter low-poly bushes, rocks, and grass outside the barrier."""
    x0, x1, xb, xf = ctx["x0"], ctx["x1"], ctx["xb"], ctx["xf"]
    left, right, height = ctx["left"], ctx["right"], ctx["height"]
    occupied = []

    def valid(x, y, clearance):
        if not _outside_barrier(ctx, x, y, clearance=1.5):
            return False
        if any(math.hypot(x - tx, y - ty) < clearance for tx, ty in trees):
            return False
        if any(abs(x - px) < 3.2 and abs(y - py) < 3.2
               for px, py in pavilions):
            return False
        return not any(math.hypot(x - px, y - py) < 0.9
                       for px, py in occupied)

    def place(models, count, clearance, tag):
        placed = 0
        for i in range(count):
            for _ in range(count * 80):
                band = rng.random()
                if band < 0.55:
                    x = rng.uniform(xf + 2.5, xf + 12.0)
                    y = rng.uniform(-13.0, 13.0)
                elif band < 0.80:
                    side = rng.choice((-1, 1))
                    x = rng.uniform(x0 + 0.5, x1 - 0.5)
                    if ctx.get("barrier_shape") == "rectangle":
                        base = (ctx["barrier_yl"] if side < 0
                                else ctx["barrier_yr"])
                    else:
                        base = left(x) if side < 0 else right(x)
                    y = base + side * rng.uniform(2.5, 8.5)
                else:
                    # A little foreground interest behind the robot, outside
                    # the near walkers' lanes.
                    side = rng.choice((-1, 1))
                    x = rng.uniform(xb - 8.0, xb - 2.0)
                    y = side * rng.uniform(6.0, 10.0)
                if valid(x, y, clearance):
                    break
            else:
                continue
            occupied.append((x, y))
            inc = ET.SubElement(world, "include")
            ET.SubElement(inc, "uri").text = f"model://{rng.choice(models)}"
            ET.SubElement(inc, "name").text = f"{tag}_{i:02d}"
            ET.SubElement(inc, "pose").text = (
                f"{x:.3f} {y:.3f} {height(x, y):.3f} 0 0 "
                f"{rng.uniform(0, 2 * math.pi):.5f}")
            placed += 1
        return placed

    bushes, rocks, grass = counts
    return (place(BUSH_MODELS, bushes, 1.3, "bush"),
            place(ROCK_MODELS, rocks, 1.0, "rock"),
            place(GRASS_MODELS, grass, 0.5, "grass"))


def add_scenery(world, args, ctx, field_dir, rng):
    pavilions = add_pavilions(world, field_dir, ctx, args.num_pavilions, rng)
    spectators = add_spectators(world, ctx, args.num_spectators, rng)
    outside = add_outside_walkers(world, ctx, args.num_dynamic_spectators, rng)
    inside = add_inside_walkers(world, ctx, args.humans_inside, rng)
    trees = add_trees(world, ctx, args.num_trees, pavilions, rng)
    flags = add_flags(world, field_dir, ctx, args.num_flags, rng)
    bushes, rocks, grass = add_nature_props(
        world, ctx, trees, pavilions,
        (args.num_bushes, args.num_rocks, args.num_grass), rng)
    return {
        "pavilions": len(pavilions),
        "spectators": spectators,
        "dynamic_spectators": outside,
        "inside_walkers": inside,
        "trees": len(trees),
        "flags": flags,
        "bushes": bushes,
        "rocks": rocks,
        "grass": grass,
    }


HEADLAND_OFFSET = 0.5


def make_field_layout(args, seed, x0, x1, offsets, curve, curve0,
                      plants, variants):
    """Build the field geometry JSON shared by navigation and evaluation.

    Route points and plant positions are expressed in the robot's odometry
    frame: origin at the spawn pose, +X forward, +Y left.  ``start_pose`` gives
    the corresponding Gazebo world pose so the evaluator can map back to world
    coordinates.
    """
    near_x = x0 - HEADLAND_OFFSET
    far_x = x1 + HEADLAND_OFFSET
    start_y = (0.5 * (offsets[0] + offsets[1])
               if len(offsets) >= 2 else args.field_offset_y)

    def odom(x, y):
        return {"x": x - near_x, "y": y - start_y}

    gaps = []
    for g in range(max(0, len(offsets) - 1)):
        gap_off = 0.5 * (offsets[g] + offsets[g + 1])
        points = [odom(near_x, gap_off), odom(x0, gap_off)]
        for k in range(1, 21):
            x = x0 + (x1 - x0) * k / 20.0
            points.append(odom(x, gap_off + curve(x) - curve0))
        points.append(odom(far_x, gap_off + curve(far_x) - curve0))
        gaps.append({"gap": g, "points": points})
    leaf_by_variant = {v["name"]: v.get("leaf_len", 0.3)
                       for v in variants}
    layout = {
        "version": 1,
        "frame": "odom_at_spawn",
        "seed": seed,
        "num_rows": args.num_rows,
        "num_gaps": len(gaps),
        "start_gap": 0,
        "row_start_x": x0 - near_x,
        "row_end_x": x1 - near_x,
        "near_headland_x": 0.0,
        "far_headland_x": far_x - near_x,
        "headland_offset": HEADLAND_OFFSET,
        "start_pose": {"x": near_x, "y": start_y, "yaw": 0.0},
        "bend_threshold": args.threshold,
        "gap_paths": gaps,
        "plants": [
            {"name": f"maize_{i:03d}",
             "x": p["x"] - near_x, "y": p["y"] - start_y,
             "leaf_radius": leaf_by_variant.get(p["variant"], 0.3)}
            for i, p in enumerate(plants)
        ],
    }
    return layout


def write_layout_file(path, layout):
    path = os.path.abspath(path)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(layout, f, indent=2)


def load_extra_world_plugins(raw_bytes):
    if not raw_bytes:
        return []
    root = ET.fromstring(raw_bytes)
    if root.tag == "plugin":
        return [root]
    if root.tag == "plugins":
        return [child for child in root if child.tag == "plugin"]
    raise RuntimeError(
        "extra world plugin XML must have a <plugin> or <plugins> root")


def write_manifest(field_dir, args, seed, plants, barrier_count, scenery,
                   row_gap_y, row_start_x):
    data = {
        "version": VERSION,
        "seed": seed,
        "args": vars(args),
        "plants": len(plants),
        "physical_plants": sum(1 for p in plants if p["physical"]),
        "barriers": barrier_count,
        "rows": args.num_rows,
        "barrier_shape": args.barrier_shape,
        "row_gap_y": row_gap_y,
        "row_start_x": row_start_x,
        "lidar_backend": args.lidar_backend,
        "scenery": scenery,
        "layout_file": "layout.json",
    }
    with open(os.path.join(field_dir, "manifest.json"), "w") as f:
        json.dump(data, f, indent=2)


def main():
    args = parse_args()
    package_share = args.package_share
    if not package_share:
        try:
            from ament_index_python.packages import get_package_share_directory
            package_share = get_package_share_directory("acorn_maize_racer_gazebo")
        except Exception:
            package_share = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    base_world = args.base_world or os.path.join(package_share, "worlds", "acorn_dynamic_base.sdf")
    seed = args.seed
    if seed == 0:
        seed = random.SystemRandom().randint(1, 2**31 - 1)
    extra_plugin_bytes = b""
    if args.extra_world_plugin_file:
        with open(args.extra_world_plugin_file, "rb") as f:
            extra_plugin_bytes = f.read()
        if not extra_plugin_bytes.strip():
            extra_plugin_bytes = b""
    extra_plugin_sha1 = hashlib.sha1(extra_plugin_bytes).hexdigest() if extra_plugin_bytes else ""
    # field parameters are used for the cache key; paths/output-only options are
    # excluded so repeated hackathon runs reuse the same generated field.
    key_data = dict(vars(args))
    for k in ("cache_dir", "regenerate", "package_share", "base_world",
              "output_json", "field_layout_out", "extra_world_plugin_file"):
        key_data.pop(k, None)
    key_data["seed"] = seed
    key_data["extra_world_plugin_sha1"] = extra_plugin_sha1
    key = hashlib.sha1((json.dumps(key_data, sort_keys=True) + str(VERSION)).encode()).hexdigest()[:16]
    field_dir = os.path.join(args.cache_dir, key)
    world_path = os.path.join(field_dir, "field.sdf")
    layout_path = os.path.join(field_dir, "layout.json")

    cache_data = None
    if (not bool_arg(args.regenerate)) and os.path.exists(os.path.join(field_dir, "manifest.json")) \
            and os.path.exists(world_path):
        try:
            with open(os.path.join(field_dir, "manifest.json")) as f:
                cache_data = json.load(f)
        except (OSError, ValueError):
            cache_data = None
        if not isinstance(cache_data, dict) or cache_data.get("version") != VERSION:
            cache_data = None
    if cache_data is not None:
        data = cache_data
        if args.field_layout_out:
            if os.path.exists(layout_path):
                if os.path.abspath(args.field_layout_out) != os.path.abspath(layout_path):
                    os.makedirs(os.path.dirname(os.path.abspath(args.field_layout_out)), exist_ok=True)
                    shutil.copyfile(layout_path, args.field_layout_out)
            elif isinstance(data.get("layout"), dict):
                write_layout_file(args.field_layout_out, data["layout"])
        print(json.dumps({"field_dir": field_dir, "world": world_path,
                          "field_layout": layout_path,
                          "cache_hit": True, "seed": data.get("seed", seed),
                          "plants": data.get("plants", 0),
                          "physical_plants": data.get("physical_plants", 0),
                          "barriers": data.get("barriers", 0),
                          "barrier_shape": data.get("barrier_shape", args.barrier_shape),
                          "row_gap_y": data.get("row_gap_y", []),
                          "row_start_x": data.get("row_start_x", args.field_start_x),
                          "lidar_backend": data.get("lidar_backend", args.lidar_backend),
                          "scenery": data.get("scenery", {})}))
        return

    os.makedirs(field_dir, exist_ok=True)
    rng = random.Random(seed)
    height = make_height(args, seed)

    # texture set for the procedural variants
    tex = os.path.join(field_dir, "textures")
    os.makedirs(tex, exist_ok=True)
    for src, dst in (("textures/leaf.png", "leaf.png"),
                     ("textures/stalk.png", "stalk.png"),
                     ("assets/ground/dirt/dirt_albedo.jpg", "dirt.jpg")):
        shutil.copyfile(os.path.join(package_share, src), os.path.join(tex, dst))

    # field length and row offsets
    row_length = rng.uniform(args.row_length_min, args.row_length_max)
    x0 = args.field_start_x
    x1 = x0 + row_length
    gaps = [rng.uniform(args.row_width_min, args.row_width_max)
            for _ in range(max(0, args.num_rows - 1))]
    total = sum(gaps)
    offsets = []
    cur = args.field_offset_y - total * 0.5
    for i in range(args.num_rows):
        offsets.append(cur)
        if i < len(gaps):
            cur += gaps[i]
    min_off, max_off = min(offsets), max(offsets)
    row_gap_y = [0.5 * (offsets[i] + offsets[i + 1])
                 for i in range(len(offsets) - 1)]

    # shared curved centerline
    phases = [rng.uniform(0, 2 * math.pi) for _ in range(max(1, args.curve_harmonics))]
    amps = [args.curve_amplitude * (0.55 ** k) for k in range(max(1, args.curve_harmonics))]
    wls = [args.curve_wavelength * (1.7 ** k) for k in range(max(1, args.curve_harmonics))]

    def curve(x):
        if not bool_arg(args.curve_enable):
            return 0.0
        return sum(a * math.sin(2 * math.pi * x / wl + ph)
                   for a, wl, ph in zip(amps, wls, phases))
    curve0 = curve(x0)

    def row_y(x, off):
        return off + curve(x) - curve0

    margin = args.barrier_margin
    xb = x0 - margin
    xf = x1 + margin
    yl0 = min_off - margin
    yr0 = max_off + margin

    def left(x):
        return yl0 + curve(x) - curve0

    def right(x):
        return yr0 + curve(x) - curve0

    barrier_yl = None
    barrier_yr = None
    if args.barrier_shape == "rectangle":
        # Tight axis-aligned box around the curved rows plus barrier_margin.
        # The sampled extrema include the endpoint shifts, so every row is at
        # least barrier_margin away from all four rectangle sides.
        n = max(200, int(math.ceil((x1 - x0) / 0.01)))
        shift_min = 0.0
        shift_max = 0.0
        for i in range(n + 1):
            shift = curve(x0 + (x1 - x0) * i / n) - curve0
            shift_min = min(shift_min, shift)
            shift_max = max(shift_max, shift)
        barrier_yl = min_off - margin + shift_min
        barrier_yr = max_off + margin + shift_max

    # variant pool, one height class per step
    variants = []
    nvar = max(1, args.plant_variants)
    for i in range(nvar):
        h = args.height_min if nvar == 1 else args.height_min + (args.height_max - args.height_min) * i / (nvar - 1)
        name = f"maize_var_{i:02d}"
        outdir = os.path.join(field_dir, name)
        mg.write_variant(outdir, name, h, seed + 101 * i, tex,
                         mound=bool_arg(args.dirt_piles),
                         mound_radius=args.dirt_pile_radius,
                         mound_height=args.dirt_pile_height)
        variant_params = mg.variant_params(h, seed + 101 * i)
        variants.append({"name": name, "height": h,
                         "hsplit": variant_params["hsplit"],
                         "leaf_len": variant_params["leaf_len"]})
    mm.write_models(field_dir, variants, threshold=args.threshold,
                    stiffness=args.plant_stiffness,
                    damping=args.plant_damping,
                    lod_enabled=args.plant_lod,
                    lod_activation=args.lod_activation_radius,
                    lod_deactivation=args.lod_deactivation_radius,
                    lod_rate=args.lod_rate)

    # plants along the rows
    plants = []
    for ri, off in enumerate(offsets):
        spacing = rng.uniform(args.plant_spacing_min, args.plant_spacing_max)
        x = x0 + rng.uniform(0, spacing)
        while x <= x1:
            y = row_y(x, off)
            z = height(x, y) + 0.003
            desired = rng.uniform(args.height_min, args.height_max)
            v = min(variants, key=lambda q: abs(q["height"] - desired))
            yaw = rng.uniform(0, 2 * math.pi)
            plants.append({"x": x, "y": y, "z": z, "yaw": yaw,
                           "variant": v["name"], "height": v["height"],
                           "row": ri,
                           "physical": True})
            x += rng.uniform(args.plant_spacing_min, args.plant_spacing_max)
    # physics budget
    if args.physics_mode == "visual":
        for p in plants:
            p["physical"] = False
    elif args.physics_mode == "near":
        for p in plants:
            p["physical"] = p["x"] <= x0 + args.physics_length
    elif len(plants) > args.max_physical_plants:
        for p in plants[args.max_physical_plants:]:
            p["physical"] = False

    # world
    tree = ET.parse(base_world)
    world = tree.getroot().find("world")
    configure_world(world, args.lidar_backend,
                    map_rate=args.lidar_map_rate,
                    delta_trans=args.lidar_map_delta_trans,
                    delta_rot=args.lidar_map_delta_rot,
                    physics_step=args.physics_step)
    # remove scene/light/ground/wind if a template contains them
    for tag in ("scene", "light", "wind"):
        for el in list(world.findall(tag)):
            world.remove(el)
    for el in list(world.findall("model")):
        if el.get("name") == "ground_plane":
            world.remove(el)
    add_scene(world, args)
    terrain_bounds = (min(-30.0, xb - 20), max(60.0, xf + 20),
                      min(-30.0, left(0) - 20), max(30.0, right(0) + 20))
    add_terrain(world, field_dir, args, height, terrain_bounds)
    add_field_patch(world, field_dir, args, height, (xb, xf, left, right))

    for i, p in enumerate(plants):
        name = f"maize_{i:03d}"
        add_plant(world, name, p["variant"],
                  p["x"], p["y"], p["z"], p["yaw"], p["physical"])
    barrier_count = add_barriers(world, args, left, right, xb, xf, height,
                                 barrier_yl, barrier_yr)

    scenery_rng = random.Random(seed + 7717)
    scenery_ctx = {
        "x0": x0, "x1": x1, "xb": xb, "xf": xf,
        "margin": margin, "min_off": min_off, "max_off": max_off,
        "offsets": offsets, "curve": curve, "curve0": curve0,
        "left": left, "right": right, "height": height,
        "barrier_shape": args.barrier_shape,
        "barrier_yl": barrier_yl, "barrier_yr": barrier_yr,
        "field_center": (0.5 * (x0 + x1), args.field_offset_y),
        "proxies": [],
    }
    scenery = add_scenery(world, args, scenery_ctx, field_dir, scenery_rng)
    add_human_kick_plugin(world, args, scenery)
    add_actor_proxy_plugin(world, scenery_ctx["proxies"])
    for extra_plugin in load_extra_world_plugins(extra_plugin_bytes):
        world.append(extra_plugin)

    layout = make_field_layout(
        args, seed, x0, x1, offsets, curve, curve0, plants, variants)
    write_layout_file(layout_path, layout)
    if args.field_layout_out and (
            os.path.abspath(args.field_layout_out) != os.path.abspath(layout_path)):
        write_layout_file(args.field_layout_out, layout)

    ET.indent(world, space="  ")
    with open(world_path, "wb") as f:
        tree.write(f, encoding="utf-8", xml_declaration=True)
    write_manifest(field_dir, args, seed, plants, barrier_count, scenery,
                   row_gap_y, x0)
    print(json.dumps({"field_dir": field_dir, "world": world_path,
                      "field_layout": layout_path,
                      "cache_hit": False, "seed": seed,
                      "plants": len(plants),
                      "physical_plants": sum(1 for p in plants if p["physical"]),
                      "barriers": barrier_count,
                      "barrier_shape": args.barrier_shape,
                      "row_gap_y": row_gap_y, "row_start_x": x0,
                      "lidar_backend": args.lidar_backend,
                      "scenery": scenery}))


if __name__ == "__main__":
    main()
