#!/usr/bin/env python3
"""Generate a randomized, scenic open race track through a maize field.

Start and finish are distinct points; ``--track-length`` is the centerline
length in metres between them (default 500 m).  The course runs over rolling
grass terrain with no dirt ribbon or curbs, plus start/finish gantries,
checkered start/finish lines, maize borders, hay bales, flags, trees, rocks,
bushes, grass, spectators and event pavilions.
"""
import argparse
import hashlib
import json
import math
import os
import random
import sys
import xml.etree.ElementTree as ET

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import generate_maize_field as gm
import race_track_border as rtb
import race_track_geometry as rtg
from lidar_backend import DEFAULT_LIDAR_BACKEND, LIDAR_BACKENDS, configure_world

VERSION = 11
SPAWN_DROP = 0.06


def bool_arg(value):
    return str(value).lower() not in ("0", "false", "no", "off", "")


def parse_args():
    p = argparse.ArgumentParser()
    p.add_argument("--seed", type=int, default=42)
    p.add_argument("--track-length", type=float, default=500.0)
    p.add_argument("--track-width", type=float, default=5.0)
    p.add_argument("--track-curve-count", type=int, default=8)
    p.add_argument("--track-curve-angle-deg", type=float, default=25.0)
    p.add_argument("--track-resolution", type=float, default=1.0)
    p.add_argument("--track-lead-in", type=float, default=5.0)
    p.add_argument("--track-run-off", type=float, default=10.0)
    p.add_argument("--spawn-back", type=float, default=2.5)
    p.add_argument("--terrain-amplitude", type=float, default=2.0)
    p.add_argument("--terrain-wavelength", type=float, default=75.0)
    p.add_argument("--terrain-roughness", type=int, default=3)
    p.add_argument("--terrain-resolution", type=float, default=2.0)
    p.add_argument("--ground-texture", default="grass", choices=("dirt", "grass"))
    p.add_argument("--ground-texture-scale", type=float, default=4.0)
    p.add_argument("--border-rows", type=int, default=2)
    p.add_argument("--border-spacing", type=float, default=1.0)
    p.add_argument("--border-offset", type=float, default=1.15)
    p.add_argument("--border-row-spacing", type=float, default=0.85)
    p.add_argument("--border-height-min", type=float, default=1.3)
    p.add_argument("--border-height-max", type=float, default=2.0)
    p.add_argument("--border-variants", type=int, default=8)
    p.add_argument("--border-leaf-count", type=int, default=6)
    p.add_argument("--border-leaf-segments", type=int, default=4)
    p.add_argument("--border-chunk-length", type=float, default=25.0)
    p.add_argument("--border-clear-zone", type=float, default=5.0)
    p.add_argument("--border-physics-mode", default="all",
                   choices=("all", "visual"))
    p.add_argument("--border-interaction-radius", type=float, default=5.0)
    p.add_argument("--threshold", type=float, default=0.65)
    p.add_argument("--plant-stiffness", type=float, default=2.5)
    p.add_argument("--plant-damping", type=float, default=0.9)
    p.add_argument("--num-hay-bales", type=int, default=32)
    p.add_argument("--num-flags", type=int, default=24)
    p.add_argument("--num-pavilions", type=int, default=2)
    p.add_argument("--num-spectators", type=int, default=16)
    p.add_argument("--num-dynamic-spectators", type=int, default=2)
    p.add_argument("--num-trees", type=int, default=45)
    p.add_argument("--num-bushes", type=int, default=50)
    p.add_argument("--num-rocks", type=int, default=25)
    p.add_argument("--num-grass", type=int, default=80)
    p.add_argument("--sky-cubemap", default="acorn_maize_racer_gazebo/assets/sky/yokohama2.dds")
    p.add_argument("--sun-azimuth", type=float, default=135.0)
    p.add_argument("--sun-elevation", type=float, default=45.0)
    p.add_argument("--fog-start", type=float, default=70.0)
    p.add_argument("--fog-end", type=float, default=260.0)
    p.add_argument("--wind-speed", type=float, default=2.2)
    p.add_argument("--wind-direction", type=float, default=0.0)
    p.add_argument("--wind-gust-amplitude", type=float, default=0.25)
    p.add_argument("--wind-gust-period", type=float, default=8.0)
    p.add_argument("--wind-noise", type=float, default=0.15)
    p.add_argument("--wind-force-scale", type=float, default=2.0)
    p.add_argument("--physics-step", type=float, default=0.008)
    p.add_argument("--lidar-map-rate", type=float, default=10.0)
    p.add_argument("--lidar-map-delta-trans", type=float, default=0.01)
    p.add_argument("--lidar-map-delta-rot", type=float, default=0.01)
    p.add_argument("--lidar-backend", default=DEFAULT_LIDAR_BACKEND,
                   choices=LIDAR_BACKENDS)
    p.add_argument("--track-layout-out", default="")
    p.add_argument("--cache-dir", default="/tmp/acorn_race_track")
    p.add_argument("--regenerate", default="false")
    p.add_argument("--package-share", default="")
    p.add_argument("--base-world", default="")
    p.add_argument("--output-json", default="true")
    return p.parse_args()


def make_height(args, seed):
    def height(x, y):
        amp = args.terrain_amplitude
        wl = max(4.0, args.terrain_wavelength)
        total = 0.0
        for octave in range(max(1, args.terrain_roughness)):
            total += amp * (gm._value_noise(x / wl, y / wl,
                                            seed + 37 * octave) * 2.0 - 1.0)
            amp *= 0.5
            wl *= 0.5
        return total
    return height


class TrackDistance:
    def __init__(self, points, cell=12.0):
        self.points = points
        self.cell = cell
        self.grid = {}
        for x, y in points:
            key = (int(math.floor(x / cell)), int(math.floor(y / cell)))
            self.grid.setdefault(key, []).append((x, y))

    def distance(self, x, y):
        cx, cy = int(math.floor(x / self.cell)), int(math.floor(y / self.cell))
        best, found = 1e18, False
        for ring in range(0, 4):
            for ix in range(cx - ring, cx + ring + 1):
                for iy in range(cy - ring, cy + ring + 1):
                    if max(abs(ix - cx), abs(iy - cy)) != ring:
                        continue
                    for px, py in self.grid.get((ix, iy), ()):
                        found = True
                        d = (px - x) ** 2 + (py - y) ** 2
                        if d < best:
                            best = d
            if found and ring >= 1:
                break
        return math.sqrt(best) if best < 1e17 else 1e9


def add_race_terrain(world, field_dir, args, height, bounds):
    x0, x1, y0, y1 = bounds
    terrain_dir = os.path.join(field_dir, "terrain")
    gm.write_grid_obj(os.path.join(terrain_dir, "meshes", "terrain.obj"),
                      x0, x1, y0, y1, args.terrain_resolution, height,
                      args.ground_texture_scale, 0.0)
    gm.write_grid_obj(os.path.join(terrain_dir, "meshes", "terrain_collision.obj"),
                      x0, x1, y0, y1, args.terrain_resolution, height,
                      10.0, 0.0)
    tex = args.ground_texture
    maps = {
        "albedo": f"model://acorn_maize_racer_gazebo/assets/ground/{tex}/{tex}_albedo.jpg",
        "normal": f"model://acorn_maize_racer_gazebo/assets/ground/{tex}/{tex}_normal.jpg",
        "roughness": f"model://acorn_maize_racer_gazebo/assets/ground/{tex}/{tex}_roughness.jpg",
    }
    model = ET.SubElement(world, "model", {"name": "terrain"})
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", {"name": "link"})
    col = ET.SubElement(link, "collision", {"name": "collision"})
    geo = ET.SubElement(col, "geometry")
    ET.SubElement(ET.SubElement(geo, "mesh"), "uri").text = (
        "model://terrain/meshes/terrain_collision.obj")
    vis = ET.SubElement(link, "visual", {"name": "visual"})
    geo = ET.SubElement(vis, "geometry")
    ET.SubElement(ET.SubElement(geo, "mesh"), "uri").text = (
        "model://terrain/meshes/terrain.obj")
    gm.material(vis, maps)


def add_flags(world, field_dir, track, args, height, rng):
    if args.num_flags <= 0:
        return
    gm.write_flag_obj(os.path.join(field_dir, "flag", "meshes", "flag.obj"))
    rows = max(0, int(args.border_rows))
    border_outer = args.track_width * 0.5 + args.border_offset + \
        max(0, rows - 1) * args.border_row_spacing
    total = track.length + track.lead_in + track.run_off
    start = -track.lead_in + 4.0
    span = max(1.0, total - 8.0)
    for i in range(args.num_flags):
        s = start + span * i / max(1, args.num_flags)
        if abs(s) < 1.6 or abs(s - track.length) < 1.6:
            continue
        side = 1.0 if i % 2 == 0 else -1.0
        state = track.pose(s)
        extra = border_outer + 0.8 + rng.uniform(0.0, 0.4)
        x = state["x"] + state["nx"] * side * extra
        y = state["y"] + state["ny"] * side * extra
        gm.add_flag(world, i, x, y, height(x, y),
                    rng.uniform(0.0, 2.0 * math.pi),
                    rng.choice(gm.FLAG_COLORS))


def add_hay_bales(world, field_dir, track, args, height):
    count = max(0, int(args.num_hay_bales))
    if count <= 0:
        return 0
    offset = args.track_width * 0.5 + 0.32
    start = -track.lead_in + 2.0
    end = track.length + track.run_off - 2.0
    placed = 0
    for i in range(count):
        frac = (i + 0.5) / count
        s = start + (end - start) * frac
        if abs(s) < 1.8 or abs(s - track.length) < 1.8:
            continue
        side = 1.0 if i % 2 == 0 else -1.0
        state = track.pose(s)
        x = state["x"] + state["nx"] * side * offset
        y = state["y"] + state["ny"] * side * offset
        inc = ET.SubElement(world, "include")
        ET.SubElement(inc, "uri").text = "model://hay_bale"
        ET.SubElement(inc, "name").text = f"hay_bale_{placed:03d}"
        ET.SubElement(inc, "pose").text = (
            f"{x:.4f} {y:.4f} {height(x, y) + 0.01:.4f} "
            f"0 0 {state['heading']:.5f}")
        placed += 1
    return placed


def add_pavilions(world, field_dir, track, args, height, rng):
    count = max(0, int(args.num_pavilions))
    if count <= 0:
        return []
    gm.write_pavilion_roof(os.path.join(field_dir, "pavilion", "meshes", "roof.obj"))
    rows = max(0, int(args.border_rows))
    border_outer = args.track_width * 0.5 + args.border_offset + \
        max(0, rows - 1) * args.border_row_spacing
    distance = border_outer + 8.5
    placed = []
    for i in range(count):
        zone_s = 0.0 if i % 2 == 0 else track.length
        along = (-2.5 if zone_s == 0.0 else 2.5)
        side = 1.0 if (i // 2) % 2 == 0 else -1.0
        state = track.pose(zone_s + along)
        x = state["x"] + state["nx"] * side * distance
        y = state["y"] + state["ny"] * side * distance
        yaw = math.atan2(state["y"] - y, state["x"] - x)
        trim = (0.06, 0.24, 0.58) if i % 2 == 0 else (0.62, 0.10, 0.10)
        gm.add_pavilion(world, i, x, y, height(x, y), yaw, trim)
        placed.append((x, y))
    return placed


def add_spectators(world, track, args, height, rng):
    proxies = []
    zones = (0.0, track.length)
    slots = [(-3.2, 0), (-1.0, 0), (1.2, 0), (3.4, 0),
             (-2.1, 1), (0.1, 1), (2.3, 1)]
    for i in range(max(0, int(args.num_spectators))):
        zone_s = zones[i % 2]
        side = -1.0 if ((i // 2) % 2) == 0 else 1.0
        slot = slots[(i // 4) % len(slots)]
        along, row = slot
        if i // 4 >= len(slots) * 2:
            row += (i // 4) // (len(slots) * 2)
        s = zone_s + along
        lateral = args.track_width * 0.5 + 1.35 + row * 0.65
        state = track.pose(s)
        x = state["x"] + state["nx"] * side * lateral
        y = state["y"] + state["ny"] * side * lateral
        scale = rng.uniform(0.95, 1.05)
        z = height(x, y) + gm.ACTOR_CENTER_Z * scale
        center_x, center_y = track.xy(s)
        yaw = math.atan2(center_y - y, center_x - x)
        gm.add_actor(world, f"spectator_{i:02d}", rng.choice(gm.HUMAN_VARIANTS),
                     "stand", scale,
                     [(0.0, x, y, z, yaw), (45.0, x, y, z, yaw)])
    for i in range(max(0, int(args.num_dynamic_spectators))):
        zone_s = zones[i % 2]
        side = -1.0 if ((i // 2) % 2) == 0 else 1.0
        lateral = args.track_width * 0.5 + 2.8 + 0.55 * (i // 4)
        path = []
        for s in (zone_s - 4.0, zone_s + 4.0):
            state = track.pose(s)
            path.append((state["x"] + state["nx"] * side * lateral,
                         state["y"] + state["ny"] * side * lateral))
        speed = rng.uniform(0.75, 1.05)
        scale = rng.uniform(0.95, 1.05)
        wps = gm._line_waypoints(path, speed, height,
                                 gm.ACTOR_CENTER_Z * scale + 0.02)
        gm.add_actor(world, f"walker_out_{i:02d}", rng.choice(gm.HUMAN_VARIANTS),
                     "walk", scale, wps, proxies=proxies)
    return proxies


def scatter_props(world, track, args, height, rng, terrain_bounds, pavilions):
    rows = max(0, int(args.border_rows))
    border_outer = args.track_width * 0.5 + args.border_offset + \
        max(0, rows - 1) * args.border_row_spacing + 0.8
    dist = TrackDistance(track.scenery_points())
    xmin, xmax, ymin, ymax = terrain_bounds
    occupied = []
    placed_counts = {}
    pav_avoid = [(px, py, 5.6) for px, py in pavilions]

    def valid(x, y, clearance, min_spacing):
        if not (xmin + 3 <= x <= xmax - 3 and ymin + 3 <= y <= ymax - 3):
            return False
        if dist.distance(x, y) < clearance:
            return False
        if any(math.hypot(x - px, y - py) < radius
               for px, py, radius in pav_avoid):
            return False
        return not any(math.hypot(x - px, y - py) < min_spacing
                       for px, py in occupied)

    def place(models, count, tag, clearance, spacing, near_bias):
        placed = 0
        total = max(0, int(count))
        for i in range(total):
            for _ in range(100):
                if rng.random() < near_bias:
                    s = rng.uniform(-track.lead_in, track.length + track.run_off)
                    side = rng.choice((-1.0, 1.0))
                    extra = rng.uniform(0.0, 14.0)
                    state = track.pose(s)
                    x = state["x"] + state["nx"] * side * (clearance + extra)
                    y = state["y"] + state["ny"] * side * (clearance + extra)
                else:
                    x = rng.uniform(xmin + 4.0, xmax - 4.0)
                    y = rng.uniform(ymin + 4.0, ymax - 4.0)
                if valid(x, y, clearance, spacing):
                    break
            else:
                continue
            occupied.append((x, y))
            inc = ET.SubElement(world, "include")
            ET.SubElement(inc, "uri").text = f"model://{rng.choice(models)}"
            ET.SubElement(inc, "name").text = f"{tag}_{i:02d}"
            ET.SubElement(inc, "pose").text = (
                f"{x:.3f} {y:.3f} {height(x, y):.3f} 0 0 "
                f"{rng.uniform(0.0, 2.0 * math.pi):.5f}")
            placed += 1
        placed_counts[tag] = placed

    for px, py, radius in pav_avoid:
        occupied.append((px, py))
    # Place trees first, then lower props.
    place(gm.TREE_MODELS, args.num_trees, "tree", border_outer + 2.0,
          4.5, 0.55)
    # Keep pavilion occupancy in spacing checks but not counted as tree.
    place(gm.BUSH_MODELS, args.num_bushes, "bush", border_outer + 0.6,
          2.0, 0.65)
    place(gm.ROCK_MODELS, args.num_rocks, "rock", border_outer + 0.3,
          1.6, 0.65)
    place(gm.GRASS_MODELS, args.num_grass, "grass", border_outer + 0.05,
          0.9, 0.75)
    return placed_counts


def write_json(path, data):
    path = os.path.abspath(path)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2)


def _parse_pose(text):
    values = [float(v) for v in (text or "").split()]
    while len(values) < 6:
        values.append(0.0)
    return values[:6]


def write_centerline(path, track):
    with open(path, "w", encoding="utf-8") as f:
        for s in track.s_values:
            x, y = track.xy(s)
            f.write(f"{s:.6f} {x:.5f} {y:.5f}\n")


def write_eval_objects(world, path, args):
    """Write approximate footprints for non-maize objects to detect touches."""
    pillar_y = args.track_width * 0.5 + 0.55
    with open(path, "w", encoding="utf-8") as f:
        for child in world:
            if child.tag == "include":
                name = child.findtext("name", "")
                pose = _parse_pose(child.findtext("pose", ""))
                x, y, yaw = pose[0], pose[1], pose[5]
                if name.startswith("hay_bale_"):
                    f.write(f"box {name} {x:.5f} {y:.5f} {yaw:.5f} "
                            "0.60000 0.27500\n")
                elif name.startswith("tree_"):
                    f.write(f"circle {name} - {x:.5f} {y:.5f} 0.45000\n")
                elif name.startswith("bush_"):
                    f.write(f"circle {name} - {x:.5f} {y:.5f} 0.50000\n")
                elif name.startswith("rock_"):
                    f.write(f"circle {name} - {x:.5f} {y:.5f} 0.40000\n")
                elif name.startswith("grass_"):
                    f.write(f"circle {name} - {x:.5f} {y:.5f} 0.15000\n")
            elif child.tag == "model":
                name = child.get("name", "")
                pose = _parse_pose(child.findtext("pose", ""))
                x, y, yaw = pose[0], pose[1], pose[5]
                if name.startswith("flag_"):
                    f.write(f"circle {name} - {x:.5f} {y:.5f} 0.10000\n")
                elif name.startswith("pavilion_"):
                    f.write(f"box {name} {x:.5f} {y:.5f} {yaw:.5f} "
                            "3.15000 3.15000\n")
                elif name in ("start_gantry", "finish_gantry"):
                    for side in (-1.0, 1.0):
                        local_y = side * pillar_y
                        px = x - math.sin(yaw) * local_y
                        py = y + math.cos(yaw) * local_y
                        f.write(f"box {name} {px:.5f} {py:.5f} {yaw:.5f} "
                                "0.36000 0.36000\n")
            elif child.tag == "actor":
                name = child.get("name", "")
                waypoint_pose = child.find(
                    "./script/trajectory/waypoint/pose")
                if waypoint_pose is None or not waypoint_pose.text:
                    continue
                pose = _parse_pose(waypoint_pose.text)
                x, y = pose[0], pose[1]
                follow = f"{name}_lidar"
                f.write(f"circle {name} {follow} {x:.5f} {y:.5f} 0.28000\n")


def add_eval_plugin(world, field_dir, track, args):
    plugin = ET.SubElement(world, "plugin", {
        "filename": "libacorn_race_evaluator.so",
        "name": "acorn::RaceEvaluator"})
    ET.SubElement(plugin, "centerline_file").text = os.path.abspath(
        os.path.join(field_dir, "track_centerline.txt"))
    ET.SubElement(plugin, "objects_file").text = os.path.abspath(
        os.path.join(field_dir, "race_objects.txt"))
    plants_path = os.path.join(field_dir, "border_plants.txt")
    if os.path.exists(plants_path):
        ET.SubElement(plugin, "plants_file").text = os.path.abspath(plants_path)
    ET.SubElement(plugin, "robot_model").text = "acorn"
    ET.SubElement(plugin, "robot_link").text = "base_footprint"
    ET.SubElement(plugin, "track_length").text = f"{track.length:.5f}"
    ET.SubElement(plugin, "time_limit").text = "180.0"
    ET.SubElement(plugin, "report_file").text = "/tmp/acorn_race_evaluation.json"


def main():
    args = parse_args()
    package_share = args.package_share
    if not package_share:
        try:
            from ament_index_python.packages import get_package_share_directory
            package_share = get_package_share_directory("acorn_maize_racer_gazebo")
        except Exception:
            package_share = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        args.package_share = package_share
    base_world = args.base_world or os.path.join(
        package_share, "worlds", "acorn_dynamic_base.sdf")
    seed = args.seed
    if seed == 0:
        seed = random.SystemRandom().randint(1, 2 ** 31 - 1)

    key_data = dict(vars(args))
    for key in ("cache_dir", "regenerate", "package_share", "base_world",
                "output_json", "track_layout_out"):
        key_data.pop(key, None)
    key_data["seed"] = seed
    key = hashlib.sha1((json.dumps(key_data, sort_keys=True) + str(VERSION)).encode()).hexdigest()[:16]
    field_dir = os.path.join(args.cache_dir, key)
    world_path = os.path.join(field_dir, "field.sdf")
    manifest_path = os.path.join(field_dir, "manifest.json")
    layout_path = os.path.join(field_dir, "track_layout.json")

    cached = None
    if (not bool_arg(args.regenerate)) and os.path.exists(manifest_path) \
            and os.path.exists(world_path) and os.path.exists(layout_path):
        try:
            with open(manifest_path, encoding="utf-8") as f:
                cached = json.load(f)
        except (OSError, ValueError):
            cached = None
        if not isinstance(cached, dict) or cached.get("version") != VERSION:
            cached = None
    if cached is not None:
        summary = cached
        summary["cache_hit"] = True
        summary["world"] = world_path
        summary["track_dir"] = field_dir
        summary["track_layout"] = layout_path
        if args.track_layout_out and os.path.abspath(args.track_layout_out) != os.path.abspath(layout_path):
            write_json(args.track_layout_out,
                       json.load(open(layout_path, encoding="utf-8")))
        print(json.dumps(summary))
        return

    os.makedirs(field_dir, exist_ok=True)
    track_rng = random.Random(seed + 17)
    rows = max(0, int(args.border_rows))
    min_clearance = (
        args.track_width + 2.0 * args.border_offset
        + 2.0 * max(0, rows - 1) * args.border_row_spacing + 4.0)
    track = rtg.RaceTrack.generate(
        args.track_length, args.track_curve_count,
        args.track_curve_angle_deg, args.track_resolution,
        args.track_lead_in, args.track_run_off, track_rng,
        min_clearance=min_clearance)
    height = make_height(args, seed)
    points = track.scenery_points()
    min_x = min(p[0] for p in points)
    max_x = max(p[0] for p in points)
    min_y = min(p[1] for p in points)
    max_y = max(p[1] for p in points)
    margin = max(42.0, args.track_width * 0.5 + args.border_offset +
                 rows * args.border_row_spacing + 32.0)
    terrain_bounds = (min_x - margin, max_x + margin,
                      min_y - margin, max_y + margin)

    tree = ET.parse(base_world)
    world = tree.getroot().find("world")
    configure_world(world, args.lidar_backend,
                    map_rate=args.lidar_map_rate,
                    delta_trans=args.lidar_map_delta_trans,
                    delta_rot=args.lidar_map_delta_rot,
                    physics_step=args.physics_step)
    for tag in ("scene", "light", "wind"):
        for el in list(world.findall(tag)):
            world.remove(el)
    for el in list(world.findall("model")):
        if el.get("name") == "ground_plane":
            world.remove(el)
    gm.add_scene(world, args)
    add_race_terrain(world, field_dir, args, height, terrain_bounds)
    rtg.add_markings(world, field_dir, track, args, height)
    rtg.add_gantry(world, field_dir, "start_gantry", "START", track,
                   0.0, args, height, accent=(0.05, 0.45, 0.18))
    rtg.add_gantry(world, field_dir, "finish_gantry", "FINISH", track,
                   track.length, args, height, accent=(0.72, 0.08, 0.06))
    plants = rtb.add_maize_border(world, field_dir, track, args, height, seed)
    scenery_rng = random.Random(seed + 7717)
    add_flags(world, field_dir, track, args, height, scenery_rng)
    hay_bales = add_hay_bales(world, field_dir, track, args, height)
    pavilions = add_pavilions(world, field_dir, track, args, height, scenery_rng)
    proxies = add_spectators(world, track, args, height, scenery_rng)
    scenery_counts = scatter_props(
        world, track, args, height, scenery_rng, terrain_bounds,
        [(px, py) for px, py in pavilions])
    gm.add_actor_proxy_plugin(world, proxies)
    write_centerline(os.path.join(field_dir, "track_centerline.txt"), track)
    write_eval_objects(world, os.path.join(field_dir, "race_objects.txt"), args)
    add_eval_plugin(world, field_dir, track, args)

    spawn_s = -min(track.lead_in - 0.1, max(0.0, args.spawn_back))
    spawn = track.pose(spawn_s)
    spawn_z = height(spawn["x"], spawn["y"]) + SPAWN_DROP
    start = track.pose(0.0)
    finish = track.pose(track.length)
    start_z = height(start["x"], start["y"])
    finish_z = height(finish["x"], finish["y"])

    layout = {
        "version": 1,
        "seed": seed,
        "frame": "world",
        "track_length": track.length,
        "track_width": args.track_width,
        "track_curve_count": track.curve_count,
        "track_curve_angle_deg": track.curve_angle_deg,
        "requested_track_curve_count": track.requested_curve_count,
        "requested_track_curve_angle_deg": track.requested_curve_angle_deg,
        "start_pose": {"x": start["x"], "y": start["y"], "z": start_z,
                       "yaw": start["heading"]},
        "finish_pose": {"x": finish["x"], "y": finish["y"], "z": finish_z,
                        "yaw": finish["heading"]},
        "spawn": {"x": spawn["x"], "y": spawn["y"], "z": spawn_z,
                  "yaw": spawn["heading"]},
        "centerline": [
            {"s": s, "x": track.pose(s)["x"], "y": track.pose(s)["y"],
             "z": height(track.pose(s)["x"], track.pose(s)["y"])}
            for s in track.s_values
        ],
    }
    write_json(layout_path, layout)
    if args.track_layout_out and os.path.abspath(args.track_layout_out) != os.path.abspath(layout_path):
        write_json(args.track_layout_out, layout)

    ET.indent(world, space="  ")
    with open(world_path, "wb") as f:
        tree.write(f, encoding="utf-8", xml_declaration=True)
    summary = {
        "version": VERSION,
        "world": world_path,
        "track_dir": field_dir,
        "track_layout": layout_path,
        "cache_hit": False,
        "seed": seed,
        "track_length": track.length,
        "track_width": args.track_width,
        "track_curve_count": track.curve_count,
        "track_curve_angle_deg": track.curve_angle_deg,
        "requested_track_curve_count": track.requested_curve_count,
        "requested_track_curve_angle_deg": track.requested_curve_angle_deg,
        "spawn_x": spawn["x"], "spawn_y": spawn["y"],
        "spawn_z": spawn_z, "spawn_yaw": spawn["heading"],
        "finish_x": finish["x"], "finish_y": finish["y"],
        "finish_z": finish_z, "finish_yaw": finish["heading"],
        "plants": plants, "hay_bales": hay_bales,
        "scenery": scenery_counts,
    }
    with open(manifest_path, "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)
    print(json.dumps(summary))


if __name__ == "__main__":
    main()
