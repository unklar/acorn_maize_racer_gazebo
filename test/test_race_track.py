#!/usr/bin/env python3
"""Tests for the procedural open race-track world generator."""
import json
import math
from pathlib import Path
import random
import shutil
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

REPO = Path(__file__).resolve().parents[1]
GENERATOR = REPO / "scripts" / "generate_race_track.py"
sys.path.insert(0, str(REPO / "scripts"))
import race_track_geometry as rtg


def run_generator(cache_dir, layout_out, regenerate, extra=None):
    cmd = [
        sys.executable, str(GENERATOR),
        "--package-share", str(REPO),
        "--base-world", str(REPO / "worlds" / "acorn_dynamic_base.sdf"),
        "--cache-dir", str(cache_dir),
        "--regenerate", "true" if regenerate else "false",
        "--output-json", "true",
        "--seed", "123",
        "--track-length", "120",
        "--track-width", "4.2",
        "--track-curve-count", "4",
        "--track-curve-angle-deg", "40",
        "--terrain-amplitude", "2.0",
        "--terrain-wavelength", "40",
        "--terrain-resolution", "4.0",
        "--border-spacing", "1.5",
        "--num-trees", "4",
        "--num-bushes", "3",
        "--num-rocks", "2",
        "--num-grass", "4",
        "--num-flags", "2",
        "--num-spectators", "2",
        "--num-dynamic-spectators", "1",
        "--num-pavilions", "1",
        "--num-hay-bales", "3",
        "--lidar-backend", "embree",
        "--track-layout-out", str(layout_out),
    ]
    if extra:
        cmd.extend(extra)
    proc = subprocess.run(cmd, capture_output=True, text=True, check=False)
    if proc.returncode != 0:
        raise AssertionError(proc.stdout + proc.stderr)
    for line in reversed(proc.stdout.splitlines()):
        if line.strip().startswith("{"):
            return json.loads(line)
    raise AssertionError(proc.stdout)


class RaceTrackGeneratorTest(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp(prefix="acorn_race_test_"))

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_open_track_with_slopes_gantries_and_maize_border(self):
        layout_path = self.tmp / "layout.json"
        data = run_generator(self.tmp / "cache", layout_path, True)
        self.assertFalse(data["cache_hit"])
        self.assertAlmostEqual(data["track_length"], 120.0, places=2)
        self.assertAlmostEqual(data["track_width"], 4.2, places=3)
        self.assertAlmostEqual(data["spawn_x"], -2.5, places=3)
        self.assertAlmostEqual(data["spawn_y"], 0.0, places=3)
        self.assertAlmostEqual(data["spawn_yaw"], 0.0, places=4)

        layout = json.loads(layout_path.read_text(encoding="utf-8"))
        self.assertEqual(layout["track_length"], 120.0)
        self.assertEqual(layout["track_width"], 4.2)
        self.assertEqual(layout["start_pose"]["x"], 0.0)
        finish_x = layout["finish_pose"]["x"]
        finish_y = layout["finish_pose"]["y"]
        finish_dist = math.hypot(finish_x, finish_y)
        self.assertGreater(finish_dist, 40.0)
        self.assertNotAlmostEqual(finish_x, 0.0, places=2)
        self.assertGreater(len(layout["centerline"]), 100)
        zs = [p["z"] for p in layout["centerline"]]
        self.assertGreater(max(zs) - min(zs), 0.2)
        ys = [p["y"] for p in layout["centerline"]]
        self.assertGreater(max(ys) - min(ys), 5.0)

        world = ET.parse(data["world"]).getroot()
        world_text = Path(data["world"]).read_text(encoding="utf-8")
        model_names = {m.get("name") for m in world.findall(".//model")}
        for name in ("terrain", "track_markings", "start_gantry",
                     "finish_gantry", "maize_border"):
            self.assertIn(name, model_names)
        self.assertNotIn("track", model_names)
        terrain_model = next(m for m in world.findall(".//model")
                             if m.get("name") == "terrain")
        self.assertIsNotNone(terrain_model.find(".//visual"))
        self.assertIsNotNone(terrain_model.find(".//collision"))
        self.assertIn("assets/ground/grass/grass_albedo.jpg", world_text)
        self.assertNotIn("assets/ground/track/", world_text)
        self.assertNotIn("assets/ground/dirt/", world_text)
        self.assertNotIn("track_visual.obj", world_text)
        self.assertNotIn("track_collision.obj", world_text)
        self.assertNotIn("curbs_", world_text)
        self.assertNotIn("edge_lines", world_text)
        markings_model = next(m for m in world.findall(".//model")
                              if m.get("name") == "track_markings")
        self.assertEqual(
            {v.get("name") for v in markings_model.findall(".//visual")},
            {"checker_black", "checker_white"})
        border_model = next(m for m in world.findall(".//model")
                            if m.get("name") == "maize_border")
        border_visuals = border_model.findall(".//visual")
        self.assertEqual(len(border_visuals), data["plants"])
        self.assertIsNotNone(border_model.find(".//collision"))
        self.assertTrue((border_model.find(".//visual/geometry/mesh/uri")
                         .text or "").startswith(
                             "model://border_maize_var_"))
        plugins = [p for p in world.findall(".//plugin")
                   if p.get("name") == "acorn::RaceMaizeBorder"]
        self.assertEqual(len(plugins), 1)
        self.assertEqual(plugins[0].findtext("robot_model"), "acorn")
        self.assertEqual(plugins[0].findtext("bend_threshold"), "0.6500")
        meta = Path(plugins[0].findtext("plants_file"))
        self.assertTrue(meta.is_file())
        self.assertEqual(len(meta.read_text(encoding="utf-8").splitlines()),
                         data["plants"])
        actor_files = [
            filename.text for actor in world.findall(".//actor")
            for filename in actor.findall(".//filename")
        ]
        self.assertTrue(actor_files)
        self.assertTrue(all(
            filename.startswith("model://acorn_human_")
            for filename in actor_files))

        track_dir = Path(data["track_dir"])
        for gantry in ("start_gantry", "finish_gantry"):
            self.assertTrue(
                (track_dir / gantry / "meshes" / "text.obj").is_file())
        self.assertFalse(
            (track_dir / "track" / "meshes" / "track_collision.obj").exists())
        self.assertFalse(
            (track_dir / "track" / "meshes" / "track_visual.obj").exists())

        def obj_vertex_count(path):
            return sum(
                1 for line in path.read_text(encoding="utf-8").splitlines()
                if line.startswith("v "))

        terrain_dir = track_dir / "terrain" / "meshes"
        self.assertEqual(
            obj_vertex_count(terrain_dir / "terrain_collision.obj"),
            obj_vertex_count(terrain_dir / "terrain.obj"))
        for name in ("checker_black.obj", "checker_white.obj"):
            self.assertTrue(
                (track_dir / "track_markings" / "meshes" / name).is_file())
        for name in ("curbs_red.obj", "curbs_white.obj", "edge_lines.obj"):
            self.assertFalse(
                (track_dir / "track_markings" / "meshes" / name).exists())
        self.assertTrue(
            (track_dir / "maize_border" / "meshes" /
             "border_collision.obj").is_file())
        variant_obj = next(track_dir.glob("border_maize_var_*/meshes/plant.obj"))
        obj_text = variant_obj.read_text(encoding="utf-8")
        self.assertLess(obj_text.index("MaizeLeaf"), obj_text.index("MaizeStalk"))
        self.assertGreater(data["plants"], 100)
        self.assertEqual(data["scenery"]["tree"], 4)
        self.assertEqual(data["hay_bales"], 3)

        # Cache hit copies the layout to a new output path.
        layout2 = self.tmp / "layout2.json"
        data2 = run_generator(self.tmp / "cache", layout2, False)
        self.assertTrue(data2["cache_hit"])
        self.assertTrue(layout2.exists())
        self.assertEqual(
            json.loads(layout2.read_text(encoding="utf-8")), layout)

    def test_short_track_keeps_finish_distinct_and_width_configurable(self):
        layout_path = self.tmp / "layout_short.json"
        data = run_generator(
            self.tmp / "cache_short", layout_path, True,
            ["--track-length", "80", "--track-width", "6.5",
             "--track-curve-count", "3", "--track-curve-angle-deg", "45"])
        layout = json.loads(layout_path.read_text(encoding="utf-8"))
        self.assertEqual(layout["track_width"], 6.5)
        self.assertEqual(data["track_width"], 6.5)
        dist = math.hypot(layout["finish_pose"]["x"],
                          layout["finish_pose"]["y"])
        self.assertGreater(dist, 25.0)
        self.assertGreaterEqual(data["plants"], 0)

    def test_stale_race_cache_version_is_regenerated(self):
        cache = self.tmp / "cache_stale"
        layout = self.tmp / "layout_stale.json"
        data = run_generator(cache, layout, True)
        manifest_path = Path(data["world"]).with_name("manifest.json")
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        self.assertIn("version", manifest)
        manifest["version"] = int(manifest["version"]) - 1
        manifest_path.write_text(json.dumps(manifest), encoding="utf-8")
        refreshed = run_generator(cache, layout, False)
        self.assertFalse(refreshed["cache_hit"])
        world_text = Path(refreshed["world"]).read_text(encoding="utf-8")
        self.assertNotIn("track_visual.obj", world_text)
        self.assertNotIn("curbs_", world_text)

    def test_visual_border_mode_omits_collision_and_reactive_plugin(self):
        data = run_generator(
            self.tmp / "cache_visual", self.tmp / "layout_visual.json", True,
            ["--border-physics-mode", "visual", "--track-length", "70",
             "--terrain-resolution", "6.0"])
        world = ET.parse(data["world"]).getroot()
        border_model = next(m for m in world.findall(".//model")
                            if m.get("name") == "maize_border")
        self.assertIsNone(border_model.find(".//collision"))
        self.assertGreater(len(border_model.findall(".//visual")), 0)
        self.assertFalse(any(p.get("name") == "acorn::RaceMaizeBorder"
                             for p in world.findall(".//plugin")))

    def test_zero_border_rows_omits_border_model(self):
        data = run_generator(
            self.tmp / "cache_noborder", self.tmp / "layout_nb.json", True,
            ["--border-rows", "0", "--track-length", "70",
             "--terrain-resolution", "6.0"])
        self.assertEqual(data["plants"], 0)
        world = ET.parse(data["world"]).getroot()
        names = {m.get("name") for m in world.findall(".//model")}
        self.assertNotIn("maize_border", names)
        self.assertFalse(any(
            p.get("name") == "acorn::RaceMaizeBorder"
            for p in world.findall(".//plugin")))

    def test_curve_settings_are_written_to_manifest_and_layout(self):
        layout_path = self.tmp / "layout_curves.json"
        data = run_generator(
            self.tmp / "cache_curves", layout_path, True,
            ["--track-length", "180", "--track-width", "1.0",
             "--border-rows", "1", "--track-curve-count", "12",
             "--track-curve-angle-deg", "35"])
        layout = json.loads(layout_path.read_text(encoding="utf-8"))
        self.assertEqual(data["track_curve_count"], 12)
        self.assertAlmostEqual(data["track_curve_angle_deg"], 35.0, places=3)
        self.assertEqual(layout["track_curve_count"], 12)
        self.assertAlmostEqual(layout["track_curve_angle_deg"], 35.0, places=3)


class RaceTrackCurveTest(unittest.TestCase):
    def test_curve_count_and_angle_are_configurable(self):
        for length, count, angle, clearance in (
                (600.0, 64, 70.0, 9.0),
                (1000.0, 64, 70.0, 9.0),
                (600.0, 2, 5.0, 9.0)):
            with self.subTest(length=length, count=count, angle=angle):
                track = rtg.RaceTrack.generate(
                    length, count, angle, 1.0, 0.5, 10.0,
                    random.Random(123 + count), min_clearance=clearance)
                self.assertEqual(track.curve_count, count)
                self.assertAlmostEqual(
                    track.curve_angle_deg, angle, places=6)
                self.assertGreaterEqual(
                    track.minimum_self_clearance(25.0), clearance)

                headings = [
                    track.pose(length * i / 1000.0)["heading"]
                    for i in range(1, 1000)]
                limit = math.radians(angle)
                self.assertLessEqual(
                    max(abs(h) for h in headings), limit + 1e-6)
                self.assertGreater(
                    max(abs(h) for h in headings), 0.97 * limit)
                signs = [
                    1 if h > 0 else -1
                    for h in headings
                    if abs(h) > max(math.radians(0.25), 0.15 * limit)]
                transitions = sum(
                    a != b for a, b in zip(signs, signs[1:]))
                self.assertEqual(transitions, count - 1)

    def test_tracks_mix_large_and_small_curves(self):
        track = rtg.RaceTrack.generate(
            1000.0, 64, 70.0, 1.0, 0.5, 10.0,
            random.Random(20261220 + 17), min_clearance=8.5)
        self.assertEqual(track.curve_count, 64)
        self.assertAlmostEqual(track.curve_angle_deg, 70.0, places=6)
        limit = math.radians(70.0)
        headings = [
            track.pose(1000.0 * i / 4000.0)["heading"]
            for i in range(1, 4000)]
        threshold = max(math.radians(0.25), 0.15 * limit)
        peaks = []
        current = []
        for heading in headings:
            if abs(heading) > threshold:
                current.append(abs(heading))
            elif current:
                peaks.append(max(current))
                current = []
        if current:
            peaks.append(max(current))
        large = [p for p in peaks if p >= 0.75 * limit]
        small = [p for p in peaks if p <= 0.65 * limit]
        self.assertTrue(large)
        self.assertTrue(small)
        other = rtg.RaceTrack.generate(
            1000.0, 64, 70.0, 1.0, 0.5, 10.0,
            random.Random(20261221 + 17), min_clearance=8.5)
        self.assertNotAlmostEqual(track.xy(500.0)[0], other.xy(500.0)[0])

    def test_overlapping_request_is_reduced_until_separated(self):
        track = rtg.RaceTrack.generate(
            600.0, 64, 85.0, 1.0, 0.5, 10.0,
            random.Random(2), min_clearance=14.0)
        self.assertLess(track.curve_angle_deg, 85.0)
        self.assertGreaterEqual(
            track.minimum_self_clearance(25.0), 14.0)
        self.assertGreaterEqual(track.curve_count, 1)


if __name__ == "__main__":
    unittest.main()
