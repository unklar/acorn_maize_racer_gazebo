#!/usr/bin/env python3
"""Tests for the procedural open race-track world generator."""
import json
import math
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

REPO = Path(__file__).resolve().parents[1]
GENERATOR = REPO / "scripts" / "generate_race_track.py"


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
        "--track-curve-density", "4.0",
        "--track-curve-angle-min", "15",
        "--track-curve-angle-max", "40",
        "--track-curve-radius-min", "15",
        "--track-curve-radius-max", "30",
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
            filename.startswith(("model://acorn_human_", "model://acorn_sheep/"))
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
             "--track-curve-density", "2"])
        layout = json.loads(layout_path.read_text(encoding="utf-8"))
        self.assertEqual(layout["track_width"], 6.5)
        self.assertEqual(data["track_width"], 6.5)
        dist = math.hypot(layout["finish_pose"]["x"],
                          layout["finish_pose"]["y"])
        self.assertGreater(dist, 25.0)
        self.assertGreaterEqual(data["plants"], 0)

    def _centerline(self, data):
        path = Path(data["track_dir"]) / "track_centerline.txt"
        return [tuple(map(float, line.split()))
                for line in path.read_text(encoding="utf-8").splitlines()]

    def _closest_distinct_parts(self, points, min_ds):
        best = float("inf")
        for i, (si, xi, yi) in enumerate(points):
            for sj, xj, yj in points[i + 1:]:
                if sj - si > min_ds:
                    best = min(best, math.hypot(xi - xj, yi - yj))
        return best

    def test_hairpin_track_has_sharp_curves_without_overlap(self):
        data = run_generator(
            self.tmp / "cache_hairpin", self.tmp / "layout_hairpin.json", True,
            ["--track-length", "300", "--track-width", "1.0",
             "--track-resolution", "2.0",
             "--track-curve-density", "8", "--track-curve-angle-min", "90",
             "--track-curve-angle-max", "180", "--track-curve-radius-min", "4",
             "--track-curve-radius-max", "8", "--border-spacing", "3",
             "--terrain-resolution", "6.0"])
        self.assertGreaterEqual(data["curves"], 12)
        self.assertGreater(data["max_turn_deg"], 150.0)
        # Radius is raised to keep the inner maize rows clear.
        outer = 0.5 + 1.15 + 0.85 + 0.15
        self.assertGreaterEqual(data["min_radius"], outer + 1.0 - 0.3)
        separation = 2.0 * outer + 1.5
        closest = self._closest_distinct_parts(
            self._centerline(data), 3.0 * separation)
        self.assertGreaterEqual(closest, separation - 0.05)

    def test_gentle_track_has_few_curves(self):
        data = run_generator(
            self.tmp / "cache_gentle", self.tmp / "layout_gentle.json", True,
            ["--track-length", "400", "--track-curve-density", "0.5",
             "--track-curve-angle-min", "10", "--track-curve-angle-max", "30",
             "--track-curve-radius-min", "30", "--track-curve-radius-max", "60",
             "--border-spacing", "4", "--terrain-resolution", "6.0"])
        self.assertLessEqual(data["curves"], 5)
        self.assertLess(data["max_turn_deg"], 35.0)

    def test_impossible_curve_settings_fail_cleanly(self):
        cmd_extra = ["--track-length", "400", "--track-curve-density", "30",
                     "--track-curve-angle-min", "180",
                     "--track-curve-angle-max", "180",
                     "--track-curve-radius-min", "60",
                     "--track-curve-radius-max", "60"]
        with self.assertRaises(AssertionError) as ctx:
            run_generator(self.tmp / "cache_bad", self.tmp / "bad.json", True,
                          cmd_extra)
        self.assertIn("non-overlapping", str(ctx.exception))

    def test_sheep_cross_after_min_distance(self):
        data = run_generator(
            self.tmp / "cache_sheep", self.tmp / "layout_sheep.json", True,
            ["--track-length", "200", "--num-sheep", "2",
             "--sheep-min-distance", "80", "--sheep-trigger-distance", "7",
             "--sheep-block-time", "4", "--sheep-penalty", "30",
             "--border-spacing", "4", "--terrain-resolution", "6.0"])
        self.assertEqual(len(data["sheep"]), 2)
        for item in data["sheep"]:
            self.assertGreaterEqual(item["s"], 80.0)
            self.assertLessEqual(item["s"], 200.0 - 25.0)
        world = ET.parse(data["world"]).getroot()
        actors = {a.get("name"): a for a in world.findall(".//actor")}
        self.assertIn("sheep_00", actors)
        files = [f.text for f in actors["sheep_00"].findall(".//filename")]
        self.assertIn("model://acorn_sheep/meshes/stand.dae", files)
        self.assertIn("model://acorn_sheep/meshes/walk.dae", files)
        models = {m.get("name") for m in world.findall(".//model")}
        self.assertIn("sheep_00_lidar", models)
        plugins = {p.get("name"): p for p in world.findall(".//plugin")}
        sheep_plugin = plugins["acorn::SheepCrossing"]
        sheep = sheep_plugin.findall("sheep")
        self.assertEqual(len(sheep), 2)
        self.assertEqual(sheep[0].get("trigger_distance"), "7.0000")
        self.assertEqual(sheep[0].get("block_time"), "4.0000")
        path = list(map(float, sheep[0].findtext("path").split()))
        self.assertGreater(len(path) // 3, 10)
        proxies = [(p.get("actor"), p.get("model"))
                   for p in plugins["acorn::ActorProxy"].findall("proxy")]
        self.assertIn(("sheep_00", "sheep_00_lidar"), proxies)
        evaluator = plugins["acorn::RaceEvaluator"]
        self.assertEqual(evaluator.findtext("sheep_penalty"), "30.0000")
        self.assertGreater(float(evaluator.findtext("progress_corridor")), 2.0)
        objects = Path(evaluator.findtext("objects_file")).read_text(
            encoding="utf-8").splitlines()
        self.assertTrue(any(line.startswith("mbox sheep_00 sheep_00_lidar ")
                            for line in objects))

    def test_no_sheep_when_track_is_shorter_than_min_distance(self):
        data = run_generator(
            self.tmp / "cache_nosheep", self.tmp / "layout_nosheep.json", True,
            ["--track-length", "90", "--num-sheep", "1",
             "--sheep-min-distance", "100", "--border-spacing", "4",
             "--terrain-resolution", "6.0"])
        self.assertEqual(data["sheep"], [])
        world = ET.parse(data["world"]).getroot()
        self.assertFalse(any(p.get("name") == "acorn::SheepCrossing"
                             for p in world.findall(".//plugin")))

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


if __name__ == "__main__":
    unittest.main()
