#!/usr/bin/env python3
"""Tests for the race evaluator metadata and evaluation launch file."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest
import xml.etree.ElementTree as ET

REPO = Path(__file__).resolve().parents[1]
GENERATOR = REPO / "scripts" / "generate_race_track.py"
EVAL_LAUNCH = REPO / "launch" / "acorn_race_eval.launch.py"
WATCHER = REPO / "scripts" / "eval_shutdown_watcher.py"


def run_generator(cache_dir):
    cmd = [
        sys.executable, str(GENERATOR),
        "--package-share", str(REPO),
        "--base-world", str(REPO / "worlds" / "acorn_dynamic_base.sdf"),
        "--cache-dir", str(cache_dir),
        "--regenerate", "true",
        "--output-json", "true",
        "--seed", "123",
        "--track-length", "60",
        "--track-width", "1.0",
        "--track-curve-count", "3",
        "--track-curve-angle-deg", "20",
        "--terrain-amplitude", "0.5",
        "--terrain-resolution", "8",
        "--border-rows", "1",
        "--border-spacing", "5",
        "--num-hay-bales", "3",
        "--num-flags", "2",
        "--num-pavilions", "1",
        "--num-spectators", "2",
        "--num-dynamic-spectators", "1",
        "--num-trees", "0",
        "--num-bushes", "0",
        "--num-rocks", "0",
        "--num-grass", "0",
        "--lidar-backend", "embree",
    ]
    proc = subprocess.run(cmd, capture_output=True, text=True)
    if proc.returncode != 0:
        raise AssertionError(proc.stdout + proc.stderr)
    for line in reversed(proc.stdout.splitlines()):
        if line.strip().startswith("{"):
            return json.loads(line)
    raise AssertionError(proc.stdout)


class RaceEvalAssetsTest(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp(prefix="acorn_eval_assets_"))

    def test_world_embeds_evaluator_and_metadata_files(self):
        data = run_generator(self.tmp / "cache")
        world = ET.parse(data["world"]).getroot()
        plugins = {p.get("name"): p for p in world.findall(".//plugin")}
        self.assertIn("acorn::RaceEvaluator", plugins)
        plugin = plugins["acorn::RaceEvaluator"]
        self.assertEqual(
            plugin.get("filename"), "libacorn_race_evaluator.so")

        centerline = Path(plugin.findtext("centerline_file"))
        self.assertTrue(centerline.is_file())
        lines = centerline.read_text(encoding="utf-8").splitlines()
        self.assertGreater(len(lines), 10)
        points = [tuple(map(float, line.split())) for line in lines]
        self.assertLess(points[0][0], 0.0)
        self.assertGreaterEqual(max(p[0] for p in points), 60.0)

        objects = Path(plugin.findtext("objects_file"))
        self.assertTrue(objects.is_file())
        object_lines = objects.read_text(encoding="utf-8").splitlines()
        self.assertTrue(any(line.startswith("box hay_bale_")
                            for line in object_lines))
        self.assertTrue(any(" start_gantry " in line
                            for line in object_lines))
        self.assertTrue(any(line.startswith("circle flag_")
                            for line in object_lines))
        self.assertFalse(any("terrain" in line or "maize_border" in line
                             for line in object_lines))

    def test_evaluation_launch_starts_sim_and_template_racer(self):
        self.assertTrue(EVAL_LAUNCH.is_file())
        text = EVAL_LAUNCH.read_text(encoding="utf-8")
        self.assertIn("acorn_race_track.launch.py", text)
        self.assertIn('"racer_package", "acorn_racer_template"', text)
        self.assertIn("racer.launch.py", text)
        self.assertIn("sim_config", text)
        self.assertIn("racer_package", text)
        self.assertIn("sensor_config", text)
        self.assertIn("racer.launch.py", text)
        self.assertIn("eval_shutdown_watcher.py", text)
        self.assertIn("OnProcessExit", text)
        self.assertIn("Shutdown", text)

        cfg = __import__("yaml").safe_load(
            (REPO / "config" / "sim.yaml").read_text(encoding="utf-8"))
        self.assertEqual(float(cfg["start_delay"]), 5.0)
        self.assertEqual(float(cfg["eval_time_limit"]), 180.0)
        self.assertEqual(cfg["eval_report"], "/tmp/acorn_race_evaluation.json")

    def test_shutdown_watcher_waits_for_new_report_then_exits(self):
        self.assertTrue(WATCHER.is_file())
        report = self.tmp / "report.json"
        report.write_text("old report", encoding="utf-8")
        old_time = time.time() - 10.0
        os.utime(report, (old_time, old_time))
        proc = subprocess.Popen(
            [sys.executable, str(WATCHER), "--report-file", str(report),
             "--poll", "0.05"])
        try:
            time.sleep(0.25)
            self.assertIsNone(proc.poll())
            report.write_text('{"end_reason": "time_limit"}', encoding="utf-8")
            self.assertEqual(proc.wait(timeout=3.0), 0)
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait(timeout=3.0)


if __name__ == "__main__":
    unittest.main()
