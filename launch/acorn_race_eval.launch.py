"""Start the race simulation and a team racer package for evaluation.

The race evaluator plugin is embedded in the generated world and starts its
timer when the first /cmd_vel message arrives. The racer package's
launch/racer.launch.py is started after a configurable startup delay.
"""

import os
import sys

from ament_index_python.packages import (
    get_package_prefix,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

RACE_ARGS = (
    "gui",
    "rviz",
    "race_cache_dir",
    "regenerate",
    "seed",
    "track_length",
    "track_width",
    "track_curve_amplitude",
    "track_curve_harmonics",
    "terrain_amplitude",
    "terrain_wavelength",
    "terrain_roughness",
    "terrain_resolution",
    "border_rows",
    "border_spacing",
    "border_offset",
    "border_height_min",
    "border_height_max",
    "border_physics_mode",
    "num_hay_bales",
    "num_trees",
    "num_bushes",
    "num_rocks",
    "num_spectators",
    "num_dynamic_spectators",
    "lidar_backend",
    "world_name",
)


def generate_launch_description():
    pkg_share = get_package_share_directory("acorn_maize_racer_gazebo")
    pkg_prefix = get_package_prefix("acorn_maize_racer_gazebo")
    race_launch = os.path.join(pkg_share, "launch", "acorn_race_track.launch.py")
    watcher_script = os.path.join(
        pkg_prefix, "lib", "acorn_maize_racer_gazebo",
        "eval_shutdown_watcher.py")

    def arg(name, default, description):
        return DeclareLaunchArgument(
            name, default_value=str(default), description=description)

    declared_arguments = [
        arg("racer_package", "acorn_racer_template",
            "Team racer package containing launch/racer.launch.py"),
        arg("start_delay", "5.0",
            "Delay before starting the racer package (s)"),
        arg("time_limit", "180.0",
            "Race evaluator time limit after first /cmd_vel (s)"),
        arg("report_file", "/tmp/acorn_race_evaluation.json",
            "Race evaluator JSON report path"),
        arg("sensor_config", "",
            "Optional sensor YAML override (auto-detects team package config/sensors.yaml)"),
        arg("gui", "true", "Start the Gazebo GUI"),
        arg("rviz", "true", "Start RViz"),
        arg("race_cache_dir", "/tmp/acorn_race_track",
            "Generated race track cache directory"),
        arg("regenerate", "false",
            "Regenerate the race world even if the cache exists"),
        arg("seed", "42",
            "Track/terrain/scenery random seed (0 = random)"),
        arg("track_length", "500.0",
            "Centerline length from start line to finish line (m)"),
        arg("track_width", "1.0", "Track width (m)"),
        arg("track_curve_amplitude", "90.0",
            "Lateral sweep of the random track centerline (m)"),
        arg("track_curve_harmonics", "4",
            "Number of random curve harmonics in the track"),
        arg("terrain_amplitude", "5.0", "Terrain hill amplitude (m)"),
        arg("terrain_wavelength", "70.0",
            "Base terrain hill wavelength (m)"),
        arg("terrain_roughness", "3", "Terrain noise octaves"),
        arg("terrain_resolution", "2.0",
            "Visual terrain mesh resolution (m)"),
        arg("border_rows", "2", "Maize border rows on each track side"),
        arg("border_spacing", "1.0",
            "Spacing between maize plants along the border (m)"),
        arg("border_offset", "1.15",
            "Distance from track edge to first maize border row (m)"),
        arg("border_height_min", "1.3", "Minimum border maize height (m)"),
        arg("border_height_max", "2.0", "Maximum border maize height (m)"),
        arg("border_physics_mode", "all",
            "Border plants: physical/lidar-visible or visual-only"),
        arg("num_hay_bales", "32", "Hay bales along the track edges"),
        arg("num_trees", "45", "Trees around the track"),
        arg("num_bushes", "50", "Bushes around the track"),
        arg("num_rocks", "25", "Rocks around the track"),
        arg("num_spectators", "16", "Static spectators near start/finish"),
        arg("num_dynamic_spectators", "2",
            "Walking spectators near start/finish"),
        arg("lidar_backend", "embree",
            "Ouster lidar: optix, embree, vulkan or gpu"),
        arg("world_name", "acorn",
            "Gazebo world name used by the unpause service"),
    ]

    def launch_setup(context, *args, **kwargs):
        start_delay = max(0.0, float(
            context.launch_configurations.get("start_delay", "5.0")))
        racer_package = context.launch_configurations.get(
            "racer_package", "acorn_racer_template").strip()
        if not racer_package:
            raise RuntimeError("racer_package must not be empty")
        racer_share = get_package_share_directory(racer_package)
        racer_launch = os.path.join(racer_share, "launch", "racer.launch.py")
        if not os.path.isfile(racer_launch):
            raise RuntimeError(
                f"racer package '{racer_package}' does not provide "
                f"launch/racer.launch.py ({racer_launch} missing)")

        sensor_config = context.launch_configurations.get(
            "sensor_config", "").strip()
        if not sensor_config:
            candidate = os.path.join(racer_share, "config", "sensors.yaml")
            if os.path.isfile(candidate):
                sensor_config = candidate
        launch_arguments = {
            "eval_time_limit": LaunchConfiguration("time_limit"),
            "eval_report": LaunchConfiguration("report_file"),
            "sensor_config": sensor_config,
        }
        for name in RACE_ARGS:
            launch_arguments[name] = LaunchConfiguration(name)
        race_sim = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(race_launch),
            launch_arguments=launch_arguments.items())
        racer = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(racer_launch))
        watcher = ExecuteProcess(
            cmd=[
                sys.executable, watcher_script,
                "--report-file", LaunchConfiguration("report_file"),
            ],
            output="screen",
        )
        shutdown_on_report = RegisterEventHandler(
            OnProcessExit(
                target_action=watcher,
                on_exit=[Shutdown(
                    reason="race evaluation report written")],
            ))
        return [
            race_sim,
            TimerAction(period=start_delay, actions=[racer]),
            watcher,
            shutdown_on_report,
        ]

    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup)])
