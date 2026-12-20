"""Start the race simulation and the simple template racer for evaluation.

The race evaluator plugin is embedded in the generated world and starts its
timer when the first /cmd_vel message arrives.  The template racer is started
after a configurable startup delay (5 seconds by default).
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
from launch_ros.actions import Node

RACE_ARGS = (
    "gui",
    "rviz",
    "race_cache_dir",
    "regenerate",
    "seed",
    "track_length",
    "track_width",
    "track_curve_amplitude",
    "terrain_amplitude",
    "terrain_resolution",
    "border_rows",
    "border_spacing",
    "border_physics_mode",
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
        arg("start_delay", "5.0",
            "Delay before starting acorn_racer_template (s)"),
        arg("time_limit", "180.0",
            "Race evaluator time limit after first /cmd_vel (s)"),
        arg("report_file", "/tmp/acorn_race_evaluation.json",
            "Race evaluator JSON report path"),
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
        arg("terrain_amplitude", "5.0", "Terrain hill amplitude (m)"),
        arg("terrain_resolution", "2.0",
            "Visual terrain mesh resolution (m)"),
        arg("border_rows", "2", "Maize border rows on each track side"),
        arg("border_spacing", "1.0",
            "Spacing between maize plants along the border (m)"),
        arg("border_physics_mode", "all",
            "Border plants: physical/lidar-visible or visual-only"),
        arg("lidar_backend", "embree",
            "Ouster lidar: optix, embree, vulkan or gpu"),
        arg("world_name", "acorn",
            "Gazebo world name used by the unpause service"),
    ]

    def launch_setup(context, *args, **kwargs):
        start_delay = max(0.0, float(
            context.launch_configurations.get("start_delay", "5.0")))
        launch_arguments = {
            "eval_time_limit": LaunchConfiguration("time_limit"),
            "eval_report": LaunchConfiguration("report_file"),
        }
        for name in RACE_ARGS:
            launch_arguments[name] = LaunchConfiguration(name)
        race_sim = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(race_launch),
            launch_arguments=launch_arguments.items())
        racer = Node(
            package="acorn_racer_template",
            executable="freespace_racer.py",
            name="freespace_racer",
            output="screen",
        )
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
