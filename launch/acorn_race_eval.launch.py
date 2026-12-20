"""Start the race simulation and a team racer package for evaluation.

The race evaluator plugin is embedded in the generated world and starts its
timer when the first /cmd_vel message arrives. Simulation parameters come from
config/sim.yaml (or sim_config:=/path/to/file.yaml). The racer package's
launch/racer.launch.py is started after start_delay.
"""

import os
import sys

import yaml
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


def generate_launch_description():
    pkg_share = get_package_share_directory("acorn_maize_racer_gazebo")
    pkg_prefix = get_package_prefix("acorn_maize_racer_gazebo")
    race_launch = os.path.join(pkg_share, "launch", "acorn_race_track.launch.py")
    watcher_script = os.path.join(
        pkg_prefix, "lib", "acorn_maize_racer_gazebo",
        "eval_shutdown_watcher.py")
    default_sim_config = os.path.join(pkg_share, "config", "sim.yaml")

    declared_arguments = [
        DeclareLaunchArgument(
            "sim_config", default_value=default_sim_config,
            description="Simulation parameter YAML config"),
        DeclareLaunchArgument(
            "racer_package", default_value="acorn_racer_template",
            description="Team racer package containing launch/racer.launch.py"),
        DeclareLaunchArgument(
            "sensor_config", default_value="",
            description="Optional sensor YAML override (otherwise config/sensors.yaml from racer package)"),
    ]

    def launch_setup(context, *args, **kwargs):
        config_path = context.launch_configurations.get(
            "sim_config", default_sim_config)
        with open(config_path, encoding="utf-8") as stream:
            cfg = yaml.safe_load(stream) or {}
        if not isinstance(cfg, dict):
            raise RuntimeError("sim_config must contain a YAML mapping")
        start_delay = max(0.0, float(cfg.get("start_delay", 5.0)))
        report_file = str(cfg.get(
            "eval_report", "/tmp/acorn_race_evaluation.json"))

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
            sensor_config = str(cfg.get("sensor_config", "")).strip()
        if not sensor_config:
            candidate = os.path.join(racer_share, "config", "sensors.yaml")
            if os.path.isfile(candidate):
                sensor_config = candidate

        race_sim = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(race_launch),
            launch_arguments={
                "sim_config": config_path,
                "sensor_config": sensor_config,
            }.items())
        racer = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(racer_launch))
        watcher = ExecuteProcess(
            cmd=[
                sys.executable, watcher_script,
                "--report-file", report_file,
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
