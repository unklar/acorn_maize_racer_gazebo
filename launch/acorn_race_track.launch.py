import json
import os
import shutil
import subprocess
import sys
import tempfile

import yaml

from ament_index_python.packages import (
    get_package_prefix,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
    TimerAction,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _as_bool(value):
    if isinstance(value, bool):
        return value
    return str(value).strip().lower() in ("1", "true", "yes", "on")



def _gazebo_cli():
    """Return the working Gazebo Sim CLI ('gz' or 'ign').

    Gazebo Classic also installs a 'gz' executable, so presence of 'gz' alone
    is not enough to distinguish the CLI generation.
    """
    for cli, args in (("gz", ["sim", "--versions"]),
                      ("ign", ["gazebo", "--versions"])):
        executable = shutil.which(cli)
        if not executable:
            continue
        try:
            result = subprocess.run(
                [executable, *args],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=5,
            )
        except (OSError, subprocess.SubprocessError):
            continue
        if result.returncode == 0:
            return cli
    raise RuntimeError(
        "No Gazebo Sim CLI found (expected 'gz' or 'ign'). Install ros_gz_sim.")


def _gazebo_sim_command():
    """Return the Gazebo Sim CLI prefix for this ROS distribution."""
    if _gazebo_cli() == "gz":
        return ["gz", "sim"]
    return ["ign", "gazebo"]


def _gazebo_service_command():
    """Return the Gazebo service CLI command and message type names."""
    if _gazebo_cli() == "gz":
        return ["gz", "service"], "gz.msgs.WorldControl", "gz.msgs.Boolean"
    return ["ign", "service"], "ignition.msgs.WorldControl", "ignition.msgs.Boolean"


# launch argument name -> race generator CLI flag
RACE_ARGUMENTS = (
    ("seed", "--seed"),
    ("track_length", "--track-length"),
    ("track_width", "--track-width"),
    ("track_curve_density", "--track-curve-density"),
    ("track_curve_angle_min", "--track-curve-angle-min"),
    ("track_curve_angle_max", "--track-curve-angle-max"),
    ("track_curve_radius_min", "--track-curve-radius-min"),
    ("track_curve_radius_max", "--track-curve-radius-max"),
    ("track_resolution", "--track-resolution"),
    ("track_lead_in", "--track-lead-in"),
    ("track_run_off", "--track-run-off"),
    ("spawn_back", "--spawn-back"),
    ("terrain_amplitude", "--terrain-amplitude"),
    ("terrain_wavelength", "--terrain-wavelength"),
    ("terrain_roughness", "--terrain-roughness"),
    ("terrain_resolution", "--terrain-resolution"),
    ("ground_texture", "--ground-texture"),
    ("ground_texture_scale", "--ground-texture-scale"),
    ("border_rows", "--border-rows"),
    ("border_spacing", "--border-spacing"),
    ("border_offset", "--border-offset"),
    ("border_row_spacing", "--border-row-spacing"),
    ("border_height_min", "--border-height-min"),
    ("border_height_max", "--border-height-max"),
    ("border_variants", "--border-variants"),
    ("border_leaf_count", "--border-leaf-count"),
    ("border_leaf_segments", "--border-leaf-segments"),
    ("border_chunk_length", "--border-chunk-length"),
    ("border_clear_zone", "--border-clear-zone"),
    ("border_physics_mode", "--border-physics-mode"),
    ("border_interaction_radius", "--border-interaction-radius"),
    ("threshold", "--threshold"),
    ("plant_stiffness", "--plant-stiffness"),
    ("plant_damping", "--plant-damping"),
    ("num_hay_bales", "--num-hay-bales"),
    ("num_flags", "--num-flags"),
    ("num_pavilions", "--num-pavilions"),
    ("num_spectators", "--num-spectators"),
    ("num_dynamic_spectators", "--num-dynamic-spectators"),
    ("num_sheep", "--num-sheep"),
    ("sheep_min_distance", "--sheep-min-distance"),
    ("sheep_trigger_distance", "--sheep-trigger-distance"),
    ("sheep_block_time", "--sheep-block-time"),
    ("sheep_speed", "--sheep-speed"),
    ("sheep_penalty", "--sheep-penalty"),
    ("num_trees", "--num-trees"),
    ("num_bushes", "--num-bushes"),
    ("num_rocks", "--num-rocks"),
    ("num_grass", "--num-grass"),
    ("sky_cubemap", "--sky-cubemap"),
    ("sun_azimuth", "--sun-azimuth"),
    ("sun_elevation", "--sun-elevation"),
    ("fog_start", "--fog-start"),
    ("fog_end", "--fog-end"),
    ("wind_speed", "--wind-speed"),
    ("wind_direction", "--wind-direction"),
    ("wind_gust_amplitude", "--wind-gust-amplitude"),
    ("wind_gust_period", "--wind-gust-period"),
    ("wind_noise", "--wind-noise"),
    ("wind_force_scale", "--wind-force-scale"),
    ("physics_step", "--physics-step"),
    ("lidar_map_rate", "--lidar-map-rate"),
    ("lidar_map_delta_trans", "--lidar-map-delta-trans"),
    ("lidar_map_delta_rot", "--lidar-map-delta-rot"),
    ("lidar_backend", "--lidar-backend"),
    ("track_layout_out", "--track-layout-out"),
    ("race_cache_dir", "--cache-dir"),
    ("regenerate", "--regenerate"),
)


def generate_launch_description():
    pkg_share = get_package_share_directory("acorn_maize_racer_gazebo")
    pkg_prefix = get_package_prefix("acorn_maize_racer_gazebo")

    resource_paths = [
        os.path.dirname(pkg_share),
        os.path.join(pkg_share, "models"),
    ]
    existing_resource_path = os.pathsep.join(
        path for path in (
            os.environ.get("GZ_SIM_RESOURCE_PATH", ""),
            os.environ.get("IGN_GAZEBO_RESOURCE_PATH", ""),
        ) if path
    )
    if existing_resource_path:
        resource_paths.append(existing_resource_path)
    gz_resource_path = os.pathsep.join(resource_paths)
    os.environ["GZ_SIM_RESOURCE_PATH"] = gz_resource_path
    os.environ["IGN_GAZEBO_RESOURCE_PATH"] = gz_resource_path

    plugin_path = os.path.join(pkg_prefix, "lib", "acorn_maize_racer_gazebo")
    existing_plugin_path = os.pathsep.join(
        path for path in (
            os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH", ""),
            os.environ.get("IGN_GAZEBO_SYSTEM_PLUGIN_PATH", ""),
        ) if path
    )
    plugin_path_value = (
        plugin_path +
        (os.pathsep + existing_plugin_path if existing_plugin_path else ""))
    os.environ["GZ_SIM_SYSTEM_PLUGIN_PATH"] = plugin_path_value
    os.environ["IGN_GAZEBO_SYSTEM_PLUGIN_PATH"] = plugin_path_value

    xacro_file = os.path.join(pkg_share, "urdf", "acorn_gazebo.urdf.xacro")
    bridge_config = os.path.join(pkg_share, "config", "acorn_bridge.yaml")
    base_world = os.path.join(pkg_share, "worlds", "acorn_dynamic_base.sdf")
    rviz_config = os.path.join(pkg_share, "rviz", "acorn_gazebo.rviz")
    rviz_config_perf = os.path.join(
        pkg_share, "rviz", "acorn_gazebo_perf.rviz")
    robot_generator = os.path.join(
        pkg_prefix, "lib", "acorn_maize_racer_gazebo", "generate_acorn_sdf.py")
    race_generator = os.path.join(
        pkg_prefix, "lib", "acorn_maize_racer_gazebo", "generate_race_track.py")
    sdf_dir = os.path.join(tempfile.gettempdir(), "acorn_maize_racer_gazebo")
    os.makedirs(sdf_dir, exist_ok=True)
    sdf_file = os.path.join(sdf_dir, "acorn_race.sdf")
    urdf_file = os.path.join(sdf_dir, "acorn_race.urdf")

    default_sim_config = os.path.join(pkg_share, "config", "sim.yaml")
    declared_arguments = [
        DeclareLaunchArgument(
            "sim_config", default_value=default_sim_config,
            description="Simulation parameter YAML config"),
        DeclareLaunchArgument(
            "sensor_config", default_value="",
            description="Optional team sensor config YAML override"),
    ]

    def launch_setup(context, *args, **kwargs):
        config_path = context.launch_configurations.get(
            "sim_config", default_sim_config)
        with open(config_path, encoding="utf-8") as stream:
            cfg = yaml.safe_load(stream) or {}
        if not isinstance(cfg, dict):
            raise RuntimeError("sim_config must contain a YAML mapping")
        for key, value in list(cfg.items()):
            if isinstance(value, bool):
                cfg[key] = "true" if value else "false"
        lidar_backend = str(cfg.get("lidar_backend", "embree"))
        rviz_profile = str(cfg.get("rviz_profile", "perf")).strip().lower()
        if rviz_profile not in ("full", "perf"):
            raise RuntimeError("rviz_profile must be 'full' or 'perf'")
        selected_rviz_config = (
            rviz_config if rviz_profile == "full" else rviz_config_perf)
        gui = _as_bool(cfg.get("gui", True))
        rviz = _as_bool(cfg.get("rviz", True))
        use_sim_time = _as_bool(cfg.get("use_sim_time", True))
        rviz_use_sim_time = _as_bool(cfg.get("rviz_use_sim_time", True))
        world_name = str(cfg.get("world_name", "acorn"))

        cmd = [
            sys.executable, race_generator,
            "--package-share", pkg_share,
            "--base-world", base_world,
            "--output-json", "true",
        ]
        for name, flag in RACE_ARGUMENTS:
            if name in cfg:
                cmd.extend([flag, str(cfg[name])])
        proc = subprocess.run(cmd, capture_output=True, text=True)
        if proc.returncode != 0:
            sys.stderr.write(proc.stderr)
            raise RuntimeError("race track generation failed")
        summary = None
        for line in proc.stdout.splitlines():
            line = line.strip()
            if line.startswith("{"):
                summary = json.loads(line)
        if summary is None:
            raise RuntimeError("race track generator produced no summary")
        world = summary["world"]
        track_dir = summary["track_dir"]
        spawn_x = summary.get("spawn_x", -2.5)
        spawn_y = summary.get("spawn_y", 0.0)
        spawn_z = summary.get("spawn_z", 0.05)
        spawn_yaw = summary.get("spawn_yaw", 0.0)
        resource_path = track_dir + os.pathsep + gz_resource_path
        log = LogInfo(msg=(
            f"Race track: {summary.get('track_length', 0):.1f} m x "
            f"{summary.get('track_width', 0):.2f} m, "
            f"seed {summary.get('seed', '?')}, "
            f"state={'cache hit' if summary.get('cache_hit') else 'generated'}\n"
            f"  world: {world}\n"
            f"  cache: {track_dir}\n"
            f"  start/finish: ({summary.get('finish_x', 0):.1f}, "
            f"{summary.get('finish_y', 0):.1f})  "
            f"robot spawn: ({spawn_x:.2f}, {spawn_y:.2f}, {spawn_z:.2f})"))
        log_track = LogInfo(msg=(
            f"Race track summary: curves={summary.get('curves', '?')}, "
            f"max_turn={summary.get('max_turn_deg', '?')} deg, "
            f"min_radius={summary.get('min_radius', '?')} m, "
            f"sheep={len(summary.get('sheep', []))}, "
            f"plants={summary.get('plants', 0)}, "
            f"hay_bales={summary.get('hay_bales', 0)}, "
            f"scenery={summary.get('scenery', {})}"))

        sensor_config = (
            context.launch_configurations.get("sensor_config", "").strip()
            or str(cfg.get("sensor_config", "")).strip())
        robot_cmd = [
            sys.executable, robot_generator, xacro_file, sdf_file, urdf_file,
            "--lidar-backend", lidar_backend,
            "--camera-rate", str(cfg.get("camera_rate", "10.0")),
            "--camera-scale", str(cfg.get("camera_scale", "0.5")),
        ]
        if sensor_config:
            robot_cmd.extend(["--sensor-config", sensor_config])
        subprocess.run(robot_cmd, check=True)
        with open(urdf_file, encoding="utf-8") as description_file:
            robot_description = ParameterValue(
                description_file.read(), value_type=str)

        gazebo_sim = _gazebo_sim_command()
        service_cli, control_type, bool_type = _gazebo_service_command()
        set_env = SetEnvironmentVariable(
            name="GZ_SIM_RESOURCE_PATH", value=resource_path)
        set_ign_env = SetEnvironmentVariable(
            name="IGN_GAZEBO_RESOURCE_PATH", value=resource_path)
        set_plugin_env = SetEnvironmentVariable(
            name="GZ_SIM_SYSTEM_PLUGIN_PATH", value=plugin_path_value)
        set_ign_plugin_env = SetEnvironmentVariable(
            name="IGN_GAZEBO_SYSTEM_PLUGIN_PATH", value=plugin_path_value)
        gz_env = {
            "GZ_SIM_RESOURCE_PATH": resource_path,
            "IGN_GAZEBO_RESOURCE_PATH": resource_path,
            "GZ_SIM_SYSTEM_PLUGIN_PATH": plugin_path_value,
            "IGN_GAZEBO_SYSTEM_PLUGIN_PATH": plugin_path_value,
            "ACORN_RACE_TIME_LIMIT": str(
                cfg.get("eval_time_limit", "180.0")),
            "ACORN_RACE_REPORT_FILE": str(
                cfg.get("eval_report", "/tmp/acorn_race_evaluation.json")),
            "ACORN_SENSOR_CONFIG": sensor_config,
        }
        gz_server = ExecuteProcess(
            cmd=gazebo_sim + ["-s", "-r", "-v", "4", world],
            output="screen", additional_env=gz_env)
        gz_gui = TimerAction(
            period=4.0,
            actions=[ExecuteProcess(
                cmd=gazebo_sim + ["-g", "-v", "4", world],
                output="screen", additional_env=gz_env)])
        unpause_gazebo = TimerAction(
            period=5.0,
            actions=[ExecuteProcess(
                cmd=service_cli + [
                    "-s", f"/world/{world_name}/control",
                    "--reqtype", control_type,
                    "--reptype", bool_type,
                    "--timeout", "5000", "--req", "pause: false"],
                output="screen")])
        robot_state_publisher = Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher", output="screen",
            parameters=[{"use_sim_time": use_sim_time,
                         "robot_description": robot_description}])
        spawn = Node(
            package="ros_gz_sim", executable="create",
            name="spawn_acorn", output="screen",
            arguments=["-file", sdf_file, "-name", "acorn",
                       "-x", f"{spawn_x:.4f}", "-y", f"{spawn_y:.4f}",
                       "-z", f"{spawn_z:.4f}", "-Y", f"{spawn_yaw:.5f}"])
        bridge = Node(
            package="ros_gz_bridge", executable="parameter_bridge",
            name="acorn_bridge", output="screen",
            parameters=[{"config_file": bridge_config}])
        depth_converter = Node(
            package="acorn_maize_racer_gazebo", executable="depth_image_converter.py",
            name="depth_image_converter", output="screen",
            parameters=[{"scale": 1000.0, "camera_names": ["left", "right"],
                         "use_sim_time": use_sim_time}])
        acorn_drive = Node(
            package="acorn_maize_racer_gazebo",
            executable="acorn_drive_node",
            name="acorn_drive_node", output="screen",
            parameters=[{"rate": float(cfg.get("driver_rate", 50.0)),
                         "timeout": float(cfg.get("driver_timeout", 0.1)),
                         "max_speed": float(cfg.get("max_speed", 3.0)),
                         "wheel_radius": float(cfg.get("wheel_radius", 0.13)),
                         "axis_length": float(cfg.get("axis_length", 0.35)),
                         "gear_ratio": float(cfg.get("gear_ratio", 43.0)),
                         "turning_adaptation": float(
                             cfg.get("turning_adaptation", 0.94)),
                         "publish_odom": True, "publish_tf": True,
                         "odom_frame_id": "odom",
                         "base_frame_id": "base_footprint",
                         "use_sim_time": use_sim_time}])
        rviz_node = Node(
            package="rviz2", executable="rviz2", name="rviz2",
            output="screen", arguments=["-d", selected_rviz_config],
            parameters=[{"use_sim_time": rviz_use_sim_time}])
        actions = [set_env, set_ign_env, set_plugin_env, set_ign_plugin_env,
                   log, log_track, gz_server]
        if gui:
            actions.extend([gz_gui, unpause_gazebo])
        actions.extend([robot_state_publisher, spawn, bridge, acorn_drive,
                        depth_converter])
        if rviz:
            actions.append(rviz_node)
        return actions

    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup)])
