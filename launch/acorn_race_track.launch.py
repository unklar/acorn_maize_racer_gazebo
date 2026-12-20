import json
import os
import shutil
import subprocess
import sys
import tempfile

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
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _bool_param(name):
    return ParameterValue(LaunchConfiguration(name), value_type=bool)


def _float_param(name):
    return ParameterValue(LaunchConfiguration(name), value_type=float)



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
    ("track_curve_amplitude", "--track-curve-amplitude"),
    ("track_curve_harmonics", "--track-curve-harmonics"),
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

    def arg(name, default, description):
        return DeclareLaunchArgument(
            name, default_value=str(default), description=description)

    declared_arguments = [
        arg("race_cache_dir", "/tmp/acorn_race_track",
            "Generated race track cache directory"),
        arg("track_layout_out", "",
            "Optional path to write the generated track layout JSON"),
        arg("regenerate", "false",
            "Regenerate the race world even if the cache exists"),
        arg("lidar_backend", "embree",
            "Ouster lidar: optix, embree, vulkan or gpu (Gazebo gpu_lidar)"),
        arg("lidar_map_rate", "10.0", "Rmagine map update rate (Hz)"),
        arg("lidar_map_delta_trans", "0.01",
            "Rmagine map translation update threshold (m)"),
        arg("lidar_map_delta_rot", "0.01",
            "Rmagine map rotation update threshold (rad)"),
        arg("world_name", "acorn",
            "Gazebo world name used by the unpause service"),
        arg("use_sim_time", "true", "Use Gazebo simulation time"),
        arg("rviz_use_sim_time", "true", "Use simulated time in RViz"),
        arg("gui", "true", "Start the Gazebo GUI"),
        arg("rviz", "true", "Start RViz"),
        arg("rviz_profile", "perf", "RViz display profile: full or perf"),
        arg("camera_rate", "10.0", "RealSense camera update rate (Hz)"),
        arg("camera_scale", "0.5",
            "RealSense image resolution scale (1.0 = native)"),
        arg("sensor_config", "",
            "Optional team sensor config YAML (lidar/cameras)"),
        arg("wheel_radius", "0.13", "Wheel radius (m)"),
        arg("axis_length", "0.35", "Wheel axle length (m)"),
        arg("gear_ratio", "43.0",
            "Motor gear ratio (kept for launch compatibility)"),
        arg("turning_adaptation", "0.94",
            "Skid-steer turning adaptation"),
        arg("max_speed", "3.0", "Maximum linear speed (m/s)"),
        arg("driver_rate", "50.0", "Drive loop rate (Hz)"),
        arg("driver_timeout", "0.1", "Drive command timeout (s)"),
        arg("eval_time_limit", "180.0",
            "Race evaluator time limit after first /cmd_vel (s)"),
        arg("eval_report", "/tmp/acorn_race_evaluation.json",
            "Race evaluator JSON report path"),
        arg("seed", "42",
            "Track/terrain/scenery random seed (0 = random, seed is logged)"),
        arg("track_length", "500.0",
            "Centerline length from start line to finish line (m)"),
        arg("track_width", "1.0", "Track width (m)"),
        arg("track_curve_amplitude", "90.0",
            "Lateral sweep of the random track centerline (m)"),
        arg("track_curve_harmonics", "4",
            "Number of random curve harmonics in the track"),
        arg("track_resolution", "1.0",
            "Centerline/mesh sampling resolution along the track (m)"),
        arg("track_lead_in", "0.5", "Run-up distance before the start line (m)"),
        arg("track_run_off", "10.0", "Run-off distance after the finish line (m)"),
        arg("spawn_back", "0.5",
            "Robot spawn distance behind the start line (m)"),
        arg("terrain_amplitude", "5.0",
            "Terrain hill amplitude (m; larger = steeper slopes)"),
        arg("terrain_wavelength", "70.0",
            "Base terrain hill wavelength (m)"),
        arg("terrain_roughness", "3", "Terrain noise octaves"),
        arg("terrain_resolution", "2.0",
            "Visual terrain mesh resolution (m)"),
        arg("ground_texture", "grass",
            "Ground texture: grass or dirt"),
        arg("ground_texture_scale", "4.0",
            "Ground texture repeat distance (m)"),
        arg("border_rows", "2", "Maize border rows on each track side"),
        arg("border_spacing", "1.0",
            "Spacing between maize plants along the border (m)"),
        arg("border_offset", "1.15",
            "Distance from track edge to first maize border row (m)"),
        arg("border_row_spacing", "0.85",
            "Spacing between maize border rows (m)"),
        arg("border_height_min", "1.3", "Minimum border maize height (m)"),
        arg("border_height_max", "2.0", "Maximum border maize height (m)"),
        arg("border_variants", "8", "Number of border maize plant variants"),
        arg("border_leaf_count", "6", "Leaves per border maize plant"),
        arg("border_leaf_segments", "4", "Leaf mesh segments per border plant"),
        arg("border_chunk_length", "25.0",
            "Merged border mesh chunk length (m)"),
        arg("border_clear_zone", "5.0",
            "Half-length of start/finish event clearings in the border (m)"),
        arg("border_physics_mode", "all",
            "Border plants: physical/lidar-visible or visual-only"),
        arg("border_interaction_radius", "5.0",
            "Radius around the robot where border plants bend (m)"),
        arg("threshold", "0.65", "Stem break bend threshold (rad)"),
        arg("plant_stiffness", "2.5", "Border maize bend spring stiffness"),
        arg("plant_damping", "0.9", "Border maize bend spring damping"),
        arg("num_hay_bales", "32", "Hay bales along the track edges"),
        arg("num_flags", "24", "Decorative flags along the track"),
        arg("num_pavilions", "2", "Event pavilions near start/finish"),
        arg("num_spectators", "16", "Static spectators near start/finish"),
        arg("num_dynamic_spectators", "2",
            "Walking spectators near start/finish"),
        arg("num_trees", "45", "Trees around the track"),
        arg("num_bushes", "50", "Bushes around the track"),
        arg("num_rocks", "25", "Rocks around the track"),
        arg("num_grass", "80", "Grass tufts around the track"),
        arg("sky_cubemap", "acorn_maize_racer_gazebo/assets/sky/yokohama2.dds",
            "Sky cubemap URI suffix"),
        arg("sun_azimuth", "135.0", "Sun azimuth (degrees)"),
        arg("sun_elevation", "45.0", "Sun elevation (degrees)"),
        arg("fog_start", "70.0", "Fog start distance (m)"),
        arg("fog_end", "260.0", "Fog end distance (m)"),
        arg("wind_speed", "2.2", "Mean wind speed (m/s)"),
        arg("wind_direction", "0.0", "Wind direction (degrees)"),
        arg("wind_gust_amplitude", "0.25",
            "Wind gust magnitude sinus amplitude"),
        arg("wind_gust_period", "8.0", "Wind gust period (s)"),
        arg("wind_noise", "0.15", "Wind gust noise stddev"),
        arg("wind_force_scale", "2.0", "Wind force factor"),
        arg("physics_step", "0.008", "Physics max step size (s)"),
    ]

    def launch_setup(context, *args, **kwargs):
        cfg = context.launch_configurations
        lidar_backend = cfg.get("lidar_backend", "embree")
        rviz_profile = cfg.get("rviz_profile", "perf").strip().lower()
        if rviz_profile not in ("full", "perf"):
            raise RuntimeError("rviz_profile must be 'full' or 'perf'")
        selected_rviz_config = (
            rviz_config if rviz_profile == "full" else rviz_config_perf)

        cmd = [
            sys.executable, race_generator,
            "--package-share", pkg_share,
            "--base-world", base_world,
            "--output-json", "true",
        ]
        for name, flag in RACE_ARGUMENTS:
            cmd.extend([flag, cfg.get(name, "")])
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
            f"Race track summary: plants={summary.get('plants', 0)}, "
            f"hay_bales={summary.get('hay_bales', 0)}, "
            f"scenery={summary.get('scenery', {})}"))

        sensor_config = cfg.get("sensor_config", "").strip()
        robot_cmd = [
            sys.executable, robot_generator, xacro_file, sdf_file, urdf_file,
            "--lidar-backend", lidar_backend,
            "--camera-rate", cfg.get("camera_rate", "10.0"),
            "--camera-scale", cfg.get("camera_scale", "0.5"),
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
            "ACORN_RACE_TIME_LIMIT": cfg.get("eval_time_limit", "180.0"),
            "ACORN_RACE_REPORT_FILE": cfg.get(
                "eval_report", "/tmp/acorn_race_evaluation.json"),
            "ACORN_SENSOR_CONFIG": sensor_config,
        }
        gz_server = ExecuteProcess(
            cmd=gazebo_sim + ["-s", "-r", "-v", "4", world],
            output="screen", additional_env=gz_env)
        gz_gui = TimerAction(
            period=4.0,
            actions=[ExecuteProcess(
                cmd=gazebo_sim + ["-g", "-v", "4", world],
                output="screen", additional_env=gz_env,
                condition=IfCondition(LaunchConfiguration("gui")))])
        unpause_gazebo = TimerAction(
            period=5.0,
            actions=[ExecuteProcess(
                cmd=service_cli + ["-s",
                     ["/world/", LaunchConfiguration("world_name"), "/control"],
                     "--reqtype", control_type,
                     "--reptype", bool_type,
                     "--timeout", "5000", "--req", "pause: false"],
                output="screen")],
            condition=IfCondition(LaunchConfiguration("gui")))
        robot_state_publisher = Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher", output="screen",
            parameters=[{"use_sim_time": _bool_param("use_sim_time"),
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
                         "use_sim_time": _bool_param("use_sim_time")}])
        acorn_drive = Node(
            package="acorn_maize_racer_gazebo",
            executable="acorn_drive_node",
            name="acorn_drive_node", output="screen",
            parameters=[{"rate": _float_param("driver_rate"),
                         "timeout": _float_param("driver_timeout"),
                         "max_speed": _float_param("max_speed"),
                         "wheel_radius": _float_param("wheel_radius"),
                         "axis_length": _float_param("axis_length"),
                         "gear_ratio": _float_param("gear_ratio"),
                         "turning_adaptation": _float_param("turning_adaptation"),
                         "publish_odom": True, "publish_tf": True,
                         "odom_frame_id": "odom",
                         "base_frame_id": "base_footprint",
                         "use_sim_time": _bool_param("use_sim_time")}])
        rviz = Node(
            package="rviz2", executable="rviz2", name="rviz2",
            output="screen", arguments=["-d", selected_rviz_config],
            parameters=[{"use_sim_time": _bool_param("rviz_use_sim_time")}],
            condition=IfCondition(LaunchConfiguration("rviz")))
        return [set_env, set_ign_env, set_plugin_env, set_ign_plugin_env,
                log, log_track, gz_server, gz_gui, unpause_gazebo,
                robot_state_publisher, spawn, bridge, acorn_drive,
                depth_converter, rviz]

    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup)])
