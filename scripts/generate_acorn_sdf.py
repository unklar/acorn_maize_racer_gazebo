#!/usr/bin/env python3
"""Generate the robot descriptions spawned into Gazebo and shown in RViz.

The vendored acorn robot URDF contains a DiffDrive system plugin.  For the
simulation we drive the four wheel joints from acorn_drive_node, so the
DiffDrive plugin must not run.  The upstream description is left untouched;
instead this script converts
the wrapper xacro to SDF and removes only the plugins/visuals that are replaced
by acorn_maize_racer_gazebo.

It also writes a cleaned URDF for robot_state_publisher, so RViz and Gazebo
show the same model: the simple camera box/lens visuals from the vendored
acorn description are replaced by the RealSense D435 meshes in the wrapper.
"""

import argparse
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

import yaml

from lidar_backend import (
    DEFAULT_LIDAR_BACKEND,
    LIDAR_BACKENDS,
    normalize_backend,
)


SIMPLE_CAMERA_LINKS = (
    "camera_left_link",
    "camera_left_lens_link",
    "camera_right_link",
    "camera_right_lens_link",
)

ALLOWED_LIDAR_LINES = (8, 16, 32, 64, 128)
LIDAR_BOUNDS = {
    "x": (-0.39, 0.39),
    "y": (-0.30, 0.30),
    "z": (0.05, 0.50),
}
CAMERA_BOUNDS = {
    "x": (-0.39, 0.39),
    "y": (-0.30, 0.30),
    "z": (0.05, 0.50),
}
DEFAULT_LIDAR = {
    "vertical_lines": 128,
    "position": {"x": 0.03839, "y": 0.0, "z": 0.49122},
    "rpy": {"roll": 0.0, "pitch": math.radians(20.0), "yaw": 0.0},
}
DEFAULT_CAMERAS = {
    "left": {
        "enabled": False,
        "position": {"x": 0.0, "y": 0.20, "z": 0.386474},
        "rpy": {"roll": 0.0, "pitch": 0.6, "yaw": math.pi / 2.0},
    },
    "right": {
        "enabled": False,
        "position": {"x": 0.0, "y": -0.20, "z": 0.381066},
        "rpy": {"roll": 0.0, "pitch": 0.6, "yaw": -math.pi / 2.0},
    },
}


def _sensor_number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a number")
    value = float(value)
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")
    return value


def _parse_sensor_xyz(raw, name, default, bounds):
    if raw is None:
        raw = {}
    if not isinstance(raw, dict):
        raise ValueError(f"{name} position must be a mapping with x, y, z")
    unknown = set(raw) - {"x", "y", "z"}
    if unknown:
        raise ValueError(
            f"{name} position: unknown key(s): {', '.join(sorted(unknown))}")
    result = {}
    for axis in ("x", "y", "z"):
        value = _sensor_number(raw.get(axis, default[axis]), f"{name}.{axis}")
        lo, hi = bounds[axis]
        if not (lo <= value <= hi):
            raise ValueError(
                f"{name}: position {axis}={value:.3f} outside allowed "
                f"range [{lo}, {hi}] m")
        result[axis] = value
    return result


def _parse_sensor_rpy(raw, name, default):
    if raw is None:
        raw = {}
    if not isinstance(raw, dict):
        raise ValueError(f"{name} rpy must be a mapping with roll, pitch, yaw")
    unknown = set(raw) - {"roll", "pitch", "yaw"}
    if unknown:
        raise ValueError(
            f"{name} rpy: unknown key(s): {', '.join(sorted(unknown))}")
    return {
        key: _sensor_number(raw.get(key, default[key]), f"{name}.{key}")
        for key in ("roll", "pitch", "yaw")
    }


def default_sensor_config():
    return {
        "lidar": {
            "vertical_lines": DEFAULT_LIDAR["vertical_lines"],
            "position": dict(DEFAULT_LIDAR["position"]),
            "rpy": dict(DEFAULT_LIDAR["rpy"]),
        },
        "cameras": {
            "left": {"enabled": False},
            "right": {"enabled": False},
        },
    }


def load_sensor_config(path):
    """Load and validate an optional team sensor configuration YAML."""
    if not path:
        return default_sensor_config()
    with open(path, encoding="utf-8") as stream:
        raw = yaml.safe_load(stream)
    if raw is None:
        raw = {}
    if not isinstance(raw, dict):
        raise ValueError("sensor config must be a YAML mapping")
    unknown_top = set(raw) - {"lidar", "cameras"}
    if unknown_top:
        raise ValueError(
            "sensor config: unknown key(s): "
            + ", ".join(sorted(str(k) for k in unknown_top)))

    raw_lidar = raw.get("lidar", {})
    if raw_lidar is None:
        raw_lidar = {}
    if not isinstance(raw_lidar, dict):
        raise ValueError("sensor config: lidar must be a mapping")
    unknown_lidar = set(raw_lidar) - {"vertical_lines", "position", "rpy"}
    if unknown_lidar:
        raise ValueError(
            "sensor config: unknown lidar key(s): "
            + ", ".join(sorted(str(k) for k in unknown_lidar)))
    lines = raw_lidar.get("vertical_lines", DEFAULT_LIDAR["vertical_lines"])
    if isinstance(lines, bool) or not isinstance(lines, int) \
            or lines not in ALLOWED_LIDAR_LINES:
        raise ValueError(
            "lidar.vertical_lines must be one of "
            + ", ".join(str(n) for n in ALLOWED_LIDAR_LINES))
    lidar = {
        "vertical_lines": lines,
        "position": _parse_sensor_xyz(
            raw_lidar.get("position"), "lidar",
            DEFAULT_LIDAR["position"], LIDAR_BOUNDS),
        "rpy": _parse_sensor_rpy(
            raw_lidar.get("rpy"), "lidar", DEFAULT_LIDAR["rpy"]),
    }

    raw_cameras = raw.get("cameras", {})
    if raw_cameras is None:
        raw_cameras = {}
    if not isinstance(raw_cameras, dict):
        raise ValueError(
            "sensor config: cameras must be a mapping with left/right")
    unknown_cameras = set(raw_cameras) - {"left", "right"}
    if unknown_cameras:
        raise ValueError(
            "sensor config: unknown camera(s): "
            + ", ".join(sorted(str(k) for k in unknown_cameras)))
    cameras = {}
    for side in ("left", "right"):
        side_raw = raw_cameras.get(side, {})
        if side_raw is None:
            side_raw = {}
        if not isinstance(side_raw, dict):
            raise ValueError(f"camera {side} must be a mapping")
        unknown_side = set(side_raw) - {"enabled", "position", "rpy"}
        if unknown_side:
            raise ValueError(
                f"camera {side}: unknown key(s): "
                + ", ".join(sorted(str(k) for k in unknown_side)))
        enabled = side_raw.get("enabled", DEFAULT_CAMERAS[side]["enabled"])
        if not isinstance(enabled, bool):
            raise ValueError(f"camera {side}: enabled must be true or false")
        if not enabled:
            # Still validate any supplied fields for disabled cameras.
            _parse_sensor_xyz(
                side_raw.get("position"), f"camera {side}",
                DEFAULT_CAMERAS[side]["position"], CAMERA_BOUNDS)
            _parse_sensor_rpy(
                side_raw.get("rpy"), f"camera {side}",
                DEFAULT_CAMERAS[side]["rpy"])
            cameras[side] = {"enabled": False}
            continue
        cameras[side] = {
            "enabled": True,
            "position": _parse_sensor_xyz(
                side_raw.get("position"), f"camera {side}",
                DEFAULT_CAMERAS[side]["position"], CAMERA_BOUNDS),
            "rpy": _parse_sensor_rpy(
                side_raw.get("rpy"), f"camera {side}",
                DEFAULT_CAMERAS[side]["rpy"]),
        }
    return {"lidar": lidar, "cameras": cameras}


def _format_xyz(values):
    return f"{values['x']:.8f} {values['y']:.8f} {values['z']:.8f}"


def _format_rpy(values):
    return (f"{values['roll']:.8f} {values['pitch']:.8f} "
            f"{values['yaw']:.8f}")


def _joint_origin(urdf_root, joint_name):
    for joint in urdf_root.findall("joint"):
        if joint.get("name") == joint_name:
            origin = joint.find("origin")
            if origin is None:
                origin = ET.SubElement(joint, "origin")
            return origin
    raise RuntimeError(f"sensor config: joint {joint_name} not found")


def _origin_values(origin, attribute, count=3):
    text = origin.get(attribute, " ".join(["0.0"] * count))
    values = [float(v) for v in text.split()]
    while len(values) < count:
        values.append(0.0)
    return values


def _apply_lidar_lines_to_urdf(urdf_root, lines):
    for sensor in urdf_root.iter("sensor"):
        name = sensor.get("name", "")
        if name not in ("os_sensor_rmagine", "os_sensor"):
            continue
        vertical = sensor.find("./lidar/scan/vertical")
        if vertical is None:
            continue
        samples = vertical.find("samples")
        if samples is None:
            samples = ET.SubElement(vertical, "samples")
        samples.text = str(lines)
        increment = vertical.find("increment")
        if increment is not None:
            increment.text = str(
                math.radians(45.0) / float(lines - 1))
        if sensor.get("type") == "gpu_lidar":
            min_angle = vertical.find("min_angle")
            max_angle = vertical.find("max_angle")
            if min_angle is not None:
                min_angle.text = str(-math.radians(22.5))
            if max_angle is not None:
                max_angle.text = str(math.radians(22.5))


def _remove_disabled_camera_urdf(urdf_root, side):
    prefixes = (f"camera_{side}", f"realsense_{side}")
    for child in list(urdf_root):
        name = child.get("name") or child.get("reference") or ""
        if child.tag in ("link", "joint") and name.startswith(prefixes):
            urdf_root.remove(child)
        elif child.tag == "gazebo" and name.startswith(prefixes):
            urdf_root.remove(child)


def apply_sensor_config_urdf(urdf_root, config):
    if config is None:
        return 0
    base_origin = _joint_origin(urdf_root, "base_footprint_to_base_joint")
    base_link_z = _origin_values(base_origin, "xyz")[2]

    lidar = config["lidar"]
    lidar_joint = _joint_origin(urdf_root, "base_link_ouster_joint")
    lidar_pos = dict(lidar["position"])
    lidar_pos["z"] -= base_link_z
    lidar_joint.set("xyz", _format_xyz(lidar_pos))
    lidar_joint.set("rpy", _format_rpy(lidar["rpy"]))
    _apply_lidar_lines_to_urdf(urdf_root, lidar["vertical_lines"])

    for side in ("left", "right"):
        camera = config["cameras"][side]
        if not camera["enabled"]:
            _remove_disabled_camera_urdf(urdf_root, side)
            continue
        origin = _joint_origin(urdf_root, f"camera_{side}_base_to_base_joint")
        origin.set("xyz", _format_xyz(camera["position"]))
        origin.set("rpy", _format_rpy(camera["rpy"]))
    return 1


def apply_sensor_config_sdf(root, config):
    if config is None:
        return 0
    lines = config["lidar"]["vertical_lines"]
    updated = 0
    for sensor in root.iter("sensor"):
        name = sensor.get("name", "")
        if name not in ("os_sensor_rmagine", "os_sensor"):
            continue
        vertical = sensor.find("./lidar/scan/vertical")
        if vertical is None:
            continue
        samples = vertical.find("samples")
        if samples is not None:
            samples.text = str(lines)
        increment = vertical.find("increment")
        if increment is not None:
            increment.text = str(math.radians(45.0) / float(lines - 1))
        updated += 1
    for side in ("left", "right"):
        if config["cameras"][side]["enabled"]:
            continue
        prefixes = (f"camera_{side}_", f"realsense_{side}_")
        for link in list(root.iter("link")):
            if link.get("name", "").startswith(prefixes):
                parent = None
                for model in root.iter("model"):
                    if link in list(model):
                        parent = model
                        break
                if parent is not None:
                    parent.remove(link)
    return updated



def _gazebo_sim_cli():
    """Return the working Gazebo Sim CLI ('gz' or 'ign')."""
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
        "No Gazebo Sim CLI found (expected 'gz' or 'ign').")


def gazebo_sdf_command(urdf_path):
    """Return the distro-appropriate Gazebo CLI SDF conversion command."""
    cli = _gazebo_sim_cli()
    return [cli, "sdf", "-p", urdf_path]


def run_command(command):
    result = subprocess.run(command, capture_output=True, text=True)
    if result.returncode != 0:
        sys.stderr.write(result.stderr)
        raise RuntimeError(
            "Command failed ({}): {}".format(result.returncode, " ".join(command))
        )
    return result.stdout


def remove_simple_camera_visuals(root):
    """Remove the upstream simple camera box/lens visuals.

    The wrapper replaces them with the RealSense D435 model.  The link and
    joint elements stay, so the camera frames and the D435 mount are unaffected.
    """
    removed = 0
    for link in root.iter("link"):
        if link.get("name") not in SIMPLE_CAMERA_LINKS:
            continue
        for visual in list(link.findall("visual")):
            link.remove(visual)
            removed += 1
    return removed


def remove_diff_drive_plugins(root):
    removed = 0
    for model in root.iter("model"):
        for plugin in list(model.findall("plugin")):
            if plugin.get("name") == "gz::sim::systems::DiffDrive":
                model.remove(plugin)
                removed += 1
    return removed


def configure_cameras(root, rate, scale):
    """Set camera update rates and optionally scale image resolution."""
    updated = 0
    resized = 0
    for sensor in root.iter("sensor"):
        if sensor.get("type") not in (
                "camera", "rgbd_camera", "depth_camera", "wideanglecamera"):
            continue
        update_rate = sensor.find("update_rate")
        if update_rate is None:
            update_rate = ET.SubElement(sensor, "update_rate")
        update_rate.text = str(rate)
        updated += 1
        if abs(scale - 1.0) > 1e-9:
            for tag in ("width", "height"):
                for element in sensor.iter(tag):
                    try:
                        old = int(round(float(element.text)))
                    except (TypeError, ValueError):
                        continue
                    element.text = str(max(1, int(round(old * scale))))
                    resized += 1
    return updated, resized


def remove_ouster_gpu_lidar(root):
    """Remove the upstream gpu_lidar so the rmagine sensor is the only Ouster.

    The gpu_lidar sensor also contains the description's Sensors system plugin.
    Removing the whole sensor removes that plugin; the cameras get their
    Sensors system from the world file instead.
    """
    removed = 0
    for link in root.iter("link"):
        for sensor in list(link.findall("sensor")):
            if sensor.get("type") == "gpu_lidar" and sensor.get("name") == "os_sensor":
                link.remove(sensor)
                removed += 1
    return removed


def count_ouster_gpu_lidar(root):
    return sum(
        1
        for link in root.iter("link")
        for sensor in link.findall("sensor")
        if sensor.get("type") == "gpu_lidar" and sensor.get("name") == "os_sensor"
    )


def remove_rmagine_ouster_sensors(root):
    """Remove the rmagine custom sensors when Gazebo's gpu_lidar is selected."""
    removed = 0
    for link in root.iter("link"):
        for sensor in list(link.findall("sensor")):
            name = sensor.get("name", "")
            gz_type = sensor.get("{http://gazebosim.org/schema}type", "")
            if name.startswith("os_sensor_rmagine") or gz_type == "rmagine":
                link.remove(sensor)
                removed += 1
    return removed


def remove_embedded_sensors_plugins(root):
    """Drop the Sensors system nested in the upstream gpu_lidar sensor.

    The world already loads a Sensors system for the RealSense cameras.  Keeping
    the nested plugin as well would load a second Sensors system when the
    gpu_lidar remains in the SDF.
    """
    removed = 0
    for sensor in root.iter("sensor"):
        for plugin in list(sensor.findall("plugin")):
            name = plugin.get("name", "")
            filename = plugin.get("filename", "")
            if "Sensors" in name or "sensors-system" in filename:
                sensor.remove(plugin)
                removed += 1
    return removed


def make_wheel_collisions_spherical(root):
    """Use sphere wheel collisions for robust contact on terrain meshes.

    The upstream visual wheel is cylindrical, which is kept.  A cylinder
    colliding with a triangle-mesh terrain can snag on internal edges and
    produce asymmetric steering/tire slip in DART.  A sphere of the same
    radius gives a smooth contact patch while preserving rolling kinematics.
    """
    updated = 0
    for link in root.iter("link"):
        if not link.get("name", "").endswith("_wheel_link"):
            continue
        for collision in link.findall("collision"):
            geometry = collision.find("geometry")
            if geometry is None:
                continue
            cylinder = geometry.find("cylinder")
            if cylinder is None:
                continue
            radius = cylinder.findtext("radius")
            geometry.remove(cylinder)
            sphere = ET.SubElement(geometry, "sphere")
            ET.SubElement(sphere, "radius").text = radius
            updated += 1
    return updated


def limit_joint_state_rate(root, rate_hz=100):
    """The upstream JointStatePublisher plugin publishes every physics step.

    At a 1 ms step that is 1 kHz on the ROS side, which is unnecessary for the
    bridge, robot_state_publisher, and acorn_drive_node. The plugin supports an
    <update_rate> parameter, so add one in the generated SDF.
    """
    updated = 0
    for plugin in root.iter("plugin"):
        if plugin.get("name") != "gz::sim::systems::JointStatePublisher":
            continue
        update_rate = plugin.find("update_rate")
        if update_rate is None:
            update_rate = ET.SubElement(plugin, "update_rate")
        update_rate.text = str(rate_hz)
        updated += 1
    return updated


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("xacro_file", help="Path to acorn_gazebo.urdf.xacro")
    parser.add_argument("output_sdf", help="Path to write the modified SDF")
    parser.add_argument("output_urdf", help="Path to write the cleaned URDF")
    parser.add_argument("--lidar-backend", default=DEFAULT_LIDAR_BACKEND,
                        choices=LIDAR_BACKENDS,
                        help="Ouster backend: optix, embree, vulkan or gpu")
    parser.add_argument("--camera-rate", type=float, default=10.0,
                        help="Camera sensor update rate (Hz)")
    parser.add_argument("--camera-scale", type=float, default=0.5,
                        help="Camera image resolution scale")
    parser.add_argument("--sensor-config", default="",
                        help="Optional team sensor config YAML file")
    args = parser.parse_args()
    lidar_backend = normalize_backend(args.lidar_backend)
    if args.camera_rate <= 0.0:
        raise ValueError("camera-rate must be positive")
    if args.camera_scale <= 0.0:
        raise ValueError("camera-scale must be positive")
    sensor_config = load_sensor_config(args.sensor_config)

    ET.register_namespace("gz", "http://gazebosim.org/schema")

    urdf = run_command(["xacro", args.xacro_file])
    urdf_root = ET.fromstring(urdf)
    removed_visuals = remove_simple_camera_visuals(urdf_root)
    apply_sensor_config_urdf(urdf_root, sensor_config)

    ET.indent(urdf_root, space="  ")
    ET.ElementTree(urdf_root).write(
        args.output_urdf, encoding="utf-8", xml_declaration=True
    )
    cleaned_urdf = ET.tostring(urdf_root, encoding="unicode")

    with tempfile.NamedTemporaryFile(
        mode="w", suffix=".urdf", prefix="acorn_gazebo_", delete=False
    ) as urdf_file:
        urdf_file.write(cleaned_urdf)
        urdf_path = urdf_file.name

    try:
        sdf = run_command(gazebo_sdf_command(urdf_path))
    finally:
        try:
            os.unlink(urdf_path)
        except OSError:
            pass

    # gz sdf preserves the custom sensor's gz:type attribute but may emit it
    # without the namespace declaration. Bind the prefix before parsing.
    if "xmlns:gz=" not in sdf.split(">", 1)[0]:
        sdf = re.sub(
            r"<sdf\b",
            '<sdf xmlns:gz="http://gazebosim.org/schema"',
            sdf,
            count=1,
        )
    ET.register_namespace("gz", "http://gazebosim.org/schema")

    root = ET.fromstring(sdf)
    apply_sensor_config_sdf(root, sensor_config)

    cameras, resized = configure_cameras(
        root, args.camera_rate, args.camera_scale)

    removed_diff_drive = remove_diff_drive_plugins(root)
    if removed_diff_drive == 0:
        raise RuntimeError(
            "No gz::sim::systems::DiffDrive plugin was found in the generated SDF. "
            "The expected description changed; refusing to spawn a robot where "
            "DiffDrive could fight the per-wheel JointControllers."
        )

    removed_gpu_lidar = 0
    removed_rmagine_sensors = 0
    removed_embedded_sensors = 0
    if lidar_backend == "gpu":
        if count_ouster_gpu_lidar(root) == 0:
            raise RuntimeError(
                "No os_sensor gpu_lidar was found in the generated SDF. The "
                "upstream description changed; lidar_backend:=gpu cannot work."
            )
        removed_rmagine_sensors = remove_rmagine_ouster_sensors(root)
        removed_embedded_sensors = remove_embedded_sensors_plugins(root)
    else:
        removed_gpu_lidar = remove_ouster_gpu_lidar(root)
        if removed_gpu_lidar == 0:
            raise RuntimeError(
                "No os_sensor gpu_lidar was found in the generated SDF. The "
                "upstream description changed; the rmagine lidar would otherwise "
                "coexist with a second Ouster sensor."
            )

    updated_joint_state_plugins = limit_joint_state_rate(root)
    updated_wheel_collisions = make_wheel_collisions_spherical(root)

    output_dir = os.path.dirname(os.path.abspath(args.output_sdf))
    os.makedirs(output_dir, exist_ok=True)
    ET.indent(root, space="  ")
    ET.ElementTree(root).write(args.output_sdf, encoding="utf-8", xml_declaration=True)

    print(
        "Generated {} and {} for lidar backend '{}' (removed {} DiffDrive "
        "plugin(s), {} gpu_lidar sensor(s), {} rmagine sensor(s), {} embedded "
        "Sensors plugin(s), {} simple camera visual(s), limited {} "
        "joint-state publisher(s) to 100 Hz, converted {} wheel collision(s) "
        "to smooth spheres, configured {} camera(s) at {} Hz, scaled {} "
        "resolution field(s))".format(
            args.output_sdf,
            args.output_urdf,
            lidar_backend,
            removed_diff_drive,
            removed_gpu_lidar,
            removed_rmagine_sensors,
            removed_embedded_sensors,
            removed_visuals,
            updated_joint_state_plugins,
            updated_wheel_collisions,
            cameras,
            args.camera_rate,
            resized,
        )
    )


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, RuntimeError) as exc:
        sys.stderr.write(f"error: {exc}\n")
        raise SystemExit(1)
