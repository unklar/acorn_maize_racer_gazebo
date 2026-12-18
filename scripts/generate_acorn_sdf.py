#!/usr/bin/env python3
"""Generate the robot descriptions spawned into Gazebo and shown in RViz.

The vendored acorn robot URDF contains a DiffDrive system plugin.  For the
simulation we drive the four wheel joints from the real acorn_differential_drive
node through the Roboteq simulation bridge, so the DiffDrive plugin must not
run.  The upstream description is left untouched; instead this script converts
the wrapper xacro to SDF and removes only the plugins/visuals that are replaced
by acorn_maize_racer_gazebo.

It also writes a cleaned URDF for robot_state_publisher, so RViz and Gazebo
show the same model: the simple camera box/lens visuals from the vendored
acorn description are replaced by the RealSense D435 meshes in the wrapper.
"""

import argparse
import os
import re
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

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
    bridge, robot_state_publisher, and the Roboteq adapter. The plugin supports
    an <update_rate> parameter, so add one in the generated SDF.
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
    args = parser.parse_args()
    lidar_backend = normalize_backend(args.lidar_backend)
    if args.camera_rate <= 0.0:
        raise ValueError("camera-rate must be positive")
    if args.camera_scale <= 0.0:
        raise ValueError("camera-scale must be positive")

    ET.register_namespace("gz", "http://gazebosim.org/schema")

    urdf = run_command(["xacro", args.xacro_file])
    urdf_root = ET.fromstring(urdf)
    removed_visuals = remove_simple_camera_visuals(urdf_root)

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
    main()
