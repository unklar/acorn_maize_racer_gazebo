#!/usr/bin/env python3
"""Select the Ouster lidar backend in a Gazebo world.

The generated maize worlds and the static worlds both need the same pair of
rmagine plugins.  Keeping the plugin names and ignore-link list in one module
avoids the generated world and the launch-time static world falling out of
sync.  The Gazebo gpu_lidar backend needs no world plugin beyond the Sensors
system that the worlds already load for the RealSense cameras.
"""

import os
import xml.etree.ElementTree as ET

DEFAULT_LIDAR_BACKEND = "embree"
RMAGINE_BACKENDS = ("optix", "embree", "vulkan")
LIDAR_BACKENDS = RMAGINE_BACKENDS + ("gpu",)

BACKEND_DESCRIPTIONS = {
    "optix": "rmagine OptiX (optional NVIDIA GPU)",
    "embree": "rmagine Embree (CPU default)",
    "vulkan": "rmagine Vulkan (optional GPU)",
    "gpu": "Gazebo gpu_lidar (Ogre2)",
}

IGNORE_LINKS = (
    "acorn::base_footprint",
    "acorn::left_front_wheel_link",
    "acorn::left_rear_wheel_link",
    "acorn::right_front_wheel_link",
    "acorn::right_rear_wheel_link",
)


def normalize_backend(value):
    backend = str(value).strip().lower()
    if backend not in LIDAR_BACKENDS:
        raise ValueError(
            "lidar_backend must be one of {}, got {!r}".format(
                ", ".join(LIDAR_BACKENDS), value))
    return backend


def backend_description(backend):
    return BACKEND_DESCRIPTIONS[normalize_backend(backend)]


def _plugin_basename(plugin):
    return os.path.basename(plugin.get("filename", ""))


def _is_rmagine_plugin(plugin):
    name = _plugin_basename(plugin)
    return name.startswith("librmagine_") and name.endswith("_system.so")


def _plugin_insert_index(world):
    indices = [i for i, child in enumerate(world) if child.tag == "plugin"]
    return indices[-1] + 1 if indices else len(world)


def _ensure_sensors_system(world):
    for plugin in world.findall("plugin"):
        if plugin.get("name") == "gz::sim::systems::Sensors":
            return False
    plugin = ET.Element("plugin", {
        "filename": "gz-sim-sensors-system",
        "name": "gz::sim::systems::Sensors",
    })
    ET.SubElement(plugin, "render_engine").text = "ogre2"
    world.insert(_plugin_insert_index(world), plugin)
    return True


def _add_rmagine_plugins(world, backend, map_rate=10.0,
                         delta_trans=0.01, delta_rot=0.01):
    map_plugin = ET.Element("plugin", {
        "name": "rmagine_{}_map_system".format(backend),
        "filename": "librmagine_{}_map_system.so".format(backend),
    })
    for link in IGNORE_LINKS:
        ET.SubElement(map_plugin, "ignore_link").text = link
    update = ET.SubElement(map_plugin, "update")
    ET.SubElement(update, "rate_limit").text = f"{map_rate:g}"
    ET.SubElement(update, "delta_trans").text = f"{delta_trans:g}"
    ET.SubElement(update, "delta_rot").text = f"{delta_rot:g}"
    world.insert(_plugin_insert_index(world), map_plugin)

    sensor_plugin = ET.Element("plugin", {
        "name": "rmagine_{}_sensor_system".format(backend),
        "filename": "librmagine_{}_sensor_system.so".format(backend),
    })
    world.insert(_plugin_insert_index(world), sensor_plugin)


def configure_world(world, backend, map_rate=10.0,
                    delta_trans=0.01, delta_rot=0.01,
                    physics_step=None):
    """Replace rmagine plugins and apply performance-related world settings."""
    backend = normalize_backend(backend)
    if physics_step is not None:
        physics = world.find("physics")
        if physics is not None:
            step = physics.find("max_step_size")
            if step is None:
                step = ET.SubElement(physics, "max_step_size")
            step.text = f"{float(physics_step):g}"
            physics.set("name", f"{int(round(float(physics_step) * 1000))}ms")

    removed = []
    for plugin in list(world.findall("plugin")):
        if _is_rmagine_plugin(plugin):
            removed.append(_plugin_basename(plugin))
            world.remove(plugin)

    added_sensors = _ensure_sensors_system(world)
    if backend in RMAGINE_BACKENDS:
        _add_rmagine_plugins(world, backend, map_rate, delta_trans, delta_rot)
    return {"backend": backend, "removed": removed,
            "added_sensors_system": added_sensors}


def configure_world_file(input_path, output_path, backend, **kwargs):
    """Write a copy of ``input_path`` configured for ``backend``."""
    tree = ET.parse(input_path)
    world = tree.getroot().find("world")
    if world is None:
        raise RuntimeError("{} has no <world> element".format(input_path))
    result = configure_world(world, backend, **kwargs)
    os.makedirs(os.path.dirname(os.path.abspath(output_path)), exist_ok=True)
    ET.indent(tree, space="  ")
    tree.write(output_path, encoding="utf-8", xml_declaration=True)
    result["world"] = output_path
    return result
