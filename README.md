# acorn_maize_racer_gazebo

Gazebo Sim bringup for the ACORN robot in the scenic open race-track
simulation. This package is self-contained: it includes its own robot wrapper,
models, assets, Gazebo world plugins, bridge and driver scripts. The
multiple-row maize-field task simulation lives in the sibling package
[`fre-acorn-task-maize-gazebo`](../fre-acorn-task-maize-gazebo).

The robot URDF/meshes, the RealSense D435 model and the Ouster mesh are
bundled in this package, so it does not depend on an external
robot-description package. It adds:

- a procedurally generated, seed-reproducible race-track world with rolling
  grass hills, a curving course through lidar-visible maize borders with
  reactive stem bending and breaking, start/finish gantries, checkered lines,
  hay bales, flags, spectators, pavilions and scenery
- a Gazebo base world with ground collision, physics, sensors and rmagine
  lidar plugins
- RealSense D435 models and simulated depth cameras
- the Ouster internal IMU
- a ROS <=> Gazebo bridge for all simulated sensors
- a built-in differential-drive node that converts `/cmd_vel` to four wheel
  velocity commands and computes `/odom` plus the `odom -> base_footprint` TF
  from the simulated wheel joints

## Dependencies

ROS 2 Lyrical with Gazebo Sim 10, ROS 2 Jazzy with Gazebo Sim 8, or ROS 2
Humble with Gazebo Sim 6 (Ignition Fortress). The launch file and SDF helper
automatically use `gz sim` / `gz service` / `gz sdf` on Lyrical and Jazzy, and
`ign gazebo` / `ign service` / `ign sdf` on Humble. The ACORN robot description
and RealSense D435 model are vendored in this package; no external
robot-description package is needed.

The Ouster lidar backend is selected with the `lidar_backend` launch argument.
The launch defaults to rmagine **Embree** (CPU, no dedicated GPU required).
Optional GPU backends: `lidar_backend:=optix` requires an NVIDIA GPU with a
driver and CUDA/OptiX runtime compatible with the workspace's rmagine build,
`lidar_backend:=vulkan` uses rmagine's Vulkan backend, and
`lidar_backend:=gpu` uses Gazebo's own `gpu_lidar`. The RealSense cameras and
the Gazebo GUI use Ogre2 and need working OpenGL/EGL; Mesa software rendering
is sufficient when no dedicated GPU is available.

The following packages must also be present in the workspace:

- `rmagine` (`https://github.com/uos/rmagine`)
- `rmagine_gazebo_plugins` (`https://github.com/unklar/rmagine_gazebo_plugins`)

```bash
cd ~/acorn_ws/src
git clone https://github.com/uos/rmagine.git
git clone https://github.com/unklar/rmagine_gazebo_plugins.git

cd ~/acorn_ws
colcon build --symlink-install \
  --packages-select rmagine rmagine_gazebo_plugins acorn_maize_racer_gazebo
source install/setup.bash
```

For subsequent rebuilds of only `acorn_maize_racer_gazebo` or
`rmagine_gazebo_plugins`:

```bash
colcon build --symlink-install \
  --packages-select rmagine_gazebo_plugins acorn_maize_racer_gazebo
source install/setup.bash
```

## Launch

```bash
ros2 launch acorn_maize_racer_gazebo acorn_race_track.launch.py
```

The default Ouster backend is `lidar_backend:=embree` (CPU). Optional GPU
backends are `lidar_backend:=optix`, `lidar_backend:=vulkan`, and
`lidar_backend:=gpu`; none are required for normal use. On ROS 2 Humble the
launch automatically starts `ign gazebo` (Fortress) instead of `gz sim`.

Important launch arguments (see `--show-args` for the full list):

| Argument | Default | Description |
|---|---|---|
| `seed` | `42` | Track, terrain, border and scenery random seed (`0` = random, seed is logged) |
| `track_length` | `500.0` | Centerline length from start line to finish line (m) |
| `track_width` | `1.0` | Track width (m) |
| `track_curve_amplitude` | `90.0` | Lateral sweep of the random track centerline (m) |
| `track_curve_harmonics` | `4` | Number of smooth random curve harmonics |
| `track_resolution` | `1.0` | Centerline/mesh sampling resolution along the track (m) |
| `track_lead_in` | `0.5` | Run-up distance before the start line (m) |
| `track_run_off` | `10.0` | Run-off distance after the finish line (m) |
| `spawn_back` | `0.5` | Robot spawn distance behind the start line (m) |
| `terrain_amplitude` | `5.0` | Terrain hill amplitude (m; larger means steeper slopes) |
| `terrain_wavelength` | `70.0` | Base hill wavelength (m) |
| `terrain_roughness` | `3` | Terrain noise octaves |
| `terrain_resolution` | `2.0` | Visual terrain mesh resolution (m) |
| `ground_texture` | `grass` | Ground texture: `grass` or `dirt` |
| `ground_texture_scale` | `4.0` | Ground texture repeat distance (m) |
| `border_rows` | `2` | Maize border rows on each track side |
| `border_spacing` | `1.0` | Plant spacing along the border (m) |
| `border_offset` | `1.15` | Distance from track edge to first border row (m) |
| `border_row_spacing` | `0.85` | Spacing between border rows (m) |
| `border_height_min`, `border_height_max` | `1.3`, `2.0` | Border maize height range (m) |
| `border_variants` | `8` | Number of border maize plant variants |
| `border_leaf_count`, `border_leaf_segments` | `6`, `4` | Border maize leaf geometry |
| `border_chunk_length` | `25.0` | Merged border mesh chunk length (m) |
| `border_clear_zone` | `5.0` | Half-length of start/finish event clearings in the border (m) |
| `border_physics_mode` | `all` | `all` reactive/collidable border plants or `visual` |
| `border_interaction_radius` | `5.0` | Radius around the robot where border plants bend/break (m) |
| `threshold`, `plant_stiffness`, `plant_damping` | `0.65`, `2.5`, `0.9` | Border stem break/bend parameters |
| `num_hay_bales` | `32` | Hay bales along the track edges |
| `num_flags` | `24` | Decorative flags along the track |
| `num_pavilions` | `2` | Event pavilions near start/finish |
| `num_spectators` | `16` | Static spectators near start/finish |
| `num_dynamic_spectators` | `2` | Walking spectators near start/finish |
| `num_trees`, `num_bushes`, `num_rocks`, `num_grass` | `45`, `50`, `25`, `80` | Scenery counts |
| `sky_cubemap` | `acorn_maize_racer_gazebo/assets/sky/yokohama2.dds` | Sky cubemap URI suffix (GUI currently renders its built-in skybox; see Terrain, ground, and sky) |
| `sun_azimuth`, `sun_elevation` | `135.0`, `45.0` | Sun direction (degrees) |
| `fog_start`, `fog_end` | `70.0`, `260.0` | Linear fog range (m) |
| `wind_speed` | `2.2` | Mean wind speed (m/s) |
| `wind_direction` | `0.0` | Wind direction (degrees) |
| `wind_gust_amplitude`, `wind_gust_period`, `wind_noise` | `0.25`, `8.0`, `0.15` | Wind gust profile |
| `wind_force_scale` | `2.0` | Wind force factor |
| `physics_step` | `0.008` | Physics max step size (s) |
| `lidar_map_rate` | `10.0` | Rmagine map update rate (Hz) |
| `lidar_map_delta_trans`, `lidar_map_delta_rot` | `0.01`, `0.01` | Rmagine map update thresholds |
| `camera_rate`, `camera_scale` | `10.0`, `0.5` | RealSense update rate (Hz) and resolution scale |
| `wheel_radius`, `axis_length` | `0.13`, `0.35` | Simulated wheel geometry used by the driver (m) |
| `gear_ratio` | `43.0` | Motor gear ratio (kept for launch compatibility) |
| `turning_adaptation` | `0.94` | Simulated skid-steer turning adaptation |
| `max_speed` | `3.0` | Maximum linear speed clamp (m/s) |
| `driver_rate`, `driver_timeout` | `50.0`, `0.1` | Drive loop rate and command timeout |
| `gui`, `rviz` | `true`, `true` | Start the Gazebo GUI and RViz |
| `rviz_profile` | `perf` | `perf` (light point-cloud view) or `full` (includes camera images) |
| `use_sim_time`, `rviz_use_sim_time` | `true`, `true` | Use simulation time |
| `world_name` | `acorn` | Gazebo world name used by the unpause service |
| `race_cache_dir` | `/tmp/acorn_race_track` | Generated world cache directory |
| `regenerate` | `false` | Ignore the cache and regenerate the race world |
| `track_layout_out` | `""` | Optional path to write the generated centerline/start/finish/spawn layout JSON |

Example with RViz:

```bash
ros2 launch acorn_maize_racer_gazebo acorn_race_track.launch.py rviz:=true
```

Example with a shorter, wider, flat track and visual-only borders:

```bash
ros2 launch acorn_maize_racer_gazebo acorn_race_track.launch.py \
  track_length:=120 track_width:=4.0 track_curve_amplitude:=25 \
  terrain_amplitude:=0.0 border_physics_mode:=visual \
  num_trees:=10 num_bushes:=10 num_rocks:=4 num_grass:=20 \
  num_hay_bales:=6 num_flags:=4 num_spectators:=4 \
  num_dynamic_spectators:=1 num_pavilions:=1
```

Gazebo's default GUI configuration starts the world paused. The launch sends
an unpause request to `/world/<world_name>/control` about 5 seconds after
startup, so the sensors and the rmagine map update immediately. Headless runs
start with `gz sim -r` and do not need the unpause request. If you use a custom
world whose name is not `acorn`, pass `world_name:=<name>`. Pressing Play in the
Gazebo GUI also works.

Teleop:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Reference template racer (starter package):

```bash
ros2 launch acorn_racer_template racer.launch.py
```

## Race evaluation

The generated race world loads the `acorn_race_evaluator` Gazebo world plugin.
It starts timing on the first `/cmd_vel` message, tracks progress along the
generated track centerline, and writes a JSON report when the robot finishes
the track or reaches the settable time limit (default 180 s). See the workspace
root `README.md` for the full competition rules, hidden parameter ranges, and
scoring handbook.

```bash
ros2 launch acorn_maize_racer_gazebo acorn_race_eval.launch.py \
  racer_package:=acorn_racer_<team_name>
```

The evaluation launch starts the race simulation and includes the racer
package's `launch/racer.launch.py` after a 5 s startup delay. After the
evaluation report is written, the launch automatically shuts down the racer,
all ROS nodes, and Gazebo. Useful launch arguments:

| Argument | Default | Description |
|---|---|---|
| `racer_package` | `acorn_racer_template` | Team package containing `launch/racer.launch.py` |
| `start_delay` | `5.0` | Delay before starting the racer (s) |
| `time_limit` | `180.0` | Race time limit after the first `/cmd_vel` (s) |
| `report_file` | `/tmp/acorn_race_evaluation.json` | JSON report output path |
| `sensor_config` | auto | Optional sensor YAML override; otherwise auto-detects `config/sensors.yaml` in the racer package |
| `sensor_config` (track launch) | `""` | Sensor YAML path passed to the robot generator |

When using `acorn_race_track.launch.py` directly, pass
`eval_time_limit:=...` and `eval_report:=...` instead.

The report contains:

- `elapsed_time`, `time_limit`, `finished`, `end_reason`
- `progress_m`, `track_length`
- `maize_touched`, `maize_damaged`, `undamaged_maize_touches`
- `other_objects_touched`, `penalty`, `score`, `sensor_config`
- plant/object name lists

### Team sensor configuration

A team package can include `config/sensors.yaml`; the evaluation launch
auto-detects it from the racer package share directory and validates it during
robot SDF generation. Teams can choose lidar vertical lines (`8`, `16`, `32`,
`64`, `128`), move/rotate the lidar within the allowed bounds, and enable up to
two RealSense D435 cameras with custom poses. Invalid configs fail launch with
a clear error. See the workspace root `README.md` for the complete schema,
bounds, and fixed sensor properties.

Scoring uses absolute progress in meters, floored at zero:

```text
penalty = 1 * (maize_touched - maize_damaged)
        + 5 * maize_damaged
        + 5 * other_objects_touched
score = max(0, progress_m - penalty)
```

Maize touch counting uses the stem/footprint contact region; leaf-only visual
contact is ignored. A plant counts as damaged when its stem is flattened
(tilted close to the ground). Other objects (maize excluded) are counted at
most once per named object.

## Race track environment

The launch generates a complete race world from one seed and writes a
self-contained world into `<race_cache_dir>/<parameter-hash>/`:

- a curved, optionally hilly grass terrain mesh (no dirt ribbon or curbs);
- checkered start/finish lines on the ground and labeled start/finish gantries;
- lidar-visible maize borders on both sides of the track whose stems bend with
  spring-damper dynamics, spring back after a light brush and break over when
  pushed hard, plus a physical collision border;
- hay bales along the edges, flags, pavilions, static and walking spectators,
  trees, bushes, rocks and grass tufts;
- the sun, fog, wind and the Yokohama2 sky asset (the GUI currently renders
  its built-in skybox; see below).

Start and finish are distinct points. The robot spawns a short distance behind
the start gantry facing along the track. The world path, track dimensions and
cache status are printed at launch:

```
Race track: 500.0 m x 1.00 m, seed 42, generated
  world: /tmp/acorn_race_track/<hash>/field.sdf
  cache: /tmp/acorn_race_track/<hash>
  start/finish: (...)
  robot spawn: (...)
```

Repeated launches with the same arguments reuse the cache. Pass
`regenerate:=true` after changing generator code, or delete the cache
directory. `border_rows:=0` disables the maize border. Larger
`terrain_amplitude` / smaller `terrain_wavelength` values create steeper
slopes.

The generator writes a `track_layout.json` with the centerline, start, finish
and spawn poses for use by navigation or analysis tools; copy it elsewhere
with `track_layout_out:=/path/to/layout.json`. The race border geometry comes
from `scripts/race_track_geometry.py` and `scripts/race_track_border.py`;
`scripts/generate_maize_field.py` is included as an imported helper module for
the shared scene, terrain, actor and proxy helpers.

Scenery models (trees, pines, bushes, rocks, grass, hay bales) are stored as
OBJ/MTL with extracted PNG textures rather than GLB. Gazebo Sim 6 (Fortress on
Humble) does not load `.glb` meshes; the OBJ assets render identically on
Humble, Jazzy and Lyrical.

## How the differential drive is simulated

The package's built-in C++ `acorn_drive_node` converts `/cmd_vel` directly to
four wheel velocity commands and integrates `/odom` from the simulated wheel
joint states:

```
/cmd_vel -> acorn_drive_node
         -> four std_msgs/Float64
         -> ros_gz_bridge
         -> four gz JointController wheel joints

gz /joint_states -> ros_gz_bridge -> /joint_states
                 -> acorn_drive_node
                 -> /odom and odom -> base_footprint TF
```

There is no intermediate motor-controller message layer. The drive node owns
`/odom` and `odom -> base_footprint`, so there is no Gazebo odometry bridge.
The launch uses calibration values matching the generated URDF geometry
(`wheel_radius=0.13`, `axis_length=0.35`) and the simulated four-wheel skid
steer response (`turning_adaptation=0.94`). The visual wheels stay cylindrical,
while their Gazebo collision shapes are spheres of the same radius so wheel
contacts stay smooth on the triangle-mesh terrain.

The description's `DiffDrive` plugin is removed at launch time. This is done by
`generate_acorn_sdf.py`, which also writes the cleaned URDF used by
`robot_state_publisher` and removes the simple acorn camera boxes/lenses so the
D435 meshes do not overlap them in RViz or Gazebo.

## Sensors

### Ouster

- `/ouster/points` (PointCloud2)
- `/ouster/scan` (LaserScan)
- `/ouster/imu` (Imu, `os_imu` frame, 100 Hz nominal)

The Ouster range data is simulated by rmagine for `optix`, `embree`, and
`vulkan`, or by Gazebo's `gpu_lidar` for `lidar_backend:=gpu`. The launch
post-processes the spawned robot SDF accordingly:

- rmagine backends remove the upstream `os_sensor` `gpu_lidar` and keep the two
  rmagine custom sensors: a 128-ring spherical sensor publishing
  `PointCloudPacked`, and a single-ring spherical sensor publishing
  `LaserScan`.
- `gpu` keeps the upstream `gpu_lidar` and removes the two rmagine custom
  sensors. Gazebo publishes the same `LaserScan` and `/points` topic names.

Both paths feed the existing ROS bridge, so `/ouster/scan` and `/ouster/points`
do not depend on the backend. The world-level Sensors system is kept for the
RealSense cameras; the Sensors plugin nested inside the upstream `gpu_lidar`
is removed so it is not loaded twice.

The default backend is Embree. The launch selects the matching
`librmagine_<backend>_map_system.so` and
`librmagine_<backend>_sensor_system.so` pair in the world. The lidar runs on
the GPU through OptiX or Vulkan, or on the CPU through Embree. The rmagine map
system tracks obstacles spawned, removed, or moved at runtime, so the point
cloud updates while the simulation is running.

The robot description tags both custom sensors with the backend-neutral
`gz:type="rmagine"`. The map/sensor system loaded by the world chooses the
backend, so the same URDF works with Embree, OptiX, and Vulkan.

The map update is rate-limited to 100 Hz, but the system bypasses that limit
whenever gz-sim reports pending new or removed entities. Those one-tick flags
are cleared at the end of every simulation step, so a rate-limited skip could
otherwise permanently miss an obstacle spawned or deleted from the GUI or a
service.

Both rmagine sensors declare 1 cm Gaussian range noise through the plugin's
native `<noise>` support:

```xml
<noise>
  <type>gaussian</type>
  <mean>0.0</mean>
  <stddev>0.01</stddev>
</noise>
```

The vendored robot description defines `os_sensor` as an empty frame, so this
package adds the Ouster OS1-64 body mesh and baseplate as visual children of
`os_sensor`.

The Ouster internal IMU is an additional Gazebo IMU sensor on `os_imu`. The
Phidgets IMU remains available on `/imu/data`.

### RealSense D435

Each side uses two Gazebo sensors:

| Sensor | FOV | Native resolution | Default (`camera_scale:=0.5`) |
|---|---|---|---|
| RGBD | 69° | 848×480 | 424×240 |
| Depth camera | 87° | 424×240 | 212×120 |

Use `camera_scale:=1.0` for native resolution.

Published topics:

- `/camera/{left,right}/color/image_raw`
- `/camera/{left,right}/color/camera_info`
- `/camera/{left,right}/aligned_depth_to_color/image_raw`
- `/camera/{left,right}/aligned_depth_to_color/camera_info`
- `/camera/{left,right}/depth/image_rect_raw`
- `/camera/{left,right}/depth/camera_info`
- `/camera/{left,right}/points`

Gazebo depth images are `32FC1` in metres. `depth_image_converter.py` converts
them to the RealSense-style `16UC1` millimetres with `0` for invalid pixels.
The internal `*_32f` topics are implementation details; use the topics above.

## Terrain, ground, and sky

The visual terrain is a grid mesh; collision uses a separate mesh with the
same resolution and explicit vertex normals. The race ground uses the tiled PBR
grass maps from `assets/ground/grass/` (Poly Haven and ambientCG, CC0). Map
filenames are unique per material because Ogre2 caches textures by filename.

The Yokohama2 cubemap by Emil Persson (CC BY 3.0) is included under
`assets/sky/yokohama2/` and packed into `assets/sky/yokohama2.dds` by
`scripts/make_cubemap_dds.py`; see `assets/LICENSES.md`. The generated world
sets `<scene><sky><cubemap_uri>` to the DDS, but Gazebo Sim 10's GUI scene
manager ignores the children of `<sky>` and only toggles the built-in sky.
gz-rendering likewise still loads its stock `skybox.dds`; custom skybox URIs
are a known open enhancement (gazebosim/gz-rendering#663). The GUI therefore
shows Gazebo's built-in skybox, not the Yokohama2 image. The asset and the
`sky_cubemap` launch argument are retained for renderers or future Gazebo
versions that honor the SDF field.

To rebuild the cubemap from the six JPG faces (requires Pillow):

```bash
python3 scripts/make_cubemap_dds.py \
  --src assets/sky/yokohama2 --out assets/sky/yokohama2.dds --size 1024
```

## Frame names

The vendored RealSense model uses the standard `realsense2_description` frame names:

- `realsense_left_color_optical_frame`
- `realsense_left_depth_optical_frame`
- `realsense_right_color_optical_frame`
- `realsense_right_depth_optical_frame`

`os_lidar` and `os_imu` are provided in addition to `os_sensor`.

## Cyclone DDS configuration

The workspace uses Cyclone DDS by default (`rmw_cyclonedds_cpp`). Cyclone only
needs `CYCLONEDDS_URI` when you have a custom configuration file. If
`~/cyclonedds.xml` does not exist, leave `CYCLONEDDS_URI` unset so Cyclone uses
its built-in defaults. The workspace `.rosrc` guards the export:

```bash
if [ -f "$HOME/cyclonedds.xml" ]; then
  export CYCLONEDDS_URI="$HOME/cyclonedds.xml"
else
  unset CYCLONEDDS_URI
fi
```

## Performance profile

The race-track launch defaults are tuned for realtime simulation on the
development machine:

- physics step: 8 ms
- terrain mesh resolution: 2 m
- cameras: 10 Hz at half resolution
- rmagine map update: 10 Hz, 1 cm / 0.01 rad threshold
- RViz uses the lightweight `perf` profile

For finer terrain or higher sensor fidelity, pass e.g.:

```bash
ros2 launch acorn_maize_racer_gazebo acorn_race_track.launch.py \
  physics_step:=0.002 terrain_resolution:=1.0 \
  camera_rate:=30 camera_scale:=1.0 \
  lidar_map_rate:=20 rviz_profile:=full
```

## Known limitations

- The drive calibration defaults to `turning_adaptation=0.94` with
  `axis_length=0.35` and `wheel_radius=0.13` to match the simulated robot and
  keep wheel odometry aligned with the Gazebo pose. Override these launch
  arguments if calibrating another robot or surface.
- The Sick TIM lidars are not simulated; they are commented out in the real
  bringup as well.
- The native RGBD colour and aligned depth are 848×480, while the raw depth
  is 424×240. The default `camera_scale:=0.5` halves both to 424×240 and
  212×120; use `camera_scale:=1.0` for the native profiles.
- The camera colours are `rgb8` and depth is `16UC1`, matching RealSense, but
  the camera intrinsics are nominal D435 values rather than a per-device
  calibration.
- The Ouster IMU has small Gaussian noise and does not model a specific
  calibration. Gazebo currently creates two publishers per IMU sensor, so the
  ROS topic runs at roughly twice the configured sensor rate.
- Rmagine publishes the Ouster data in the `os_lidar` frame, matching the real
  driver. The `os_sensor` frame remains available as the mount frame. The
  Gazebo `gpu_lidar` publishes in `os_sensor`, which is the same physical
  origin.
- The world loads the Sensors system for the RealSense cameras. For rmagine
  backends the upstream `gpu_lidar` (and its nested Sensors plugin) is removed
  from the spawned robot SDF; for `lidar_backend:=gpu` the rmagine custom
  sensors are removed instead and the nested Sensors plugin is stripped.
- Embree is the CPU default and requires no dedicated GPU (`libomp-dev`/TBB
  only). Rmagine OptiX is optional and requires an NVIDIA GPU with CUDA/OptiX
  support. Vulkan is optional and requires a Vulkan-capable GPU and driver.
  `lidar_backend:=gpu` uses Gazebo's Ogre2 renderer; a hardware GPU is optional
  because Mesa software OpenGL/EGL is sufficient for the default cameras and
  GUI (though slower).
- Human actors are visual-only and do not collide with the robot. Their
  transparent humanoid proxy primitives are what the rmagine lidar sees; the
  animated actor itself is not a regular visual mesh in the rmagine map. The
  Gazebo `gpu_lidar` renders the scene instead, so its human returns depend on
  how Ogre2 handles the transparent proxies.
- Gazebo Sim's GUI currently renders its built-in skybox instead of the
  bundled Yokohama2 cubemap; see Terrain, ground, and sky.

## Tested configurations

The race-track package is validated with Dockerized `colcon build` and pytest
on all three distributions, including headless simulation tests and real GUI
launches (Gazebo GUI + RViz2 on an X11 display with OpenGL; no dedicated GPU
is required):

| ROS 2 distribution | Gazebo | CLI | Validation |
|---|---|---|---|
| Humble (Ubuntu 22.04, Python 3.10) | Sim 6.18 (Fortress) | `ign` | build, unit tests, headless steering test, Gazebo GUI + RViz2 GUI |
| Jazzy (Ubuntu 24.04, Python 3.12) | Sim 8.15 (Harmonic) | `gz` | build, unit tests, headless steering test, Gazebo GUI + RViz2 GUI |
| Lyrical (Ubuntu 26.04, Python 3.14) | Sim 10.5 | `gz` | build, unit tests, headless steering test, Gazebo GUI + RViz2 GUI |

Tests:

- `test/test_race_track.py`: generator, caching, border and layout checks
- `test/test_steering.py`: wheel geometry/calibration and smooth wheel
  collision checks
- `test/test_steering_sim.py`: headless Gazebo turn-in-place regression test
  for `acorn_race_track.launch.py` (on Humble, where the Gazebo Python
  transport bindings are not installed by default, the test validates the
  commanded turn through `/odom` instead of the direct Gazebo pose topic)
- `test/test_race_eval.py`: evaluator metadata files, generated world plugin,
  and evaluation launch-file checks
- `test/test_sensor_config.py`: team sensor YAML validation, lidar line/pose
  updates, and camera enable/disable behavior

## Maintainer

Isaak Ihorst <imitschke@uos.de>
