# Meshes

## os1_64.dae

Ouster OS1-64 body mesh (metal housing and black optical window), used for the
simulated Ouster sensor on the acorn.

Source: <https://github.com/clearpathrobotics/ouster_description>
(originally from <https://github.com/ouster-lidar/ouster_example>)

License: BSD-3-Clause, see [os1_64.LICENSE](os1_64.LICENSE).

## Acorn base and wheel meshes

`base_s.stl`, `left_wheel_s.stl`, and `right_wheel_s.stl` are the ACORN robot
body and wheel meshes vendored from
[`osnabotics/fre-acorn-description`](https://github.com/osnabotics/fre-acorn-description)
(BSD-3-Clause, Sebastian Pütz).

## RealSense D435 model meshes

`d435.dae`, `plug.stl`, and `plug_collision.stl` are vendored from
`realsense2_description` 4.58.4 (Intel RealSense ROS Team, Apache-2.0). The
corresponding xacro files in `urdf/` retain the original Apache-2.0 headers.
