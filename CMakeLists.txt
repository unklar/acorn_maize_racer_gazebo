cmake_minimum_required(VERSION 3.8)
project(acorn_maize_racer_gazebo)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# Locate the ROS distro's Gazebo generation:
# - Lyrical vendor packages expose gz-sim/gz-plugin aliases
# - Jazzy/Harmonic exposes gz-sim8 / gz-plugin2
# - Humble/Fortress exposes ignition-gazebo6 / ignition-plugin1
find_package(gz-sim QUIET)
if(gz-sim_FOUND)
  set(ACORN_GZ_SIM_TARGET gz-sim::gz-sim)
  set(ACORN_GZ_PLUGIN_TARGET gz-plugin::gz-plugin)
  set(ACORN_GZ_TRANSPORT_PKG gz-transport)
  set(ACORN_GZ_MSGS_PKG gz-msgs)
  set(ACORN_GZ_IGNITION_ERA 0)
else()
  find_package(gz-sim8 QUIET)
  if(gz-sim8_FOUND)
    set(ACORN_GZ_SIM_TARGET gz-sim8::gz-sim8)
    set(ACORN_GZ_PLUGIN_TARGET gz-plugin2::gz-plugin2)
    set(ACORN_GZ_TRANSPORT_PKG gz-transport13)
    set(ACORN_GZ_MSGS_PKG gz-msgs10)
    set(ACORN_GZ_IGNITION_ERA 0)
  else()
    find_package(ignition-gazebo6 REQUIRED)
    set(ACORN_GZ_SIM_TARGET ignition-gazebo6::ignition-gazebo6)
    set(ACORN_GZ_PLUGIN_TARGET ignition-plugin1::ignition-plugin1)
    set(ACORN_GZ_TRANSPORT_PKG ignition-transport11)
    set(ACORN_GZ_MSGS_PKG ignition-msgs8)
    set(ACORN_GZ_IGNITION_ERA 1)
  endif()
endif()

find_package(${ACORN_GZ_TRANSPORT_PKG} REQUIRED)
find_package(${ACORN_GZ_MSGS_PKG} REQUIRED)

# Keep invisible lidar proxies in sync with animated human actors.
add_library(acorn_actor_proxy SHARED src/actor_proxy.cc)
target_link_libraries(acorn_actor_proxy
  ${ACORN_GZ_SIM_TARGET}
  ${ACORN_GZ_PLUGIN_TARGET}
)
target_compile_definitions(acorn_actor_proxy PRIVATE
  ACORN_GZ_IGNITION_ERA=${ACORN_GZ_IGNITION_ERA}
)

# Reactive bending/breaking maize border for the race track.
add_library(acorn_race_maize_border SHARED src/race_maize_border.cc)
target_link_libraries(acorn_race_maize_border
  ${ACORN_GZ_SIM_TARGET}
  ${ACORN_GZ_PLUGIN_TARGET}
)
target_compile_definitions(acorn_race_maize_border PRIVATE
  ACORN_GZ_IGNITION_ERA=${ACORN_GZ_IGNITION_ERA}
)

# Race-run evaluator: timing, progress, maize damage, and object touches.
add_library(acorn_race_evaluator SHARED src/acorn_race_evaluator.cc)
target_compile_features(acorn_race_evaluator PRIVATE cxx_std_17)
target_link_libraries(acorn_race_evaluator
  ${ACORN_GZ_SIM_TARGET}
  ${ACORN_GZ_PLUGIN_TARGET}
  ${ACORN_GZ_TRANSPORT_PKG}::${ACORN_GZ_TRANSPORT_PKG}
  ${ACORN_GZ_MSGS_PKG}::${ACORN_GZ_MSGS_PKG}
)
target_compile_definitions(acorn_race_evaluator PRIVATE
  ACORN_GZ_IGNITION_ERA=${ACORN_GZ_IGNITION_ERA}
)

# Sheep that walk onto the track in front of the robot.
add_library(acorn_sheep_crossing SHARED src/sheep_crossing.cc)
target_compile_features(acorn_sheep_crossing PRIVATE cxx_std_17)
target_link_libraries(acorn_sheep_crossing
  ${ACORN_GZ_SIM_TARGET}
  ${ACORN_GZ_PLUGIN_TARGET}
)
target_compile_definitions(acorn_sheep_crossing PRIVATE
  ACORN_GZ_IGNITION_ERA=${ACORN_GZ_IGNITION_ERA}
)

# Differential-drive motion, wheel command timeout, and wheel odometry.
add_executable(acorn_drive_node src/acorn_drive_node.cpp)
target_compile_features(acorn_drive_node PRIVATE cxx_std_17)
target_link_libraries(acorn_drive_node
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  tf2_ros::tf2_ros
)

install(TARGETS acorn_actor_proxy acorn_race_maize_border
  acorn_race_evaluator acorn_sheep_crossing acorn_drive_node
  LIBRARY DESTINATION lib/${PROJECT_NAME}
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  config
  worlds
  urdf
  rviz
  meshes
  models
  textures
  assets
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/depth_image_converter.py
  scripts/eval_shutdown_watcher.py
  scripts/generate_acorn_sdf.py
  scripts/generate_race_track.py
  scripts/make_cubemap_dds.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES
  scripts/generate_maize_field.py
  scripts/maize_geometry.py
  scripts/maize_models.py
  scripts/lidar_backend.py
  scripts/race_track_geometry.py
  scripts/race_track_border.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/acorn_maize_racer_gazebo.sh.in")
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/acorn_maize_racer_gazebo.dsv.in")

ament_package()
